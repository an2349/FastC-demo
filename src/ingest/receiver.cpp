// Tầng ingest: nhận CSI qua UDP rồi định tuyến theo node_id sang các tiến
// trình node qua pipe.
//
// Ba nguyên tắc rút ra từ dự án cũ, quyết định toàn bộ thiết kế dưới đây:
//
//   1. Vòng nhận KHÔNG BAO GIỜ được chặn vì một consumer chậm. Dự án cũ ghi
//      pipe ở chế độ chặn ngay trong vòng lặp hoàn thành io_uring, nên một node
//      xử lý chậm làm nghẽn việc nhận UDP của TẤT CẢ các node. Ở đây pipe luôn
//      non-blocking và khung bị BỎ (có đếm) chứ không chờ.
//   2. Buffer mượn từ buffer ring phải được trả lại trên MỌI đường thoát, kể cả
//      đường lỗi. Dự án cũ rò buffer khi một CQE mang đồng thời mã lỗi và cờ
//      IORING_CQE_F_BUFFER; rò đủ nhiều thì ring cạn và ingest điếc vĩnh viễn.
//   3. Không đóng fd của pipe khi gặp EPIPE. Cơ chế "tự khởi động lại" của dự
//      án cũ đóng đầu ghi, nên worker sinh lại không bao giờ nhận được gì nữa.
//      Ở đây EPIPE chỉ được đếm; supervisor mới là nơi sở hữu vòng đời fd.
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <signal.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <sys/uio.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <cmath>
#include <string>
#include <vector>

#include "fastc/fusion.h"
#include "fastc/network_policy.h"
#include "fastc/reassembly.h"
#include "fastc/wire.h"

namespace fastc {

// --- API công khai của module (chưa có header riêng) ------------------------

struct IngestConfig {
    uint16_t port = 9999;
    int n_nodes = 3;
    NetworkPolicy network;
};

// Nhận CSI qua UDP, định tuyến theo node_id sang pipe tương ứng.
// pipe_write_fds[i] tương ứng node_id = i+1.
int run_ingest(const IngestConfig& cfg, const std::vector<int>& pipe_write_fds);

namespace {

constexpr uint64_t kNsPerSec = 1000000000ull;

// Đồng hồ đơn điệu: mọi mốc thời gian trong file này chỉ dùng để đo khoảng
// cách nên CLOCK_MONOTONIC là đúng loại (không nhảy khi NTP chỉnh giờ).
uint64_t now_mono_ns() {
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) return 0;
    return static_cast<uint64_t>(ts.tv_sec) * kNsPerSec +
           static_cast<uint64_t>(ts.tv_nsec);
}

// ---------------------------------------------------------------------------
// Định tuyến sang pipe
// ---------------------------------------------------------------------------

class Router {
public:
    explicit Router(const std::vector<int>& fds, const NetworkPolicy& network)
        : fds_(fds), routed_(fds.size(), 0), capacity_(fds.size(), 0) {
        policy_.configure(network.allowed_udp_sources,
                          network.max_udp_datagrams_per_sec, &policy_error_);
    }

    // Đặt non-blocking và đo dung lượng pipe. Trả về false nếu fd hỏng.
    bool prepare() {
        if (!policy_error_.empty()) {
            std::fprintf(stderr, "[ingest] %s\n", policy_error_.c_str());
            return false;
        }
        for (size_t i = 0; i < fds_.size(); ++i) {
            const int fd = fds_[i];
            if (fd < 0) {
                std::fprintf(stderr, "[ingest] fd pipe cho node %zu không hợp lệ\n", i + 1);
                return false;
            }
            const int fl = ::fcntl(fd, F_GETFL);
            if (fl < 0) {
                std::perror("[ingest] fcntl(F_GETFL)");
                return false;
            }
            if (::fcntl(fd, F_SETFL, fl | O_NONBLOCK) < 0) {
                std::perror("[ingest] fcntl(F_SETFL, O_NONBLOCK)");
                return false;
            }
#ifdef F_SETPIPE_SZ
            // Pipe rộng hơn = chịu được cụm gói dài hơn khi node đang bận FFT.
            // Thất bại là chấp nhận được (vượt /proc/sys/fs/pipe-max-size, hoặc
            // fd không phải pipe): chỉ giảm sức chịu tải, không sai chức năng.
            (void)::fcntl(fd, F_SETPIPE_SZ, 1 << 20);
            const int cap = ::fcntl(fd, F_GETPIPE_SZ);
            capacity_[i] = cap > 0 ? static_cast<size_t>(cap) : 0;
#endif
        }
        return true;
    }

    // Khung dị dạng / bị cắt cụt ở tầng dưới.
    void note_invalid() {
        ++received_;
        ++invalid_;
    }

    void deliver(const uint8_t* buf, size_t len, uint64_t source_id) {
        if (std::find(raw_sources_.begin(), raw_sources_.end(), source_id) ==
            raw_sources_.end()) {
            raw_sources_.push_back(source_id);
            char ip[INET_ADDRSTRLEN] = "?";
            in_addr addr{};
            addr.s_addr = static_cast<uint32_t>(source_id);
            (void)::inet_ntop(AF_INET, &addr, ip, sizeof(ip));
            const unsigned b0 = len > 0 ? buf[0] : 0;
            const unsigned b1 = len > 1 ? buf[1] : 0;
            const unsigned version = len > 2 ? buf[2] : 0;
            const unsigned node_id = len > 3 ? buf[3] : 0;
            std::fprintf(stderr,
                         "[ingest] datagram thô từ %s: len=%zu, đầu=%02x%02x, "
                         "version=%u, node_id=%u\n",
                         ip, len, b0, b1, version, node_id);
        }
        const uint64_t now = now_mono_ns();
        if (!admit_source(static_cast<uint32_t>(source_id), now)) return;
        ++received_;

        size_t frame = 0;
        if (csi_validate(buf, len, &frame)) {
            route_frame(buf, frame, source_id);
            return;
        }

        std::vector<uint8_t> complete;
        const ReassemblyResult result =
            reassembler_.push(buf, len, source_id, now, &complete);
        if (result == ReassemblyResult::kRejected) {
            ++invalid_;
            return;
        }
        if (result == ReassemblyResult::kComplete)
            route_frame(complete.data(), complete.size(), source_id);
    }

    // In thống kê một dòng mỗi giây, kèm cảnh báo rơi gói (cũng bị chặn nhịp
    // ở một lần mỗi giây).
    void tick(uint64_t now_ns) {
        reassembler_.expire(now_ns);
        if (last_report_ns_ == 0) {
            last_report_ns_ = now_ns;
            return;
        }
        if (now_ns - last_report_ns_ < kNsPerSec) return;
        last_report_ns_ = now_ns;

        const uint64_t dropped = dropped_full_ + dropped_epipe_ + dropped_err_ + torn_;

        std::string per_node;
        char tmp[64];
        for (size_t i = 0; i < routed_.size(); ++i) {
            const int n = std::snprintf(tmp, sizeof(tmp), " n%zu=%llu", i + 1,
                                        static_cast<unsigned long long>(routed_[i]));
            if (n > 0) per_node.append(tmp, static_cast<size_t>(n));
        }

        std::fprintf(stderr,
                     "[ingest] rx=%llu invalid=%llu badnode=%llu policy=%llu "
                     "rate=%llu inflight=%zu dropped=%llu |%s\n",
                     static_cast<unsigned long long>(received_),
                     static_cast<unsigned long long>(invalid_),
                     static_cast<unsigned long long>(bad_node_),
                     static_cast<unsigned long long>(rejected_source_),
                     static_cast<unsigned long long>(rate_limited_),
                     reassembler_.inflight(),
                     static_cast<unsigned long long>(dropped),
                     per_node.c_str());

        if (dropped > last_dropped_) {
            std::fprintf(stderr,
                         "[ingest] CẢNH BÁO: bỏ %llu khung trong 1 s "
                         "(tổng %llu: pipe đầy %llu, EPIPE %llu, lỗi %llu, ghi thiếu %llu)\n",
                         static_cast<unsigned long long>(dropped - last_dropped_),
                         static_cast<unsigned long long>(dropped),
                         static_cast<unsigned long long>(dropped_full_),
                         static_cast<unsigned long long>(dropped_epipe_),
                         static_cast<unsigned long long>(dropped_err_),
                         static_cast<unsigned long long>(torn_));
            if (last_errno_ != 0) {
                std::fprintf(stderr, "[ingest] lỗi ghi gần nhất: %s\n",
                             std::strerror(last_errno_));
                last_errno_ = 0;
            }
            last_dropped_ = dropped;
        }
        std::fflush(stderr);
    }

private:
    bool admit_source(uint32_t source_network_order, uint64_t now_ns) {
        const UdpAdmission result = policy_.admit(source_network_order, now_ns);
        if (result == UdpAdmission::kSourceRejected) ++rejected_source_;
        if (result == UdpAdmission::kRateLimited) ++rate_limited_;
        return result == UdpAdmission::kAllowed;
    }

    void route_frame(const uint8_t* buf, size_t frame, uint64_t source_id) {
        // Đọc header qua memcpy: payload trong buffer ring không đảm bảo căn
        // chỉnh, và ta chỉ cần đúng một trường.
        CsiHeader h;
        std::memcpy(&h, buf, sizeof(h));

        const uint64_t pair_key = (source_id << 8u) | h.node_id;
        if (std::find(source_node_pairs_.begin(), source_node_pairs_.end(),
                      pair_key) == source_node_pairs_.end()) {
            source_node_pairs_.push_back(pair_key);
            char ip[INET_ADDRSTRLEN] = "?";
            in_addr addr{};
            addr.s_addr = static_cast<uint32_t>(source_id);
            (void)::inet_ntop(AF_INET, &addr, ip, sizeof(ip));
            std::fprintf(stderr,
                         "[ingest] nguồn %s khai báo node_id=%u, wire=v%u, "
                         "%u sóng mang/%u MHz\n",
                         ip, static_cast<unsigned>(h.node_id),
                         static_cast<unsigned>(h.version),
                         static_cast<unsigned>(h.n_subcarriers),
                         static_cast<unsigned>(h.bandwidth_mhz));
        }

        const size_t idx = static_cast<size_t>(h.node_id) - 1u;  // node_id != 0 đã được validate
        if (idx >= fds_.size()) {
            ++bad_node_;
            return;
        }

        // POSIX chỉ đảm bảo ghi pipe nguyên khối khi <= PIPE_BUF. Khung nhiều
        // sóng mang vượt ngưỡng đó, nên phải tự kiểm tra chỗ trống trước: một
        // lần ghi thiếu sẽ làm lệch khung của cả luồng phía sau.
        if (!has_room(idx, frame)) {
            ++dropped_full_;
            return;
        }

        ssize_t w;
        do {
            w = ::write(fds_[idx], buf, frame);
        } while (w < 0 && errno == EINTR);

        if (w < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                ++dropped_full_;
            } else if (errno == EPIPE) {
                // Node chết; supervisor sẽ dựng lại. Giữ nguyên fd.
                ++dropped_epipe_;
            } else {
                ++dropped_err_;
                last_errno_ = errno;
            }
            return;
        }
        if (static_cast<size_t>(w) != frame) {
            // Không nên xảy ra sau has_room(); nếu có thì luồng đã lệch khung.
            // Phía node tự đồng bộ lại bằng magic "FC", ta chỉ ghi nhận.
            ++torn_;
            return;
        }
        ++routed_[idx];
    }

    bool has_room(size_t i, size_t need) const {
        if (capacity_[i] == 0) return true;  // không đo được dung lượng -> cứ thử
        int pending = 0;
        if (::ioctl(fds_[i], FIONREAD, &pending) != 0 || pending < 0) return true;
        if (static_cast<size_t>(pending) >= capacity_[i]) return false;
        return capacity_[i] - static_cast<size_t>(pending) >= need;
    }

    std::vector<int> fds_;
    std::vector<uint64_t> routed_;
    std::vector<size_t> capacity_;
    std::vector<uint64_t> raw_sources_;
    std::vector<uint64_t> source_node_pairs_;
    CsiReassembler reassembler_;
    UdpAdmissionPolicy policy_;
    std::string policy_error_;

    uint64_t received_ = 0;
    uint64_t invalid_ = 0;
    uint64_t rejected_source_ = 0;
    uint64_t rate_limited_ = 0;
    uint64_t bad_node_ = 0;
    uint64_t dropped_full_ = 0;
    uint64_t dropped_epipe_ = 0;
    uint64_t dropped_err_ = 0;
    uint64_t torn_ = 0;
    uint64_t last_dropped_ = 0;
    uint64_t last_report_ns_ = 0;
    int last_errno_ = 0;
};

// ---------------------------------------------------------------------------
// Socket
// ---------------------------------------------------------------------------

int open_socket(uint16_t port, const std::string& bind_address) {
    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        std::perror("[ingest] socket");
        return -1;
    }

    int one = 1;
    if (::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one)) != 0) {
        std::perror("[ingest] setsockopt(SO_REUSEADDR)");
        ::close(fd);
        return -1;
    }

    // CSI về theo cụm; bộ đệm nhận mặc định (208 KiB) là quá nhỏ ở 4096 sóng
    // mang. Thất bại chỉ làm tăng tỉ lệ rơi ở tầng kernel nên không phải lỗi.
    int rcvbuf = 8 * 1024 * 1024;
    if (::setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf)) != 0) {
        std::perror("[ingest] setsockopt(SO_RCVBUF) (bỏ qua)");
    }

    struct sockaddr_in addr;
    std::memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    if (::inet_pton(AF_INET, bind_address.c_str(), &addr.sin_addr) != 1) {
        std::fprintf(stderr, "[ingest] udp_bind không phải IPv4 hợp lệ: %s\n",
                     bind_address.c_str());
        ::close(fd);
        return -1;
    }
    addr.sin_port = htons(port);
    if (::bind(fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) != 0) {
        std::perror("[ingest] bind");
        ::close(fd);
        return -1;
    }
    return fd;
}

#if defined(FASTC_HAVE_URING)

// ---------------------------------------------------------------------------
// Backend io_uring: recvmsg multishot + provided buffer ring
// ---------------------------------------------------------------------------

}  // namespace
}  // namespace fastc

#include <liburing.h>

namespace fastc {
namespace {

// Giữ đúng kích thước ring đã chạy ở FastC/Workers.cpp. Đây đồng thời là số
// CQE tối đa được lấy theo lô và số provided buffer.
constexpr unsigned kUringEntries = 4096;
constexpr unsigned kNumBufs = 4096;  // buffer ring bắt buộc là luỹ thừa của 2
constexpr int kBufGroup = 1;
constexpr uint64_t kRecvTag = 1;  // phân biệt CQE của ta với CQE nội bộ liburing
constexpr unsigned kQueuedReceives = 128;

constexpr size_t align_up64(size_t v) { return (v + 63u) & ~static_cast<size_t>(63u); }

// Mỗi buffer phải chứa io_uring_recvmsg_out + name + control + payload.
constexpr size_t kNameLen = sizeof(struct sockaddr_in);
// FastC2 phân mảnh khung 4096 sóng mang dưới MTU; buffer nhận UDP chỉ cần chứa
// một datagram, không cấp 16 KiB cho mỗi trong số 4096 buffer.
const size_t kBufSize =
    align_up64(sizeof(struct io_uring_recvmsg_out) + kNameLen + kMaxCsiDatagram);

bool arm_multishot(struct io_uring* ring, int sock, struct msghdr* tmpl) {
    struct io_uring_sqe* sqe = io_uring_get_sqe(ring);
    if (sqe == nullptr) return false;
    io_uring_prep_recvmsg_multishot(sqe, sock, tmpl, 0);
    sqe->flags |= IOSQE_BUFFER_SELECT;
    sqe->buf_group = static_cast<__u16>(kBufGroup);
    io_uring_sqe_set_data64(sqe, kRecvTag);
    return true;
}

// Một số kernel cho phép io_uring nhưng vô hiệu hoá riêng provided-buffer
// ring. Khi đó vẫn giữ đường nhận trên io_uring bằng một lô recvmsg one-shot
// luôn được nạp lại. Đây không phải recvmmsg: socket vẫn do SQ/CQ của io_uring
// điều khiển và có kQueuedReceives request đồng thời.
struct QueuedReceive {
    struct sockaddr_in peer{};
    struct iovec iov{};
    struct msghdr msg{};
};

bool arm_queued(struct io_uring* ring, int sock, QueuedReceive* slot,
                unsigned index) {
    struct io_uring_sqe* sqe = io_uring_get_sqe(ring);
    if (sqe == nullptr) return false;
    slot->msg.msg_namelen = sizeof(slot->peer);
    slot->msg.msg_flags = 0;
    io_uring_prep_recvmsg(sqe, sock, &slot->msg, 0);
    io_uring_sqe_set_data64(sqe, static_cast<uint64_t>(index) + 1u);
    return true;
}

int run_uring_queued(struct io_uring* ring, int sock, Router& router) {
    std::vector<uint8_t> buffers(static_cast<size_t>(kQueuedReceives) *
                                 kMaxCsiDatagram);
    std::vector<QueuedReceive> slots(kQueuedReceives);
    std::vector<struct io_uring_cqe*> cqes(kQueuedReceives);

    for (unsigned i = 0; i < kQueuedReceives; ++i) {
        QueuedReceive& s = slots[i];
        s.iov.iov_base = buffers.data() + static_cast<size_t>(i) * kMaxCsiDatagram;
        s.iov.iov_len = kMaxCsiDatagram;
        s.msg.msg_name = &s.peer;
        s.msg.msg_namelen = sizeof(s.peer);
        s.msg.msg_iov = &s.iov;
        s.msg.msg_iovlen = 1;
        if (!arm_queued(ring, sock, &s, i)) return 1;
    }
    int rc = io_uring_submit(ring);
    if (rc < 0) {
        std::fprintf(stderr, "[ingest] io_uring submit queued: %s\n",
                     std::strerror(-rc));
        return 1;
    }
    std::fprintf(stderr,
                 "[ingest] backend io_uring queued (%u recvmsg đang chờ)\n",
                 kQueuedReceives);

    for (;;) {
        struct io_uring_cqe* first = nullptr;
        struct __kernel_timespec ts{0, 200000000};
        const int wr = io_uring_wait_cqe_timeout(ring, &first, &ts);
        if (wr == -ETIME || wr == -EINTR || wr == -EAGAIN) {
            router.tick(now_mono_ns());
            continue;
        }
        if (wr < 0) {
            std::fprintf(stderr, "[ingest] io_uring wait queued: %s\n",
                         std::strerror(-wr));
            return 1;
        }

        const unsigned count = io_uring_peek_batch_cqe(
            ring, cqes.data(), kQueuedReceives);
        bool fatal = false;
        for (unsigned i = 0; i < count; ++i) {
            struct io_uring_cqe* cqe = cqes[i];
            const uint64_t tag = io_uring_cqe_get_data64(cqe);
            if (tag == 0 || tag > kQueuedReceives) {
                fatal = true;
                continue;
            }
            const unsigned index = static_cast<unsigned>(tag - 1u);
            QueuedReceive& s = slots[index];
            if (cqe->res > 0) {
                if ((s.msg.msg_flags & MSG_TRUNC) != 0 ||
                    static_cast<size_t>(cqe->res) > kMaxCsiDatagram) {
                    router.note_invalid();
                } else {
                    uint64_t source_id = 0;
                    if (s.peer.sin_family == AF_INET)
                        source_id = static_cast<uint64_t>(s.peer.sin_addr.s_addr);
                    router.deliver(static_cast<const uint8_t*>(s.iov.iov_base),
                                   static_cast<size_t>(cqe->res), source_id);
                }
            } else if (cqe->res < 0) {
                const int e = -cqe->res;
                if (e != EINTR && e != EAGAIN && e != ECONNREFUSED &&
                    e != ECANCELED) {
                    std::fprintf(stderr, "[ingest] io_uring recvmsg queued: %s\n",
                                 std::strerror(e));
                    fatal = true;
                }
            }
            if (!fatal && !arm_queued(ring, sock, &s, index)) fatal = true;
        }
        io_uring_cq_advance(ring, count);
        if (fatal) return 1;
        rc = io_uring_submit(ring);
        if (rc < 0 && rc != -EINTR && rc != -EAGAIN) {
            std::fprintf(stderr, "[ingest] io_uring resubmit queued: %s\n",
                         std::strerror(-rc));
            return 1;
        }
        router.tick(now_mono_ns());
    }
}

int run_uring(int sock, Router& router) {
    struct io_uring ring;
    int rc = io_uring_queue_init(kUringEntries, &ring, 0);
    if (rc < 0) {
        std::fprintf(stderr, "[ingest] io_uring_queue_init: %s\n", std::strerror(-rc));
        return 1;
    }

    // Chuyển nguyên cách cấp phát/đăng ký provided-buffer ring từ
    // FastC/src/Workers.cpp thay vì phụ thuộc helper mới của liburing.
    const size_t br_size = sizeof(struct io_uring_buf_ring) +
                           static_cast<size_t>(kNumBufs) * sizeof(struct io_uring_buf);
    void* br_mem = ::mmap(nullptr, br_size, PROT_READ | PROT_WRITE,
                          MAP_ANONYMOUS | MAP_SHARED, -1, 0);
    if (br_mem == MAP_FAILED) {
        std::perror("[ingest] mmap buffer ring");
        const int queued = run_uring_queued(&ring, sock, router);
        io_uring_queue_exit(&ring);
        return queued;
    }
    struct io_uring_buf_ring* br = static_cast<struct io_uring_buf_ring*>(br_mem);
    struct io_uring_buf_reg reg;
    std::memset(&reg, 0, sizeof(reg));
    reg.ring_addr = reinterpret_cast<__u64>(br);
    reg.ring_entries = kNumBufs;
    reg.bgid = static_cast<__u16>(kBufGroup);
    rc = io_uring_register_buf_ring(&ring, &reg, 0);
    if (rc < 0) {
        std::fprintf(stderr, "[ingest] io_uring_register_buf_ring: %s\n",
                     std::strerror(-rc));
        ::munmap(br_mem, br_size);
        std::fprintf(stderr,
                     "[ingest] PBUF_RING không khả dụng, giữ backend io_uring\n");
        const int queued = run_uring_queued(&ring, sock, router);
        io_uring_queue_exit(&ring);
        return queued;
    }
    io_uring_buf_ring_init(br);

    std::vector<uint8_t> bufs(static_cast<size_t>(kNumBufs) * kBufSize);
    const int mask = io_uring_buf_ring_mask(kNumBufs);
    for (unsigned i = 0; i < kNumBufs; ++i) {
        io_uring_buf_ring_add(br, bufs.data() + static_cast<size_t>(i) * kBufSize,
                              static_cast<unsigned>(kBufSize), static_cast<unsigned short>(i),
                              mask, static_cast<int>(i));
    }
    io_uring_buf_ring_advance(br, static_cast<int>(kNumBufs));

    // Chỉ namelen/controllen của mẫu này được dùng: kernel và
    // io_uring_recvmsg_validate() dựa vào đó để tính vị trí payload.
    struct msghdr tmpl;
    std::memset(&tmpl, 0, sizeof(tmpl));
    tmpl.msg_namelen = static_cast<socklen_t>(kNameLen);
    tmpl.msg_controllen = 0;

    bool need_arm = true;
    int status = 0;

    while (status == 0) {
        if (need_arm) {
            if (!arm_multishot(&ring, sock, &tmpl)) {
                // SQ đầy: đẩy đi rồi thử lại vòng sau.
                const int sr = io_uring_submit(&ring);
                if (sr < 0 && sr != -EINTR && sr != -EAGAIN) {
                    std::fprintf(stderr, "[ingest] io_uring_submit: %s\n", std::strerror(-sr));
                    status = 1;
                    break;
                }
                continue;
            }
            need_arm = false;
        }

        struct __kernel_timespec ts;
        ts.tv_sec = 1;
        ts.tv_nsec = 0;
        struct io_uring_cqe* wait_cqe = nullptr;
        const int wr = io_uring_submit_and_wait_timeout(&ring, &wait_cqe, 1, &ts, nullptr);
        if (wr < 0 && wr != -ETIME && wr != -EINTR && wr != -EAGAIN && wr != -EBUSY) {
            std::fprintf(stderr, "[ingest] io_uring_submit_and_wait: %s\n", std::strerror(-wr));
            status = 1;
            break;
        }

        unsigned head = 0;
        unsigned seen = 0;
        int added = 0;
        struct io_uring_cqe* cqe = nullptr;

        io_uring_for_each_cqe(&ring, head, cqe) {
            ++seen;

            // CQE nội bộ của liburing (timeout khi kernel không có EXT_ARG).
            if (io_uring_cqe_get_data64(cqe) != kRecvTag) continue;

            const bool has_buf = (cqe->flags & IORING_CQE_F_BUFFER) != 0;
            const unsigned bid = cqe->flags >> 16;

            // Nạp lại multishot TRƯỚC khi xét mã lỗi: kernel có thể huỷ đăng ký
            // kèm theo một CQE lỗi, xét sai thứ tự là ingest im lặng mãi mãi.
            if ((cqe->flags & IORING_CQE_F_MORE) == 0) need_arm = true;

            uint8_t* base = nullptr;
            if (has_buf && bid < kNumBufs) {
                base = bufs.data() + static_cast<size_t>(bid) * kBufSize;
            }

            // Trả buffer trên MỌI đường thoát, kể cả đường lỗi.
            auto recycle = [&]() {
                if (base == nullptr) return;
                io_uring_buf_ring_add(br, base, static_cast<unsigned>(kBufSize),
                                      static_cast<unsigned short>(bid), mask, added);
                ++added;
                base = nullptr;
            };

            if (cqe->res < 0) {
                recycle();
                const int e = -cqe->res;
                if (e == ENOBUFS || e == EINTR || e == EAGAIN || e == ECONNREFUSED ||
                    e == ECANCELED) {
                    continue;  // tạm thời: chỉ cần nạp lại multishot
                }
                std::fprintf(stderr, "[ingest] recvmsg multishot: %s\n", std::strerror(e));
                status = 1;
                continue;
            }
            if (cqe->res == 0 || base == nullptr) {
                recycle();
                continue;
            }

            struct io_uring_recvmsg_out* o =
                io_uring_recvmsg_validate(base, cqe->res, &tmpl);
            if (o == nullptr) {
                router.note_invalid();
                recycle();
                continue;
            }
            if ((o->flags & MSG_TRUNC) != 0) {
                // Datagram lớn hơn buffer: phần thiếu không thể khôi phục.
                router.note_invalid();
                recycle();
                continue;
            }

            const void* payload = io_uring_recvmsg_payload(o, &tmpl);
            const unsigned plen = io_uring_recvmsg_payload_length(
                o, static_cast<int>(cqe->res), &tmpl);
            uint64_t source_id = 0;
            if (o->namelen >= sizeof(sockaddr_in)) {
                sockaddr_in peer{};
                std::memcpy(&peer, io_uring_recvmsg_name(o), sizeof(peer));
                if (peer.sin_family == AF_INET)
                    source_id = static_cast<uint64_t>(peer.sin_addr.s_addr);
            }
            router.deliver(static_cast<const uint8_t*>(payload), plen,
                           source_id);
            recycle();
        }

        if (added > 0) io_uring_buf_ring_advance(br, added);
        if (seen > 0) io_uring_cq_advance(&ring, seen);

        router.tick(now_mono_ns());
    }

    (void)io_uring_unregister_buf_ring(&ring, kBufGroup);
    ::munmap(br_mem, br_size);
    io_uring_queue_exit(&ring);
    return status;
}

#endif  // FASTC_HAVE_URING

// ---------------------------------------------------------------------------
// Backend dự phòng: recvmmsg. Hàm này luôn được biên dịch để một binary có
// liburing vẫn lùi được ở runtime khi kernel/container không hỗ trợ buffer
// ring hoặc recvmsg multishot.
// ---------------------------------------------------------------------------

int run_recvmmsg(int sock, Router& router) {
    constexpr unsigned kBatch = 32;

    std::vector<uint8_t> bufs(static_cast<size_t>(kBatch) * kMaxWirePayload);
    std::vector<struct iovec> iovs(kBatch);
    std::vector<struct mmsghdr> msgs(kBatch);
    std::vector<struct sockaddr_in> peers(kBatch);

    for (unsigned i = 0; i < kBatch; ++i) {
        iovs[i].iov_base = bufs.data() + static_cast<size_t>(i) * kMaxWirePayload;
        iovs[i].iov_len = kMaxWirePayload;
        std::memset(&msgs[i], 0, sizeof(msgs[i]));
        msgs[i].msg_hdr.msg_iov = &iovs[i];
        msgs[i].msg_hdr.msg_iovlen = 1;
        msgs[i].msg_hdr.msg_name = &peers[i];
        msgs[i].msg_hdr.msg_namelen = sizeof(peers[i]);
    }

    for (;;) {
        struct pollfd pfd;
        pfd.fd = sock;
        pfd.events = POLLIN;
        pfd.revents = 0;

        // Chờ có giới hạn để dòng thống kê vẫn ra đều mỗi giây khi im lặng.
        const int pr = ::poll(&pfd, 1, 200);
        if (pr < 0) {
            if (errno == EINTR) continue;
            std::perror("[ingest] poll");
            return 1;
        }
        if (pr > 0 && (pfd.revents & (POLLERR | POLLNVAL)) != 0) {
            std::fprintf(stderr, "[ingest] socket hỏng (revents=0x%x)\n",
                         static_cast<unsigned>(pfd.revents));
            return 1;
        }

        if (pr > 0 && (pfd.revents & POLLIN) != 0) {
            for (;;) {
                for (unsigned i = 0; i < kBatch; ++i) {
                    msgs[i].msg_hdr.msg_namelen = sizeof(peers[i]);
                    msgs[i].msg_hdr.msg_flags = 0;
                }
                const int n = ::recvmmsg(sock, msgs.data(), kBatch, MSG_DONTWAIT, nullptr);
                if (n < 0) {
                    if (errno == EINTR) continue;
                    if (errno == EAGAIN || errno == EWOULDBLOCK) break;
                    std::perror("[ingest] recvmmsg");
                    return 1;
                }
                if (n == 0) break;

                for (int i = 0; i < n; ++i) {
                    const struct mmsghdr& m = msgs[static_cast<size_t>(i)];
                    if ((m.msg_hdr.msg_flags & MSG_TRUNC) != 0) {
                        router.note_invalid();
                        continue;
                    }
                    uint64_t source_id = 0;
                    const sockaddr_in& peer = peers[static_cast<size_t>(i)];
                    if (peer.sin_family == AF_INET)
                        source_id = static_cast<uint64_t>(peer.sin_addr.s_addr);
                    router.deliver(static_cast<const uint8_t*>(m.msg_hdr.msg_iov->iov_base),
                                   m.msg_len, source_id);
                }
                if (static_cast<unsigned>(n) < kBatch) break;
            }
        }

        router.tick(now_mono_ns());
    }
}

}  // namespace

// ---------------------------------------------------------------------------

int run_ingest(const IngestConfig& cfg, const std::vector<int>& pipe_write_fds) {
    if (pipe_write_fds.empty()) {
        std::fprintf(stderr, "[ingest] không có pipe nào để định tuyến\n");
        return 1;
    }
    if (cfg.n_nodes > 0 && static_cast<size_t>(cfg.n_nodes) != pipe_write_fds.size()) {
        std::fprintf(stderr, "[ingest] n_nodes=%d nhưng có %zu pipe\n", cfg.n_nodes,
                     pipe_write_fds.size());
        return 1;
    }

    // Node chết -> write() trả EPIPE thay vì giết cả tiến trình ingest.
    struct sigaction sa;
    std::memset(&sa, 0, sizeof(sa));
    sa.sa_handler = SIG_IGN;
    if (::sigaction(SIGPIPE, &sa, nullptr) != 0) {
        std::perror("[ingest] sigaction(SIGPIPE)");
        return 1;
    }

    Router router(pipe_write_fds, cfg.network);
    if (!router.prepare()) return 1;

    const int sock = open_socket(cfg.port, cfg.network.udp_bind);
    if (sock < 0) return 1;

#if defined(FASTC_HAVE_URING)
    std::fprintf(stderr, "[ingest] nghe UDP :%u, %zu node, backend io_uring\n",
                 static_cast<unsigned>(cfg.port), pipe_write_fds.size());
    int rc = run_uring(sock, router);
    if (rc != 0) {
        std::fprintf(stderr,
                     "[ingest] io_uring không khả dụng, chuyển sang backend recvmmsg\n");
        rc = run_recvmmsg(sock, router);
    }
#else
    std::fprintf(stderr, "[ingest] nghe UDP :%u, %zu node, backend recvmmsg\n",
                 static_cast<unsigned>(cfg.port), pipe_write_fds.size());
    const int rc = run_recvmmsg(sock, router);
#endif

    ::close(sock);
    return rc;
}

// Adapter cho supervisor (khai báo ở src/supervisor/child_api.h). Supervisor
// chỉ biết cổng và các fd; nó không cần biết IngestConfig.
int run_ingest_child(uint16_t udp_port, const NetworkPolicy& network,
                     const std::vector<int>& pipe_write_fds) {
    IngestConfig cfg;
    cfg.port = udp_port;
    cfg.n_nodes = static_cast<int>(pipe_write_fds.size());
    cfg.network = network;
    return run_ingest(cfg, pipe_write_fds);
}

}  // namespace fastc
