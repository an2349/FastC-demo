// Tiến trình giám sát và điểm vào của fastc2.
//
// Cây tiến trình:
//     fastc2 (cha, chỉ giám sát)
//       |- ingest        : nhận UDP, định tuyến theo node_id
//       |- node 1..N     : DSP, chỉ xuất ĐẠI LƯỢNG VÔ HƯỚNG (NodeReport)
//       `- api           : fusion + HTTP/SSE (fusion chạy chung tiến trình)
//
// Bốn lỗi của dự án cũ mà file này tồn tại để không lặp lại:
//   1. Không chặn SIGPIPE -> một request HTTP bị huỷ giết chết cả tiến trình.
//      Dòng lệnh ĐẦU TIÊN của main() là signal(SIGPIPE, SIG_IGN).
//   2. Fork con TRƯỚC khi kiểm tra cấu hình và cổng -> broker chết lúc khởi
//      động để lại đàn con mồ côi giữ cổng vĩnh viễn. Ở đây mọi thứ có thể
//      hỏng (config, pipe, bind UDP, bind TCP) được kiểm TRƯỚC mọi fork.
//   3. usleep(10000) phẳng khi con chết -> bão fork ~100 lần/giây với mọi lỗi
//      tất định. Ở đây là backoff luỹ thừa có trần và có ngưỡng bỏ cuộc.
//   4. Cha đóng đầu ghi của ống sau lần fork đầu -> tiến trình được hồi sinh
//      thừa kế một fd đã đóng và "sống mà điếc". Ở đây cha TẠO MỌI ỐNG ĐÚNG
//      MỘT LẦN trong prepare() và giữ cả bốn đầu suốt đời tiến trình. Con hồi
//      sinh thừa kế lại đúng những fd còn sống đó, nên KHÔNG bao giờ phải dựng
//      lại ống và KHÔNG bao giờ phải khởi động lại tiến trình anh em.
//
// Hệ quả (đây là điểm khác biệt lớn nhất so với bản trước): một con chết thì
// CHỈ con đó chạy lại. ingest và api giữ nguyên pid suốt đời hệ thống.

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/prctl.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

#include <bit>
#include <array>
#include <cerrno>
#include <cmath>
#include <complex>
#include <csignal>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <deque>
#include <exception>
#include <optional>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "child_api.h"
#include "fastc/fusion.h"
#include "fastc/mac.h"
#include "fastc/node.h"
#include "fastc/observation.h"
#include "fastc/wire.h"

namespace {

using fastc::CsiHeader;
using fastc::NodeConfig;
using fastc::NodeProcessor;
using fastc::NodeReport;
using fastc::SiteConfig;

// Giải mã I/Q bằng memcpy thẳng từ dây: chỉ đúng trên máy little-endian.
static_assert(std::endian::native == std::endian::little,
              "wire.h quy định int16 little-endian; cần hoán byte trên máy big-endian");

// --------------------------------------------------------------------------
// Hằng số chính sách
// --------------------------------------------------------------------------
constexpr int64_t kBackoffStartMs = 100;
constexpr int64_t kBackoffCapMs = 30000;
constexpr int64_t kAliveResetMs = 60000;    // sống đủ lâu -> tha bổng backoff
constexpr int64_t kFailWindowMs = 300000;   // cửa sổ đếm hỏng: 5 phút
constexpr size_t kMaxFailsInWindow = 10;    // hỏng quá số này -> bỏ cuộc
constexpr int64_t kStopGraceMs = 3000;      // SIGTERM -> SIGKILL
constexpr int64_t kPollMs = 100;
constexpr int64_t kReportIntervalMs = 1000; // nhịp phát NodeReport

constexpr size_t kNone = static_cast<size_t>(-1);

// --------------------------------------------------------------------------
// Ghi/đọc đầy đủ
// --------------------------------------------------------------------------
bool write_all(int fd, const void* data, size_t len) {
    const uint8_t* p = static_cast<const uint8_t*>(data);
    size_t off = 0;
    while (off < len) {
        ssize_t n = write(fd, p + off, len - off);
        if (n < 0) {
            if (errno == EINTR) continue;
            return false;
        }
        if (n == 0) return false;
        off += static_cast<size_t>(n);
    }
    return true;
}

// --------------------------------------------------------------------------
// Nhật ký
//
// Cha và cả bốn/năm con dùng CHUNG một stderr (cùng một open file description).
// Bản trước ghi mỗi dòng bằng nhiều lệnh: fprintf(tiền tố) + vfprintf(thân) +
// fputc('\n'). Mỗi lệnh là một write(2) riêng, nên ba tiến trình ghi cùng lúc
// cho ra thứ này:
//
//   [..] info [288290] [..] info [288291] node 1: ...node 2: ...
//
// POSIX bảo đảm một write(2) không quá PIPE_BUF byte vào ống là NGUYÊN TỬ. Vậy
// nên ở đây mỗi dòng -- kể cả '\n' cuối -- được dựng trọn vẹn trong một bộ đệm
// trên stack rồi đẩy đi bằng ĐÚNG MỘT write(2) vào fd 2. Dòng dài hơn giới hạn
// bị CẮT chứ không bị tách làm hai lần ghi.
//
// Không dùng stdio ở đây: FILE* có bộ đệm riêng, fork() nhân đôi bộ đệm đó và
// mọi bảo đảm nguyên tử đều tan biến.
// --------------------------------------------------------------------------

// 1024 < PIPE_BUF (4096 trên Linux) nên một dòng luôn ghi nguyên tử. Byte cuối
// của bộ đệm để dành cho '\n'.
constexpr size_t kLogLineMax = 1024;

// Nối văn bản đã format vào line[off..cap) theo đúng ngữ nghĩa cắt của
// snprintf; trả về offset mới. cap là số byte được phép dùng (chưa tính '\n').
size_t append_fmt(char* line, size_t cap, size_t off, const char* fmt, va_list ap) {
    if (off >= cap) return off;
    const int n = vsnprintf(line + off, cap - off, fmt, ap);
    if (n <= 0) return off;  // n < 0: lỗi format; n == 0: không thêm gì
    const size_t add = static_cast<size_t>(n);
    const size_t room = cap - off - 1;  // vsnprintf luôn chừa chỗ cho NUL
    return off + (add < room ? add : room);
}

// Ghi một dòng thô (không tiền tố) bằng một write(2). fmt PHẢI tự mang '\n'.
void log_raw(const char* fmt, ...) __attribute__((format(printf, 1, 2)));

void log_raw(const char* fmt, ...) {
    char line[kLogLineMax];
    va_list ap;
    va_start(ap, fmt);
    const size_t off = append_fmt(line, sizeof(line), 0, fmt, ap);
    va_end(ap);
    if (off > 0) write_all(2, line, off);
}

void log_msg(const char* level, const char* fmt, ...)
    __attribute__((format(printf, 2, 3)));

void log_msg(const char* level, const char* fmt, ...) {
    char line[kLogLineMax];
    const size_t cap = sizeof(line) - 1;  // chừa một byte cho '\n'

    timespec ts{};
    clock_gettime(CLOCK_REALTIME, &ts);
    tm tmv{};
    char stamp[32] = "??:??:??";
    if (localtime_r(&ts.tv_sec, &tmv) != nullptr) {
        strftime(stamp, sizeof(stamp), "%H:%M:%S", &tmv);
    }

    size_t off = 0;
    {
        const int n = snprintf(line, cap, "[%s.%03ld] %-5s [%d] ", stamp,
                               ts.tv_nsec / 1000000L, level,
                               static_cast<int>(getpid()));
        if (n < 0) return;
        off = (static_cast<size_t>(n) < cap) ? static_cast<size_t>(n) : cap - 1;
    }

    va_list ap;
    va_start(ap, fmt);
    off = append_fmt(line, cap, off, fmt, ap);
    va_end(ap);

    line[off++] = '\n';
    write_all(2, line, off);  // ĐÚNG một lệnh ghi: dòng không thể bị xé
}

// --------------------------------------------------------------------------
// Đồng hồ. Dự án cũ không gọi hàm thời gian nào; mọi hằng số ở đây đều đo thật.
// --------------------------------------------------------------------------
int64_t now_ms() {
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<int64_t>(ts.tv_sec) * 1000 +
           static_cast<int64_t>(ts.tv_nsec / 1000000L);
}

uint64_t now_ns_realtime() {
    timespec ts{};
    clock_gettime(CLOCK_REALTIME, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ull +
           static_cast<uint64_t>(ts.tv_nsec);
}

// Ngủ có thể bị SIGCHLD cắt ngang -- đó là điều ta MUỐN: con chết thì tỉnh ngay.
void sleep_ms(int64_t ms) {
    if (ms <= 0) return;
    timespec req{};
    req.tv_sec = static_cast<time_t>(ms / 1000);
    req.tv_nsec = static_cast<long>((ms % 1000) * 1000000);
    nanosleep(&req, nullptr);
}

// --------------------------------------------------------------------------
// Tín hiệu
// --------------------------------------------------------------------------
volatile sig_atomic_t g_stop_signal = 0;

void on_stop_signal(int sig) { g_stop_signal = sig; }
void on_sigchld(int) { /* chỉ để cắt nanosleep */ }

void install_handler(int sig, void (*fn)(int)) {
    struct sigaction sa {};
    sa.sa_handler = fn;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = 0;  // KHÔNG SA_RESTART: vòng lặp giám sát phải thấy EINTR
    if (sigaction(sig, &sa, nullptr) != 0) {
        log_msg("warn", "sigaction(%d) hỏng: %s", sig, strerror(errno));
    }
}

// --------------------------------------------------------------------------
// Kiểm tra cổng TRƯỚC khi fork
// --------------------------------------------------------------------------
bool probe_bind(int sock_type, uint16_t port, const std::string& bind_address,
                std::string* err) {
    int fd = socket(AF_INET, sock_type | SOCK_CLOEXEC, 0);
    if (fd < 0) {
        *err = std::string("socket(): ") + strerror(errno);
        return false;
    }
    int on = 1;
    if (setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &on,
                   static_cast<socklen_t>(sizeof(on))) != 0) {
        *err = std::string("SO_REUSEADDR: ") + strerror(errno);
        close(fd);
        return false;
    }
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    if (inet_pton(AF_INET, bind_address.c_str(), &addr.sin_addr) != 1) {
        *err = "địa chỉ IPv4 bind không hợp lệ: " + bind_address;
        close(fd);
        return false;
    }
    addr.sin_port = htons(port);
    bool ok = true;
    if (bind(fd, reinterpret_cast<const sockaddr*>(&addr),
             static_cast<socklen_t>(sizeof(addr))) != 0) {
        *err = std::string("bind(): ") + strerror(errno);
        ok = false;
    } else if (sock_type == SOCK_STREAM &&
               listen(fd, 4) != 0) {
        *err = std::string("listen(): ") + strerror(errno);
        ok = false;
    }
    close(fd);
    return ok;
}

// --------------------------------------------------------------------------
// Tiến trình con NODE (module này tự cài đặt; ingest/api do module khác)
// --------------------------------------------------------------------------

enum class FrameScan { kOk, kNeedMore, kBad };

// Luồng từ ống KHÔNG được đóng khung sẵn: một lần read() có thể trả về nửa
// khung hoặc ba khung rưỡi. csi_validate() không phân biệt được "chưa đủ dữ
// liệu" với "rác", nên ở đây kiểm phần header trước để quyết định chờ hay
// đồng bộ lại, rồi vẫn để csi_validate() phán quyết cuối cùng.
FrameScan scan_frame(const uint8_t* p, size_t avail, size_t* out_size) {
    if (avail < sizeof(CsiHeader)) return FrameScan::kNeedMore;
    CsiHeader h{};
    std::memcpy(&h, p, sizeof(h));
    const bool header_ok =
        h.magic[0] == fastc::kWireMagic0 && h.magic[1] == fastc::kWireMagic1 &&
        h.version == fastc::kWireVersion && h.node_id != 0 &&
        h.n_subcarriers != 0 && h.n_subcarriers <= fastc::kMaxSubcarriers;
    if (!header_ok) return FrameScan::kBad;
    if (avail < fastc::csi_frame_size(h.n_subcarriers)) return FrameScan::kNeedMore;
    if (!fastc::csi_validate(p, avail, out_size)) return FrameScan::kBad;
    return FrameScan::kOk;
}

// Khoảng cách hình học TX -> node này, lấy từ cấu hình hiện trường.
//
// Dùng làm mốc khử lệch đồng hồ trong phép đo cự ly: đỉnh LoS và đỉnh phản xạ
// từ người mang CÙNG một lệch đồng hồ, nên lấy hiệu hai đỉnh rồi cộng lại độ
// dài LoS đã biết sẽ ra độ dài đường đi thật. Trả về <= 0 khi không suy được.
double known_los_length(const SiteConfig& site, uint8_t node_id,
                        const fastc::MacAddress& tx_mac) {
    const fastc::NodeSite* n = nullptr;
    for (const auto& s : site.nodes) {
        if (s.id == node_id) { n = &s; break; }
    }
    if (n == nullptr) return 0.0;

    switch (site.topology) {
        case fastc::Topology::kSharedAp:
            // shared_ap đã được ingest phân loại bằng node_id. ESP promiscuous
            // có thể báo BSSID/source MAC khác nhau tuỳ loại frame; không dùng
            // metadata đó để loại một khung CSI hợp lệ của node.
            return site.ap_known ? fastc::distance(site.ap_pos, n->pos) : 0.0;
        case fastc::Topology::kColocatedTx:
            if (!n->tx_mac.empty()) {
                fastc::MacAddress expected{};
                if (!fastc::parse_mac(n->tx_mac, &expected) || expected != tx_mac)
                    return -1.0;
            }
            return fastc::distance(n->tx_pos, n->pos);
        case fastc::Topology::kMesh: {
            for (const auto& tx : site.nodes) {
                fastc::MacAddress configured{};
                if (!tx.mac.empty() && fastc::parse_mac(tx.mac, &configured) &&
                    configured == tx_mac) {
                    return fastc::distance(tx.pos, n->pos);
                }
            }
            return -1.0;
        }
    }
    return 0.0;
}

int run_node_child(uint8_t node_id, int in_fd, int out_fd, const SiteConfig& site) {
    NodeConfig cfg;
    cfg.node_id = node_id;
    struct TxStream {
        explicit TxStream(const NodeConfig& c) : proc(std::make_unique<NodeProcessor>(c)) {}
        std::unique_ptr<NodeProcessor> proc;
        uint16_t cur_nsub = 0;
        uint16_t cur_bw = 0;
        double los_len = 0.0;
    };
    std::map<fastc::MacAddress, TxStream> streams;

    // Cha giữ đầu ĐỌC của ống báo cáo suốt đời (xem giải thích bốn vai trò fd
    // ở prepare()), nên api chết KHÔNG sinh EPIPE ở đây: ống chỉ đầy dần rồi
    // write() chặn vĩnh viễn -- node "sống mà treo". Đặt O_NONBLOCK và BỎ báo
    // cáo khi ống đầy: một write() cỡ sizeof(NodeReport) vào ống là
    // nguyên tử nên hoặc lọt trọn vẹn hoặc EAGAIN, không bao giờ nửa bản ghi.
    // Bỏ bản ghi cũ là đúng: NodeReport là ảnh chụp có dấu thời gian, phát lại
    // muộn còn tệ hơn không phát.
    static_assert(sizeof(NodeReport) <= 4096,
                  "báo cáo phải nhỏ hơn PIPE_BUF thì write() mới nguyên tử");
    {
        const int fl = fcntl(out_fd, F_GETFL, 0);
        if (fl < 0 || fcntl(out_fd, F_SETFL, fl | O_NONBLOCK) < 0) {
            log_msg("warn", "node %u: không đặt được O_NONBLOCK: %s", node_id,
                    strerror(errno));
        }
    }
    uint64_t dropped = 0;

    std::vector<uint8_t> buf;
    buf.reserve(1u << 16);
    std::vector<double> amps;
    std::vector<std::complex<double>> csi;
    std::vector<uint8_t> chunk(1u << 16);

    // Chọn nguồn thời gian MỘT LẦN cho cả luồng: trộn đồng hồ thiết bị với
    // đồng hồ cục bộ giữa chừng sẽ làm RateEstimator thấy dt nhảy bậc.
    bool use_device_clock = false;
    bool clock_latched = false;

    uint64_t frames = 0, desyncs = 0;
    int64_t last_report_ms = now_ms();

    for (;;) {
        ssize_t n = read(in_fd, chunk.data(), chunk.size());
        if (n == 0) {
            // Trong cây tiến trình hiện tại nhánh này KHÔNG xảy ra: cha giữ đầu
            // ghi của ống CSI suốt đời nên ingest chết cũng không tạo EOF -- và
            // đó chính là điều ta muốn, node phải sống qua lần ingest khởi động
            // lại. Giữ nhánh này để node còn chạy đúng nếu bị chạy độc lập.
            log_msg("warn", "node %u: ingest đóng ống, thoát", node_id);
            return 0;
        }
        if (n < 0) {
            if (errno == EINTR) continue;
            log_msg("error", "node %u: read() hỏng: %s", node_id, strerror(errno));
            return 1;
        }
        buf.insert(buf.end(), chunk.begin(), chunk.begin() + n);

        size_t off = 0;
        while (off < buf.size()) {
            size_t fsize = 0;
            const FrameScan st = scan_frame(buf.data() + off, buf.size() - off, &fsize);
            if (st == FrameScan::kNeedMore) break;
            if (st == FrameScan::kBad) {
                // Đồng bộ lại: nhảy tới byte magic kế tiếp thay vì vứt cả buffer.
                ++desyncs;
                ++off;
                const void* m = std::memchr(buf.data() + off, fastc::kWireMagic0,
                                            buf.size() - off);
                off = (m == nullptr) ? buf.size()
                                     : static_cast<size_t>(static_cast<const uint8_t*>(m) -
                                                           buf.data());
                if ((desyncs & 0xFFu) == 1u) {
                    log_msg("warn", "node %u: lệch khung (tổng %llu)", node_id,
                            static_cast<unsigned long long>(desyncs));
                }
                continue;
            }

            const uint8_t* p = buf.data() + off;
            CsiHeader h{};
            std::memcpy(&h, p, sizeof(h));
            fastc::MacAddress tx_mac = fastc::mac_from_bytes(h.tx_mac);
            if (site.topology == fastc::Topology::kSharedAp) {
                // Một stream duy nhất cho mỗi RX node. Dùng MAC AP cấu hình làm
                // khoá ổn định; nếu thiếu thì dùng khoá zero. Không chia stream
                // theo MAC mà callback promiscuous quan sát được.
                fastc::MacAddress canonical{};
                if (!site.ap_mac.empty()) fastc::parse_mac(site.ap_mac, &canonical);
                tx_mac = canonical;
                std::memcpy(h.tx_mac, tx_mac.data(), tx_mac.size());
            }
            auto stream_it = streams.find(tx_mac);
            if (stream_it == streams.end()) {
                const double los = known_los_length(site, node_id, tx_mac);
                if (los < 0.0) {
                    log_msg("warn", "node %u: bỏ gói từ TX không có trong topology",
                            node_id);
                    off += fsize;
                    continue;
                }
                if (streams.size() >= 16) {
                    log_msg("warn", "node %u: vượt trần 16 luồng TX", node_id);
                    off += fsize;
                    continue;
                }
                stream_it = streams.emplace(
                    std::piecewise_construct,
                    std::forward_as_tuple(tx_mac),
                    std::forward_as_tuple(cfg)).first;
                stream_it->second.los_len = los;
            }
            TxStream& stream = stream_it->second;

            if (!clock_latched) {
                use_device_clock = (h.t_device_ns != 0);
                clock_latched = true;
                log_msg("info", "node %u: dùng đồng hồ %s", node_id,
                        use_device_clock ? "thiết bị" : "cục bộ");
            }
            const uint64_t t_ns = use_device_clock ? h.t_device_ns : now_ns_realtime();

            if (h.n_subcarriers != stream.cur_nsub || h.bandwidth_mhz != stream.cur_bw) {
                stream.cur_nsub = h.n_subcarriers;
                stream.cur_bw = h.bandwidth_mhz;
                stream.proc->set_channel(stream.cur_nsub, stream.cur_bw, stream.los_len);
                log_msg("info", "node %u: kênh %u sóng mang, %u MHz, LoS %.2f m -> đo cự ly %s",
                        node_id, static_cast<unsigned>(stream.cur_nsub),
                        static_cast<unsigned>(stream.cur_bw), stream.los_len,
                        stream.proc->ranging_available() ? "BẬT" : "không đủ băng thông");
            }

            const size_t n_sub = h.n_subcarriers;
            amps.assign(n_sub, 0.0);
            csi.assign(n_sub, {});
            const uint8_t* iq = p + sizeof(CsiHeader);
            for (size_t k = 0; k < n_sub; ++k) {
                int16_t re = 0, im = 0;
                std::memcpy(&re, iq + k * 4u, 2);
                std::memcpy(&im, iq + k * 4u + 2u, 2);
                csi[k] = {static_cast<double>(re), static_cast<double>(im)};
                amps[k] = std::abs(csi[k]);
            }
            // Nạp CSI PHỨC: biên độ không mang trễ, nên chỉ đường này mới đo
            // được cự ly. Khi băng thông không đủ, Ranger tự từ chối và mục
            // tiêu giữ kRangeUnavailable -- không bịa số.
            stream.proc->push_frame(t_ns, amps, csi);
            ++frames;
            off += fsize;
        }
        if (off > 0) buf.erase(buf.begin(), buf.begin() + static_cast<ptrdiff_t>(off));

        // Báo cáo theo nhịp thời gian thực, không theo số khung: tốc độ gói là
        // đại lượng ĐO ĐƯỢC nên không được dùng làm đơn vị thời gian.
        const int64_t t = now_ms();
        if (t - last_report_ms >= kReportIntervalMs) {
            last_report_ms = t;
            bool any_report = false;
            for (auto& entry : streams) {
                NodeReport rep{};
                if (!entry.second.proc->make_report(&rep)) continue;
                any_report = true;
                std::copy(entry.first.begin(), entry.first.end(), rep.tx_mac);
                // sizeof(NodeReport) << PIPE_BUF nên một write() là nguyên tử:
                // bên đọc không bao giờ thấy nửa bản ghi.
                for (;;) {
                    const ssize_t w = write(out_fd, &rep, sizeof(rep));
                    if (w == static_cast<ssize_t>(sizeof(rep))) break;
                    if (w < 0 && errno == EINTR) continue;
                    if (w < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
                        // api đang khởi động lại hoặc đang chậm: bỏ ảnh chụp này.
                        ++dropped;
                        if ((dropped & 0x3Fu) == 1u) {
                            log_msg("warn", "node %u: ống báo cáo đầy, đã bỏ %llu",
                                    node_id, static_cast<unsigned long long>(dropped));
                        }
                        break;
                    }
                    log_msg("error", "node %u: ghi báo cáo hỏng: %s", node_id,
                            strerror(errno));
                    return 2;
                }
            }
            if (!any_report && (frames % 4096u) == 0u) {
                log_msg("info", "node %u: chưa đủ dữ liệu (%llu khung, %zu TX)",
                        node_id, static_cast<unsigned long long>(frames), streams.size());
            }
        }
    }
}

// --------------------------------------------------------------------------
// Bảng tiến trình con và bảng ống
// --------------------------------------------------------------------------
enum class Role { kIngest, kNode, kApi };

struct Child {
    std::string name;
    Role role = Role::kNode;
    size_t node_index = 0;  // chỉ dùng khi role == kNode
    uint8_t node_id = 0;

    pid_t pid = 0;              // 0 = chưa chạy
    bool stopping = false;      // ta chủ động giết -> không tính là hỏng
    int64_t start_ms = 0;
    int64_t next_start_ms = 0;
    int64_t backoff_ms = kBackoffStartMs;
    std::deque<int64_t> failures;
    bool given_up = false;
};

// Mỗi ống ghi rõ AI đọc và AI ghi -> việc đóng fd thừa trong con là dữ liệu,
// không phải mã viết tay cho từng con (dự án cũ viết tay và quên một fd).
struct PipePair {
    int rfd = -1;
    int wfd = -1;
    size_t reader = kNone;
    size_t writer = kNone;
    bool big = false;  // ống CSI: nới bộ đệm kernel
    std::string name;
};

class Supervisor {
public:
    Supervisor(SiteConfig site, uint16_t udp_port, uint16_t http_port)
        : site_(std::move(site)), udp_port_(udp_port), http_port_(http_port) {}

    // Dựng bảng con + toàn bộ ống. Gọi TRƯỚC mọi fork.
    bool prepare();
    int run();

private:
    size_t child_by_pid(pid_t pid) const;
    bool make_pipe(PipePair& p);
    void close_pipe(PipePair& p);
    bool spawn(size_t ci);
    [[noreturn]] void child_main(size_t ci);
    void reap();
    void describe_exit(const Child& c, int status) const;
    void note_failure(Child& c);
    void stop_children(const std::vector<size_t>& group, int64_t grace_ms);
    void shutdown();

    SiteConfig site_;
    uint16_t udp_port_;
    uint16_t http_port_;
    pid_t parent_pid_ = 0;
    std::vector<Child> children_;
    std::vector<PipePair> pipes_;
};

bool Supervisor::make_pipe(PipePair& p) {
    int fds[2] = {-1, -1};
    if (pipe(fds) != 0) {
        log_msg("error", "pipe(%s) hỏng: %s", p.name.c_str(), strerror(errno));
        return false;
    }
    p.rfd = fds[0];
    p.wfd = fds[1];
    // Ống CSI mang lưu lượng cao; bộ đệm mặc định 64 KiB làm ingest nghẽn mỗi
    // khi node bận chạy FFT. Không nới được thì vẫn chạy, chỉ kém mượt.
    if (p.big && fcntl(p.wfd, F_SETPIPE_SZ, 1 << 20) < 0) {
        log_msg("warn", "không nới được bộ đệm ống %s: %s", p.name.c_str(),
                strerror(errno));
    }
    return true;
}

void Supervisor::close_pipe(PipePair& p) {
    if (p.rfd >= 0) close(p.rfd);
    if (p.wfd >= 0) close(p.wfd);
    p.rfd = -1;
    p.wfd = -1;
}

bool Supervisor::prepare() {
    parent_pid_ = getpid();

    const size_t n = site_.nodes.size();
    children_.clear();
    pipes_.clear();

    Child ing;
    ing.name = "ingest";
    ing.role = Role::kIngest;
    children_.push_back(ing);  // chỉ số 0

    for (size_t i = 0; i < n; ++i) {
        Child c;
        c.name = "node" + std::to_string(static_cast<unsigned>(site_.nodes[i].id));
        c.role = Role::kNode;
        c.node_index = i;
        c.node_id = site_.nodes[i].id;
        children_.push_back(c);
    }

    Child api;
    api.name = "api";
    api.role = Role::kApi;
    children_.push_back(api);  // chỉ số n + 1

    const size_t ci_ingest = 0;
    const size_t ci_api = n + 1;

    pipes_.resize(2 * n);
    for (size_t i = 0; i < n; ++i) {
        PipePair& csi = pipes_[2 * i];
        csi.writer = ci_ingest;
        csi.reader = 1 + i;
        csi.big = true;
        csi.name = "csi->" + children_[1 + i].name;

        PipePair& rep = pipes_[2 * i + 1];
        rep.writer = 1 + i;
        rep.reader = ci_api;
        rep.name = children_[1 + i].name + "->fusion";
    }

    // ---- Vòng đời fd: TẠO MỘT LẦN, CHA GIỮ CẢ BỐN ĐẦU SUỐT ĐỜI --------------
    //
    // Mỗi node i có đúng hai ống, không dùng chung với node khác:
    //     csi[i]    : ingest --> node i
    //     report[i] : node i --> api
    //
    // Cha tạo chúng ở đây một lần rồi KHÔNG BAO GIỜ đóng hay tạo lại cho tới
    // shutdown(). Nhờ vậy con hồi sinh (fork lại) thừa kế đúng những fd cũ còn
    // sống, nên KHÔNG cần thay fd nóng cho tiến trình đang chạy -- điều vốn
    // không làm được -- và cũng KHÔNG cần giết anh em nó. Một node chết thì chỉ
    // node đó chạy lại; ingest và api giữ nguyên pid suốt đời hệ thống.
    //
    // Bốn vai trò fd, xét riêng câu hỏi "cha giữ bản sao này có chặn EOF của ai
    // không?" (quy tắc: KHÔNG được giữ đầu GHI của ống mà bên đọc CẦN thấy EOF):
    //
    //   1. csi[i].wfd  -- ingest ghi. Bên đọc là node i.
    //      Cha giữ  => node i KHÔNG BAO GIỜ thấy EOF, kể cả khi ingest chết.
    //      ĐÚNG Ý MUỐN: node phải sống sót qua lần ingest khởi động lại. Node
    //      không cần EOF để thoát vì lúc tắt nó nhận SIGTERM từ stop_children().
    //
    //   2. csi[i].rfd  -- node i đọc. Bên ghi là ingest.
    //      Cha giữ  => ingest không bao giờ ăn EPIPE khi node i chết; ống chỉ
    //      đầy dần. ingest đã đặt O_NONBLOCK trên các fd này nên nó nhận EAGAIN
    //      và đếm "pipe đầy" thay vì chặn. Đây cũng ĐÚNG Ý MUỐN: một node chết
    //      không được phép làm nghẽn đường nhận UDP của ba node còn lại.
    //
    //   3. report[i].wfd -- node i ghi. Bên đọc là api.
    //      Cha giữ  => api KHÔNG BAO GIỜ thấy EOF khi một node chết. ĐÚNG Ý
    //      MUỐN: luồng fusion cứ poll tiếp, node vắng mặt biểu hiện thành báo
    //      cáo cũ đi và Associator tự cho hết hạn theo thời gian.
    //
    //   4. report[i].rfd -- api đọc. Bên ghi là node i.
    //      Cha giữ  => node không ăn EPIPE khi api đang khởi động lại. Bù lại
    //      ống có thể đầy, nên run_node_child() đặt O_NONBLOCK và bỏ báo cáo
    //      khi EAGAIN (xem ở đó).
    //
    // Tóm lại: trong topology này KHÔNG bên đọc nào cần EOF -- cả hai bên đọc
    // đều PHẢI sống sót qua cái chết của bên ghi -- nên việc cha giữ cả hai đầu
    // ghi là an toàn. Đổi lại, cả hai bên ghi phải chịu được "ống đầy", và cả
    // hai đều đã dùng O_NONBLOCK.
    //
    // Mọi pipe() phải thành công TRƯỚC khi có bất kỳ fork nào.
    for (PipePair& p : pipes_) {
        if (!make_pipe(p)) {
            for (PipePair& q : pipes_) close_pipe(q);
            return false;
        }
    }
    return true;
}

size_t Supervisor::child_by_pid(pid_t pid) const {
    for (size_t i = 0; i < children_.size(); ++i) {
        if (children_[i].pid == pid) return i;
    }
    return kNone;
}

[[noreturn]] void Supervisor::child_main(size_t ci) {
    Child& c = children_[ci];

    // Tách khỏi process group của terminal: Ctrl-C chỉ đến tay cha, cha mới là
    // nơi quyết định trình tự tắt. Kèm PDEATHSIG để cha bị SIGKILL cũng không
    // để lại con mồ côi giữ cổng (đúng lỗi của dự án cũ).
    if (setpgid(0, 0) != 0) {
        log_msg("warn", "%s: setpgid() hỏng: %s", c.name.c_str(), strerror(errno));
    }
    if (prctl(PR_SET_PDEATHSIG, SIGTERM) != 0) {
        log_msg("warn", "%s: PR_SET_PDEATHSIG hỏng: %s", c.name.c_str(),
                strerror(errno));
    }
    if (getppid() != parent_pid_) _exit(0);  // cha chết ngay trước prctl

    install_handler(SIGINT, SIG_DFL);
    install_handler(SIGTERM, SIG_DFL);
    install_handler(SIGCHLD, SIG_DFL);
    // SIGPIPE vẫn giữ SIG_IGN thừa kế từ cha -- có chủ ý.

    // Kỷ luật ghi nhật ký cho con (xem phần "Nhật ký" ở đầu file).
    //
    // Con kiểu node dùng log_msg() nên đã ghi mỗi dòng bằng đúng một write(2).
    // ingest và api nằm ở module khác và ghi bằng stdio; stderr mặc định là
    // KHÔNG đệm, nghĩa là một lệnh fprintf có thể sinh nhiều write(2) và dòng
    // của chúng vẫn bị xé khi năm tiến trình cùng ghi. Chuyển stderr sang đệm
    // theo DÒNG: stdio gom cả dòng rồi xả một lần khi gặp '\n', tức cũng đúng
    // một write(2) cho mỗi dòng -- cùng kỷ luật, không phải sửa module kia.
    //
    // Đệm theo dòng (chứ không phải đệm đầy) là cố ý: chỉ phần dòng CHƯA có
    // '\n' mới có thể còn kẹt trong bộ đệm lúc _exit(), nên không mất nhật ký.
    // Bộ đệm phải sống hết đời tiến trình -> static. 1024 < PIPE_BUF (4096).
    if (c.role != Role::kNode) {
        static char stderr_buf[kLogLineMax];
        std::fflush(stderr);
        if (setvbuf(stderr, stderr_buf, _IOLBF, sizeof(stderr_buf)) != 0) {
            log_msg("warn", "%s: setvbuf(stderr) hỏng, nhật ký có thể bị xé",
                    c.name.c_str());
        }
    }

    // Vệ sinh fd theo bảng: giữ đúng đầu ống mình dùng, đóng tất cả phần còn
    // lại (kể cả đầu kia của chính ống mình).
    std::vector<int> keep_read, keep_write;
    for (PipePair& p : pipes_) {
        if (p.reader == ci) {
            keep_read.push_back(p.rfd);
        } else if (p.rfd >= 0) {
            close(p.rfd);
            p.rfd = -1;
        }
        if (p.writer == ci) {
            keep_write.push_back(p.wfd);
        } else if (p.wfd >= 0) {
            close(p.wfd);
            p.wfd = -1;
        }
    }

    int rc = 70;
    try {
        switch (c.role) {
            case Role::kIngest:
                rc = fastc::run_ingest_child(udp_port_, site_.network, keep_write);
                break;
            case Role::kApi:
                rc = fastc::run_api_child(http_port_, site_, keep_read);
                break;
            case Role::kNode:
                if (keep_read.size() != 1 || keep_write.size() != 1) {
                    log_msg("error", "%s: bảng fd sai (%zu đọc, %zu ghi)",
                            c.name.c_str(), keep_read.size(), keep_write.size());
                    rc = 71;
                } else {
                    rc = run_node_child(c.node_id, keep_read[0], keep_write[0], site_);
                }
                break;
        }
    } catch (const std::exception& e) {
        log_msg("error", "%s: ngoại lệ thoát ra: %s", c.name.c_str(), e.what());
        rc = 72;
    } catch (...) {
        log_msg("error", "%s: ngoại lệ lạ thoát ra", c.name.c_str());
        rc = 73;
    }
    std::fflush(stderr);  // _exit() không xả stdio: đẩy nốt dòng dở dang
    _exit(rc);
}

bool Supervisor::spawn(size_t ci) {
    Child& c = children_[ci];
    fflush(stderr);
    const pid_t pid = fork();
    if (pid < 0) {
        log_msg("error", "fork(%s) hỏng: %s", c.name.c_str(), strerror(errno));
        c.next_start_ms = now_ms() + c.backoff_ms;
        return false;
    }
    if (pid == 0) child_main(ci);

    c.pid = pid;
    c.stopping = false;
    c.start_ms = now_ms();
    log_msg("info", "khởi động %s pid=%d", c.name.c_str(), static_cast<int>(pid));
    return true;
}

void Supervisor::describe_exit(const Child& c, int status) const {
    if (WIFEXITED(status)) {
        const int code = WEXITSTATUS(status);
        log_msg(code == 0 ? "info" : "error", "%s (pid %d) thoát mã %d",
                c.name.c_str(), static_cast<int>(c.pid), code);
    } else if (WIFSIGNALED(status)) {
        // Dự án cũ chỉ kiểm WIFEXITED nên mọi cái chết vì tín hiệu đều IM LẶNG.
        const int sig = WTERMSIG(status);
        log_msg("error", "%s (pid %d) bị TÍN HIỆU %d (%s)%s", c.name.c_str(),
                static_cast<int>(c.pid), sig, strsignal(sig),
                WCOREDUMP(status) ? " [core dumped]" : "");
    } else {
        log_msg("warn", "%s (pid %d) đổi trạng thái lạ: 0x%x", c.name.c_str(),
                static_cast<int>(c.pid), static_cast<unsigned>(status));
    }
}

void Supervisor::note_failure(Child& c) {
    const int64_t t = now_ms();
    if (t - c.start_ms >= kAliveResetMs) {
        c.backoff_ms = kBackoffStartMs;
        c.failures.clear();
    }
    c.failures.push_back(t);
    while (!c.failures.empty() && t - c.failures.front() > kFailWindowMs) {
        c.failures.pop_front();
    }
    if (c.failures.size() > kMaxFailsInWindow) {
        c.given_up = true;
        log_msg("error",
                "*** BỎ CUỘC với %s: hỏng %zu lần trong %lld phút. "
                "Đây là lỗi tất định, sửa rồi khởi động lại ***",
                c.name.c_str(), c.failures.size(),
                static_cast<long long>(kFailWindowMs / 60000));
        return;
    }
    c.next_start_ms = t + c.backoff_ms;
    log_msg("warn",
            "%s sẽ chạy lại sau %lld ms (lần hỏng thứ %zu); các tiến trình khác "
            "không bị đụng tới",
            c.name.c_str(), static_cast<long long>(c.backoff_ms), c.failures.size());
    c.backoff_ms = (c.backoff_ms * 2 > kBackoffCapMs) ? kBackoffCapMs : c.backoff_ms * 2;
}

// Thu hoạch mọi con đã chết. Con nào chết ngoài ý muốn thì note_failure() lên
// lịch chạy lại cho CHÍNH NÓ; vòng lặp run() sẽ fork lại đúng một tiến trình.
// Không ai khác bị đụng tới.
//
// waitpid() ở đây không chặn (WNOHANG) nhưng vẫn có thể trả -1: EINTR khi
// SIGCHLD/SIGTERM tới đúng lúc gọi (các handler cài không có SA_RESTART nên
// EINTR là chuyện thường), lúc đó phải gọi LẠI chứ không được coi là hết con;
// ECHILD nghĩa là không còn con nào để đợi -- đúng và bình thường trong lúc tắt.
void Supervisor::reap() {
    for (;;) {
        int status = 0;
        const pid_t pid = waitpid(-1, &status, WNOHANG);
        if (pid == 0) return;  // còn con sống nhưng chưa đứa nào chết
        if (pid < 0) {
            if (errno == EINTR) continue;
            if (errno == ECHILD) return;  // không còn con nào: bình thường
            log_msg("error", "waitpid() hỏng: %s", strerror(errno));
            return;
        }
        const size_t ci = child_by_pid(pid);
        if (ci == kNone) {
            log_msg("warn", "thu hoạch pid lạ %d", static_cast<int>(pid));
            continue;
        }
        Child& c = children_[ci];
        describe_exit(c, status);
        c.pid = 0;
        if (c.stopping) {
            c.stopping = false;  // ta chủ động giết, không phạt
            continue;
        }
        note_failure(c);
    }
}

void Supervisor::stop_children(const std::vector<size_t>& group, int64_t grace_ms) {
    for (size_t ci : group) {
        Child& c = children_[ci];
        if (c.pid == 0) continue;
        c.stopping = true;
        if (kill(c.pid, SIGTERM) != 0 && errno != ESRCH) {
            log_msg("warn", "kill(%s, SIGTERM) hỏng: %s", c.name.c_str(),
                    strerror(errno));
        }
    }
    const int64_t deadline = now_ms() + grace_ms;
    for (;;) {
        reap();
        bool any = false;
        for (size_t ci : group) any = any || (children_[ci].pid != 0);
        if (!any || now_ms() >= deadline) break;
        sleep_ms(25);
    }
    for (size_t ci : group) {
        Child& c = children_[ci];
        if (c.pid == 0) continue;
        log_msg("warn", "%s không chịu tắt, SIGKILL", c.name.c_str());
        kill(c.pid, SIGKILL);
    }
    const int64_t hard = now_ms() + 1000;
    for (;;) {
        reap();
        bool any = false;
        for (size_t ci : group) any = any || (children_[ci].pid != 0);
        if (!any || now_ms() >= hard) break;
        sleep_ms(20);
    }
}

int Supervisor::run() {
    log_msg("info", "giám sát %zu tiến trình (UDP %u, HTTP %u)", children_.size(),
            static_cast<unsigned>(udp_port_), static_cast<unsigned>(http_port_));

    while (g_stop_signal == 0) {
        // Thu hoạch rồi chạy lại ĐÚNG những con đã chết. Không có khái niệm
        // "nhóm khởi động lại": ống của mỗi node do cha giữ nguyên vẹn nên con
        // hồi sinh nhận lại đúng fd cũ, anh em nó không phải biết gì cả.
        reap();
        if (g_stop_signal != 0) break;

        const int64_t t = now_ms();
        bool any_left = false;
        for (size_t i = 0; i < children_.size(); ++i) {
            Child& c = children_[i];
            if (c.given_up) continue;
            any_left = true;
            if (c.pid == 0 && t >= c.next_start_ms) spawn(i);
        }
        if (!any_left) {
            log_msg("error", "mọi tiến trình đều đã bị bỏ cuộc, dừng hẳn");
            shutdown();
            return 1;
        }
        sleep_ms(kPollMs);
    }

    log_msg("info", "nhận tín hiệu %d (%s), tắt có trình tự",
            static_cast<int>(g_stop_signal), strsignal(static_cast<int>(g_stop_signal)));
    shutdown();
    return 0;
}

void Supervisor::shutdown() {
    std::vector<size_t> all;
    for (size_t i = 0; i < children_.size(); ++i) all.push_back(i);
    stop_children(all, kStopGraceMs);
    for (PipePair& p : pipes_) close_pipe(p);
    log_msg("info", "đã dừng sạch");
}

// --------------------------------------------------------------------------
// Dòng lệnh
// --------------------------------------------------------------------------
void usage(const char* argv0) {
    log_raw(
            "fastc2 -- hệ cảm biến WiFi (CSI)\n"
            "\n"
            "Cách dùng: %s [tuỳ chọn]\n"
            "  --config PATH     cấu hình hiện trường (mặc định config/site.toml)\n"
            "  --port N          cổng UDP nhận CSI (mặc định 9999)\n"
            "  --http-port N     cổng HTTP/SSE (mặc định 8765)\n"
            "  -h, --help        in trợ giúp này\n",
            argv0);
}

bool parse_port(const char* s, uint16_t* out, const char* what) {
    errno = 0;
    char* end = nullptr;
    const long v = strtol(s, &end, 10);
    if (errno != 0 || end == s || *end != '\0' || v < 1 || v > 65535) {
        log_raw("fastc2: %s không hợp lệ: '%s' (cần 1..65535)\n", what, s);
        return false;
    }
    *out = static_cast<uint16_t>(v);
    return true;
}

bool valid_ipv4_cidr(const std::string& text) {
    const size_t slash = text.find('/');
    const std::string ip = text.substr(0, slash);
    in_addr addr{};
    if (inet_pton(AF_INET, ip.c_str(), &addr) != 1) return false;
    if (slash == std::string::npos) return true;
    if (text.find('/', slash + 1) != std::string::npos) return false;
    const std::string suffix = text.substr(slash + 1);
    if (suffix.empty()) return false;
    errno = 0;
    char* end = nullptr;
    const long prefix = strtol(suffix.c_str(), &end, 10);
    return errno == 0 && end != suffix.c_str() && *end == '\0' &&
           prefix >= 0 && prefix <= 32;
}

}  // namespace

int main(int argc, char** argv) {
    // PHẢI là việc đầu tiên: trong dự án cũ, một request HTTP bị huỷ giữa chừng
    // giết luôn cả tiến trình vì SIGPIPE mặc định là chết.
    signal(SIGPIPE, SIG_IGN);

    std::string config_path = "config/site.toml";
    uint16_t udp_port = 9999;
    uint16_t http_port = 8765;

    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "-h" || a == "--help") {
            usage(argv[0]);
            return 0;
        }
        const bool needs_value = (a == "--config" || a == "--port" || a == "--http-port");
        if (needs_value && i + 1 >= argc) {
            log_raw("fastc2: %s thiếu tham số\n", a.c_str());
            usage(argv[0]);
            return 2;
        }
        if (a == "--config") {
            config_path = argv[++i];
        } else if (a == "--port") {
            if (!parse_port(argv[++i], &udp_port, "--port")) return 2;
        } else if (a == "--http-port") {
            if (!parse_port(argv[++i], &http_port, "--http-port")) return 2;
        } else {
            log_raw("fastc2: tham số lạ '%s'\n", a.c_str());
            usage(argv[0]);
            return 2;
        }
    }

    if (udp_port == http_port) {
        log_raw("fastc2: --port và --http-port không được trùng (%u)\n",
                static_cast<unsigned>(udp_port));
        return 2;
    }

    // ---- TẤT CẢ kiểm tra có thể hỏng đều nằm TRƯỚC mọi fork -----------------
    // Dự án cũ fork con trước rồi mới khởi tạo broker; broker hỏng là bỏ lại
    // một đàn con mồ côi giữ chặt cổng.
    std::string err;
    std::optional<SiteConfig> site = fastc::load_site_config(config_path, &err);
    if (!site.has_value()) {
        log_raw("fastc2: không đọc được cấu hình '%s': %s\n",
                config_path.c_str(), err.empty() ? "lỗi không rõ" : err.c_str());
        return 1;
    }
    if (site->nodes.empty()) {
        log_raw("fastc2: cấu hình '%s' không khai báo node nào\n",
                config_path.c_str());
        return 1;
    }
    if (site->network.allowed_udp_sources.empty()) {
        log_raw("fastc2: network.allowed_udp_sources không được rỗng\n");
        return 1;
    }
    for (const std::string& cidr : site->network.allowed_udp_sources) {
        if (!valid_ipv4_cidr(cidr)) {
            log_raw("fastc2: nguồn UDP IPv4/CIDR không hợp lệ: '%s'\n",
                    cidr.c_str());
            return 1;
        }
    }

    // Ingest định tuyến theo node_id nên id phải là đúng tập 1..N liên tục.
    // Kiểm ở đây để lỗi cấu hình lộ ra lúc khởi động, không phải lúc chạy.
    {
        std::vector<char> seen(site->nodes.size() + 1, 0);
        for (const fastc::NodeSite& ns : site->nodes) {
            if (ns.id == 0 || static_cast<size_t>(ns.id) > site->nodes.size()) {
                log_raw(
                        "fastc2: node id %u ngoài khoảng: cần đánh số liên tục 1..%zu\n",
                        static_cast<unsigned>(ns.id), site->nodes.size());
                return 1;
            }
            if (seen[ns.id]) {
                log_raw("fastc2: node id %u bị trùng\n",
                        static_cast<unsigned>(ns.id));
                return 1;
            }
            seen[ns.id] = 1;
        }
        // Sắp theo id để pipe_write_fds[i] luôn ứng với node id (i + 1).
        std::vector<fastc::NodeSite> ordered(site->nodes.size());
        for (const fastc::NodeSite& ns : site->nodes) ordered[ns.id - 1u] = ns;
        site->nodes = std::move(ordered);
    }

    if (!probe_bind(SOCK_DGRAM, udp_port, site->network.udp_bind, &err)) {
        log_raw("fastc2: không chiếm được cổng UDP %u: %s\n",
                static_cast<unsigned>(udp_port), err.c_str());
        return 1;
    }
    if (!probe_bind(SOCK_STREAM, http_port, site->network.http_bind, &err)) {
        log_raw("fastc2: không chiếm được cổng TCP %u: %s\n",
                static_cast<unsigned>(http_port), err.c_str());
        return 1;
    }

    install_handler(SIGINT, on_stop_signal);
    install_handler(SIGTERM, on_stop_signal);
    install_handler(SIGCHLD, on_sigchld);

    Supervisor sup(std::move(*site), udp_port, http_port);
    if (!sup.prepare()) {  // mọi pipe() phải thành công trước khi fork
        log_raw("fastc2: không dựng được đường ống, dừng\n");
        return 1;
    }
    return sup.run();
}
