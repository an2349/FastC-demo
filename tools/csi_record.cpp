// Ghi lại luồng CSI trên UDP ra tệp để chạy lại ngoại tuyến.
//
// Định dạng tệp (không có header tệp, cứ nối tiếp bản ghi):
//   [ 8 byte  mốc thời gian đồng hồ máy chủ, ns, CLOCK_REALTIME, little-endian ]
//   [ 4 byte  độ dài datagram, little-endian                                   ]
//   [ N byte  nguyên văn datagram                                              ]
//
// Mốc thời gian là đồng hồ MÁY CHỦ, cố ý tách khỏi t_device_ns trong header:
// đồng hồ thiết bị có thể trôi hoặc nhảy, nên phải giữ được cả hai để sau này
// còn đối chiếu. Dự án cũ không đo thời gian ở bất cứ đâu.
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <signal.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <sys/types.h>
#include <time.h>
#include <unistd.h>

#include <cerrno>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

#include "fastc/wire.h"

namespace {

volatile sig_atomic_t g_stop = 0;
void on_signal(int) { g_stop = 1; }

[[noreturn]] void fail(const std::string& msg) { throw std::runtime_error(msg); }

long parse_long(const char* s, const char* what) {
    if (s == nullptr || *s == '\0') fail(std::string("thiếu giá trị cho ") + what);
    char* end = nullptr;
    errno = 0;
    const long v = std::strtol(s, &end, 10);
    if (errno != 0 || end == s || *end != '\0')
        fail(std::string("giá trị không hợp lệ cho ") + what + ": " + s);
    return v;
}

double parse_double(const char* s, const char* what) {
    if (s == nullptr || *s == '\0') fail(std::string("thiếu giá trị cho ") + what);
    char* end = nullptr;
    errno = 0;
    const double v = std::strtod(s, &end);
    if (errno != 0 || end == s || *end != '\0')
        fail(std::string("giá trị không hợp lệ cho ") + what + ": " + s);
    return v;
}

void usage(FILE* f) {
    std::fprintf(f,
        "csi_record -- ghi datagram CSI trên UDP ra tệp\n"
        "\n"
        "Cách dùng:\n"
        "  csi_record --port PORT --out FILE [tuỳ chọn]\n"
        "\n"
        "  --port PORT       cổng UDP lắng nghe (bắt buộc)\n"
        "  --bind ADDR       địa chỉ lắng nghe (mặc định 0.0.0.0)\n"
        "  --out FILE        tệp đầu ra (bắt buộc)\n"
        "  --append          nối vào tệp thay vì ghi đè\n"
        "  --duration SEC    tự dừng sau SEC giây (mặc định: chạy tới Ctrl-C)\n"
        "  --max-frames N    tự dừng sau N khung hợp lệ\n"
        "  --quiet           không in tiến trình\n"
        "  -h, --help        trợ giúp này\n");
}

uint64_t now_realtime_ns() {
    timespec ts{};
    if (::clock_gettime(CLOCK_REALTIME, &ts) != 0)
        fail(std::string("clock_gettime(CLOCK_REALTIME) thất bại: ") + std::strerror(errno));
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ull + static_cast<uint64_t>(ts.tv_nsec);
}

uint64_t now_mono_ns() {
    timespec ts{};
    if (::clock_gettime(CLOCK_MONOTONIC, &ts) != 0)
        fail(std::string("clock_gettime(CLOCK_MONOTONIC) thất bại: ") + std::strerror(errno));
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ull + static_cast<uint64_t>(ts.tv_nsec);
}

bool write_all(int fd, const void* buf, size_t len) {
    const uint8_t* p = static_cast<const uint8_t*>(buf);
    size_t off = 0;
    while (off < len) {
        const ssize_t n = ::write(fd, p + off, len - off);
        if (n < 0) {
            // EINTR ở đây là do SIGINT: ghi tiếp cho trọn bản ghi rồi mới thoát,
            // nếu không tệp sẽ kết thúc bằng một bản ghi cụt.
            if (errno == EINTR) continue;
            return false;
        }
        if (n == 0) return false;
        off += static_cast<size_t>(n);
    }
    return true;
}

void put_u32_le(uint8_t* p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFFu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    p[2] = static_cast<uint8_t>((v >> 16) & 0xFFu);
    p[3] = static_cast<uint8_t>((v >> 24) & 0xFFu);
}

void put_u64_le(uint8_t* p, uint64_t v) {
    for (int i = 0; i < 8; ++i) p[i] = static_cast<uint8_t>((v >> (8 * i)) & 0xFFull);
}

struct Options {
    std::string out_path;
    std::string bind_addr = "0.0.0.0";
    int port = 0;
    bool append = false;
    bool quiet = false;
    double duration_sec = 0.0;   // 0 = không giới hạn
    uint64_t max_frames = 0;     // 0 = không giới hạn
};

Options parse_args(int argc, char** argv, bool* want_exit) {
    Options o;
    *want_exit = false;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto next = [&](const char* what) -> const char* {
            if (i + 1 >= argc) fail(std::string("thiếu tham số sau ") + what);
            return argv[++i];
        };
        if (a == "-h" || a == "--help") {
            usage(stdout);
            *want_exit = true;
            return o;
        } else if (a == "--port") {
            o.port = static_cast<int>(parse_long(next("--port"), "--port"));
        } else if (a == "--bind") {
            o.bind_addr = next("--bind");
        } else if (a == "--out") {
            o.out_path = next("--out");
        } else if (a == "--append") {
            o.append = true;
        } else if (a == "--quiet") {
            o.quiet = true;
        } else if (a == "--duration") {
            o.duration_sec = parse_double(next("--duration"), "--duration");
        } else if (a == "--max-frames") {
            o.max_frames = static_cast<uint64_t>(parse_long(next("--max-frames"), "--max-frames"));
        } else {
            fail("tham số không nhận ra: " + a);
        }
    }
    if (o.port <= 0 || o.port > 65535) fail("cần --port trong dải 1..65535");
    if (o.out_path.empty()) fail("cần --out FILE");
    if (o.duration_sec < 0.0) fail("--duration không được âm");
    return o;
}

int open_socket(const Options& o) {
    addrinfo hints{};
    hints.ai_family = AF_UNSPEC;
    hints.ai_socktype = SOCK_DGRAM;
    hints.ai_protocol = IPPROTO_UDP;
    hints.ai_flags = AI_PASSIVE;
    addrinfo* res = nullptr;
    const std::string svc = std::to_string(o.port);
    const int rc = ::getaddrinfo(o.bind_addr.c_str(), svc.c_str(), &hints, &res);
    if (rc != 0 || res == nullptr)
        fail("không phân giải được " + o.bind_addr + ": " + gai_strerror(rc));

    int fd = -1;
    std::string last_err = "không có địa chỉ nào dùng được";
    for (addrinfo* p = res; p != nullptr; p = p->ai_next) {
        fd = ::socket(p->ai_family, p->ai_socktype, p->ai_protocol);
        if (fd < 0) {
            last_err = std::string("socket() thất bại: ") + std::strerror(errno);
            continue;
        }
        const int one = 1;
        if (::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one)) != 0)
            std::fprintf(stderr, "csi_record: cảnh báo: SO_REUSEADDR: %s\n", std::strerror(errno));
        if (::bind(fd, p->ai_addr, p->ai_addrlen) == 0) break;
        last_err = std::string("bind() thất bại: ") + std::strerror(errno);
        ::close(fd);
        fd = -1;
    }
    ::freeaddrinfo(res);
    if (fd < 0) fail(last_err);

    // Đệm nhận lớn: chùm CSI từ nhiều node tới cùng lúc, đệm mặc định dễ tràn
    // và mất gói im lặng. Thất bại ở đây không nghiêm trọng.
    const int rcvbuf = 4 * 1024 * 1024;
    if (::setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf)) != 0)
        std::fprintf(stderr, "csi_record: cảnh báo: SO_RCVBUF: %s\n", std::strerror(errno));

    // Thời gian chờ hữu hạn: nếu không, khi luồng gói ngừng thì recvfrom treo
    // vĩnh viễn và --duration lẫn việc in tiến trình đều không bao giờ chạy.
    timeval tv{};
    tv.tv_sec = 0;
    tv.tv_usec = 200000;
    if (::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv)) != 0) {
        const std::string e = std::strerror(errno);
        ::close(fd);
        fail("SO_RCVTIMEO thất bại: " + e);
    }
    return fd;
}

int run(int argc, char** argv) {
    bool want_exit = false;
    const Options o = parse_args(argc, argv, &want_exit);
    if (want_exit) return 0;

    // Không dùng SA_RESTART: cần recvfrom trả về EINTR để thoát vòng lặp ngay.
    struct sigaction sa{};
    sa.sa_handler = on_signal;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = 0;
    if (::sigaction(SIGINT, &sa, nullptr) != 0 || ::sigaction(SIGTERM, &sa, nullptr) != 0)
        fail(std::string("sigaction thất bại: ") + std::strerror(errno));
    std::signal(SIGPIPE, SIG_IGN);

    const int sock = open_socket(o);

    int flags = O_WRONLY | O_CREAT | (o.append ? O_APPEND : O_TRUNC);
    const int fd = ::open(o.out_path.c_str(), flags, 0644);
    if (fd < 0) {
        ::close(sock);
        fail("không mở được " + o.out_path + ": " + std::strerror(errno));
    }

    std::vector<uint8_t> pkt(fastc::kMaxWirePayload);
    std::vector<uint8_t> buf;
    buf.reserve(1u << 16);

    uint64_t n_valid = 0, n_invalid = 0, n_bytes = 0;
    std::vector<uint64_t> per_node(256, 0);
    const uint64_t t_start = now_mono_ns();
    uint64_t next_report = t_start + 1000000000ull;
    const uint64_t deadline =
        o.duration_sec > 0.0 ? t_start + static_cast<uint64_t>(o.duration_sec * 1e9) : 0;

    std::string io_err;
    auto flush_buf = [&]() -> bool {
        if (buf.empty()) return true;
        if (!write_all(fd, buf.data(), buf.size())) {
            io_err = std::string("ghi ") + o.out_path + " thất bại: " + std::strerror(errno);
            return false;
        }
        buf.clear();
        return true;
    };

    // Việc định kỳ: chạy cả khi không có gói nào, nếu không thì --duration và
    // bộ đếm tiến trình sẽ đứng im mỗi khi luồng gói ngắt quãng.
    bool done = false;
    auto periodic = [&]() -> bool {
        const uint64_t now = now_mono_ns();
        if (!o.quiet && now >= next_report) {
            if (!flush_buf()) return false;  // tệp luôn dùng được kể cả khi bị kill -9
            const double el = static_cast<double>(now - t_start) / 1e9;
            std::fprintf(stderr,
                         "\rcsi_record: %llu khung, %.1f khung/s, %.1f MiB, %llu hỏng   ",
                         static_cast<unsigned long long>(n_valid),
                         el > 0.0 ? static_cast<double>(n_valid) / el : 0.0,
                         static_cast<double>(n_bytes) / (1024.0 * 1024.0),
                         static_cast<unsigned long long>(n_invalid));
            std::fflush(stderr);
            next_report = now + 1000000000ull;
        }
        if (o.max_frames != 0 && n_valid >= o.max_frames) done = true;
        if (deadline != 0 && now >= deadline) done = true;
        return true;
    };

    while (!g_stop && !done) {
        const ssize_t n = ::recvfrom(sock, pkt.data(), pkt.size(), 0, nullptr, nullptr);
        if (n < 0) {
            if (errno == EINTR) continue;  // g_stop được kiểm ở đầu vòng
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                if (!periodic()) break;
                continue;
            }
            io_err = std::string("recvfrom thất bại: ") + std::strerror(errno);
            break;
        }
        const size_t len = static_cast<size_t>(n);
        size_t frame_size = 0;
        if (!fastc::csi_validate(pkt.data(), len, &frame_size) &&
            !fastc::csi_fragment_validate(pkt.data(), len, &frame_size)) {
            ++n_invalid;
            continue;
        }
        const uint8_t node_id = pkt[3];  // CsiHeader::node_id
        per_node[node_id]++;

        uint8_t hdr[12];
        put_u64_le(hdr, now_realtime_ns());
        put_u32_le(hdr + 8, static_cast<uint32_t>(len));
        buf.insert(buf.end(), hdr, hdr + sizeof(hdr));
        buf.insert(buf.end(), pkt.data(), pkt.data() + len);
        ++n_valid;
        n_bytes += len;

        if (buf.size() >= (1u << 16) && !flush_buf()) break;
        if (!periodic()) break;
    }

    const bool flushed = flush_buf();
    if (::fsync(fd) != 0 && errno != EINVAL && errno != EROFS)
        std::fprintf(stderr, "\ncsi_record: cảnh báo: fsync: %s\n", std::strerror(errno));
    const bool closed = (::close(fd) == 0);
    const std::string close_err = closed ? std::string() : std::strerror(errno);
    ::close(sock);

    if (!o.quiet) std::fputc('\n', stderr);
    std::fprintf(stderr, "csi_record: %llu khung hợp lệ, %llu byte, %llu datagram hỏng -> %s\n",
                 static_cast<unsigned long long>(n_valid),
                 static_cast<unsigned long long>(n_bytes),
                 static_cast<unsigned long long>(n_invalid), o.out_path.c_str());
    for (size_t i = 0; i < per_node.size(); ++i) {
        if (per_node[i] != 0)
            std::fprintf(stderr, "csi_record:   node %zu: %llu khung\n", i,
                         static_cast<unsigned long long>(per_node[i]));
    }

    if (!io_err.empty()) fail(io_err);
    if (!flushed) fail("không ghi hết dữ liệu ra " + o.out_path);
    if (!closed) fail("không đóng được " + o.out_path + ": " + close_err);
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    try {
        return run(argc, argv);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "csi_record: lỗi: %s\n", e.what());
        return 1;
    }
}
