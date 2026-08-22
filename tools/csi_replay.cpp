// Phát lại tệp do csi_record (hoặc csi_synth --format capture) ghi ra, qua UDP.
//
// Mặc định tôn trọng đúng khoảng cách thời gian đã ghi: đây là điểm mấu chốt,
// vì toàn bộ tầng DSP đo tốc độ gói THẬT rồi đặt hằng số thời gian theo đó.
// Phát lại "nhanh nhất có thể" sẽ khiến RateEstimator thấy một tốc độ vô nghĩa
// và mọi tần số suy ra đều sai thang.
//
// Định dạng tệp: lặp lại [8 byte mốc thời gian ns LE][4 byte độ dài LE][dữ liệu].
#include <fcntl.h>
#include <netdb.h>
#include <signal.h>
#include <sys/socket.h>
#include <sys/stat.h>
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
        "csi_replay -- phát lại tệp CSI đã ghi qua UDP\n"
        "\n"
        "Cách dùng:\n"
        "  csi_replay [--file] FILE [tuỳ chọn]\n"
        "\n"
        "  --file FILE       tệp đầu vào (cũng nhận dạng tham số không cờ)\n"
        "  --host HOST       đích (mặc định 127.0.0.1)\n"
        "  --port PORT       cổng đích (bắt buộc)\n"
        "  --speed N         hệ số tăng tốc, >1 là nhanh hơn (mặc định 1.0)\n"
        "  --loop            phát lặp vô hạn cho tới Ctrl-C\n"
        "  --no-validate     gửi cả bản ghi không qua được csi_validate\n"
        "  --quiet           không in tiến trình\n"
        "  -h, --help        trợ giúp này\n");
}

uint64_t now_mono_ns() {
    timespec ts{};
    if (::clock_gettime(CLOCK_MONOTONIC, &ts) != 0)
        fail(std::string("clock_gettime(CLOCK_MONOTONIC) thất bại: ") + std::strerror(errno));
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ull + static_cast<uint64_t>(ts.tv_nsec);
}

// Ngủ tới mốc TUYỆT ĐỐI trên đồng hồ đơn điệu. Ngủ tương đối sẽ dồn sai số của
// từng khung lại và tốc độ phát lại trôi dần khỏi tốc độ đã ghi.
void sleep_until_mono(uint64_t deadline_ns) {
    timespec ts{};
    ts.tv_sec = static_cast<time_t>(deadline_ns / 1000000000ull);
    ts.tv_nsec = static_cast<long>(deadline_ns % 1000000000ull);
    for (;;) {
        const int rc = ::clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr);
        if (rc == 0) return;
        if (rc != EINTR) return;  // đồng hồ hỏng thì cứ đi tiếp, không treo
        if (g_stop) return;
    }
}

uint64_t get_u64_le(const uint8_t* p) {
    uint64_t v = 0;
    for (int i = 0; i < 8; ++i) v |= static_cast<uint64_t>(p[i]) << (8 * i);
    return v;
}

uint32_t get_u32_le(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

// Đọc đủ len byte; trả về số byte đọc được (< len nghĩa là hết tệp).
size_t read_exact(int fd, uint8_t* buf, size_t len, std::string* err) {
    size_t off = 0;
    while (off < len) {
        const ssize_t n = ::read(fd, buf + off, len - off);
        if (n < 0) {
            if (errno == EINTR) continue;
            *err = std::string("read thất bại: ") + std::strerror(errno);
            return off;
        }
        if (n == 0) return off;  // hết tệp
        off += static_cast<size_t>(n);
    }
    return off;
}

struct Options {
    std::string path;
    std::string host = "127.0.0.1";
    int port = 0;
    double speed = 1.0;
    bool loop = false;
    bool validate = true;
    bool quiet = false;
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
        } else if (a == "--file") {
            o.path = next("--file");
        } else if (a == "--host") {
            o.host = next("--host");
        } else if (a == "--port") {
            o.port = static_cast<int>(parse_long(next("--port"), "--port"));
        } else if (a == "--speed") {
            o.speed = parse_double(next("--speed"), "--speed");
        } else if (a == "--loop") {
            o.loop = true;
        } else if (a == "--no-validate") {
            o.validate = false;
        } else if (a == "--quiet") {
            o.quiet = true;
        } else if (!a.empty() && a[0] == '-') {
            fail("tham số không nhận ra: " + a);
        } else if (o.path.empty()) {
            o.path = a;
        } else {
            fail("chỉ nhận một tệp đầu vào; thừa: " + a);
        }
    }
    if (o.path.empty()) fail("cần tệp đầu vào");
    if (o.port <= 0 || o.port > 65535) fail("cần --port trong dải 1..65535");
    if (o.speed <= 0.0) fail("--speed phải dương");
    return o;
}

class UdpSender {
public:
    void open(const std::string& host, int port) {
        addrinfo hints{};
        hints.ai_family = AF_UNSPEC;
        hints.ai_socktype = SOCK_DGRAM;
        hints.ai_protocol = IPPROTO_UDP;
        addrinfo* res = nullptr;
        const std::string svc = std::to_string(port);
        const int rc = ::getaddrinfo(host.c_str(), svc.c_str(), &hints, &res);
        if (rc != 0 || res == nullptr)
            fail("không phân giải được " + host + ": " + gai_strerror(rc));
        fd_ = ::socket(res->ai_family, res->ai_socktype, res->ai_protocol);
        if (fd_ < 0) {
            const std::string e = std::strerror(errno);
            ::freeaddrinfo(res);
            fail("socket() thất bại: " + e);
        }
        std::memcpy(&addr_, res->ai_addr, res->ai_addrlen);
        addr_len_ = res->ai_addrlen;
        ::freeaddrinfo(res);
    }

    ~UdpSender() {
        if (fd_ >= 0) ::close(fd_);
    }

    // Trả về false kèm lý do nếu không gửi được.
    bool send(const uint8_t* p, size_t len, std::string* err) {
        if (fastc::csi_fragment_validate(p, len, nullptr) ||
            len <= fastc::kMaxCsiDatagram) {
            return send_datagram(p, len, err);
        }
        size_t full_len = 0;
        if (!fastc::csi_validate(p, len, &full_len) || full_len != len) {
            *err = "khung lớn không phải CSI đầy đủ hợp lệ";
            return false;
        }
        fastc::CsiHeader h{};
        std::memcpy(&h, p, sizeof(h));
        const uint8_t count = fastc::csi_fragment_count(h.n_subcarriers);
        fragment_.resize(fastc::kMaxCsiDatagram);
        for (uint8_t index = 0; index < count; ++index) {
            size_t fragment_len = 0;
            if (!fastc::csi_write_fragment(
                    p, len, index, fragment_.data(), fragment_.size(),
                    &fragment_len)) {
                *err = "không phân mảnh được khung CSI";
                return false;
            }
            if (!send_datagram(fragment_.data(), fragment_len, err))
                return false;
        }
        return true;
    }

private:
    bool send_datagram(const uint8_t* p, size_t len, std::string* err) {
        for (;;) {
            const ssize_t n = ::sendto(fd_, p, len, 0,
                                       reinterpret_cast<const sockaddr*>(&addr_), addr_len_);
            if (n >= 0) {
                if (static_cast<size_t>(n) != len) {
                    *err = "sendto gửi thiếu byte";
                    return false;
                }
                return true;
            }
            if (errno == EINTR) {
                if (g_stop) return true;
                continue;
            }
            // Hàng đợi đầy khi --speed lớn: chờ một chút rồi thử lại.
            if (errno == ENOBUFS || errno == EAGAIN || errno == EWOULDBLOCK) {
                timespec ts{0, 500000};
                ::nanosleep(&ts, nullptr);
                continue;
            }
            // ECONNREFUSED chỉ là ICMP của lần gửi TRƯỚC (đích chưa mở cổng);
            // với UDP đó không phải lỗi chí mạng nên cứ tiếp tục.
            if (errno == ECONNREFUSED) return true;
            *err = std::string("sendto thất bại: ") + std::strerror(errno);
            return false;
        }
    }

    int fd_ = -1;
    std::vector<uint8_t> fragment_;
    sockaddr_storage addr_{};
    socklen_t addr_len_ = 0;
};

int run(int argc, char** argv) {
    bool want_exit = false;
    const Options o = parse_args(argc, argv, &want_exit);
    if (want_exit) return 0;

    struct sigaction sa{};
    sa.sa_handler = on_signal;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = 0;
    if (::sigaction(SIGINT, &sa, nullptr) != 0 || ::sigaction(SIGTERM, &sa, nullptr) != 0)
        fail(std::string("sigaction thất bại: ") + std::strerror(errno));
    std::signal(SIGPIPE, SIG_IGN);

    UdpSender tx;
    tx.open(o.host, o.port);

    std::vector<uint8_t> payload(fastc::kMaxWirePayload);
    uint64_t total_sent = 0, total_skipped = 0, passes = 0;
    std::string err;

    do {
        const int fd = ::open(o.path.c_str(), O_RDONLY);
        if (fd < 0) fail("không mở được " + o.path + ": " + std::strerror(errno));

        uint64_t first_ts = 0;
        bool have_first = false;
        uint64_t base_mono = now_mono_ns();
        uint64_t sent_this_pass = 0;
        uint64_t rec_index = 0;

        for (;;) {
            if (g_stop) break;
            uint8_t hdr[12];
            const size_t got = read_exact(fd, hdr, sizeof(hdr), &err);
            if (!err.empty()) break;
            if (got == 0) break;  // hết tệp gọn gàng
            if (got < sizeof(hdr)) {
                err = "tệp cụt: bản ghi #" + std::to_string(rec_index) + " thiếu phần tiêu đề";
                break;
            }
            const uint64_t ts = get_u64_le(hdr);
            const uint32_t len = get_u32_le(hdr + 8);
            if (len == 0 || len > fastc::kMaxWirePayload) {
                err = "bản ghi #" + std::to_string(rec_index) + " có độ dài vô lý: " +
                      std::to_string(len);
                break;
            }
            const size_t plen = static_cast<size_t>(len);
            const size_t pgot = read_exact(fd, payload.data(), plen, &err);
            if (!err.empty()) break;
            if (pgot < plen) {
                err = "tệp cụt: bản ghi #" + std::to_string(rec_index) + " thiếu dữ liệu";
                break;
            }
            ++rec_index;

            if (o.validate &&
                !fastc::csi_validate(payload.data(), plen, nullptr) &&
                !fastc::csi_fragment_validate(payload.data(), plen, nullptr)) {
                ++total_skipped;
                continue;
            }

            if (!have_first) {
                first_ts = ts;
                have_first = true;
                base_mono = now_mono_ns();
            }
            // Mốc thời gian ghi được có thể nhảy lùi nếu đồng hồ tường bị chỉnh:
            // kẹp về 0 thay vì để phép trừ không dấu tràn thành hàng trăm năm.
            const uint64_t rel = (ts > first_ts) ? (ts - first_ts) : 0;
            const double wait_ns = static_cast<double>(rel) / o.speed;
            sleep_until_mono(base_mono + static_cast<uint64_t>(wait_ns));
            if (g_stop) break;

            if (!tx.send(payload.data(), plen, &err)) break;
            ++total_sent;
            ++sent_this_pass;
        }

        if (::close(fd) != 0 && err.empty())
            err = std::string("close thất bại: ") + std::strerror(errno);
        ++passes;

        if (!o.quiet) {
            std::fprintf(stderr, "csi_replay: lượt %llu: gửi %llu khung tới %s:%d%s\n",
                         static_cast<unsigned long long>(passes),
                         static_cast<unsigned long long>(sent_this_pass),
                         o.host.c_str(), o.port,
                         total_skipped != 0 ? " (có bản ghi bị bỏ qua)" : "");
        }
        if (!err.empty()) break;
        if (sent_this_pass == 0 && o.loop) {
            err = "tệp không có bản ghi hợp lệ nào -- dừng để tránh lặp vô hạn";
            break;
        }
    } while (o.loop && !g_stop);

    if (!err.empty()) {
        std::fprintf(stderr, "csi_replay: đã gửi %llu khung trước khi lỗi\n",
                     static_cast<unsigned long long>(total_sent));
        fail(err);
    }
    if (!o.quiet)
        std::fprintf(stderr, "csi_replay: tổng %llu khung, %llu bản ghi bỏ qua%s\n",
                     static_cast<unsigned long long>(total_sent),
                     static_cast<unsigned long long>(total_skipped),
                     g_stop ? " (dừng do tín hiệu)" : "");
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    try {
        return run(argc, argv);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "csi_replay: lỗi: %s\n", e.what());
        return 1;
    }
}
