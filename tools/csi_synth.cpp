// Sinh CSI tổng hợp KÈM GROUND TRUTH.
//
// Đây là công cụ quan trọng nhất của bản dựng lại. Dự án cũ tích luỹ hàng trăm
// lỗi vì không có cách nào kiểm chứng nếu thiếu ba ESP32 đặt trong phòng thật:
// mọi con số đều "trông hợp lý" nên không ai phát hiện được rằng góc phương vị
// chính là chỉ số sóng mang. Ở đây mỗi tệp sinh ra đi kèm một tệp JSON ghi
// ĐÚNG những gì đã đưa vào tín hiệu, nên kiểm thử có thể khẳng định pipeline
// khôi phục lại đúng cái đó chứ không phải khôi phục lại chính điều nó bịa.
//
// Mô hình kênh (mỗi node, mỗi sóng mang k, mỗi khung t):
//   H_k = static_k + sum_p a_p * exp(-j*2*pi*f_k*tau_p) * (1 + m*sin(2*pi*fb_p*t + phi_p))
// với tau_p = (|TX-P| + |P-RX|)/c lấy từ hình học thật, f_k = center + k*spacing,
// a_p suy giảm theo tích hai chặng đường (tán xạ song tĩnh), m ~ 0.05.
//
// Lưu ý: pha tuyệt đối exp(-j*2*pi*f_k*tau) ở 2.4 GHz quay rất nhanh theo k --
// đó là hiện thực chứ không phải lỗi, và cũng chính là lý do tầng DSP không
// được phép tin vào pha thô.
#include <fcntl.h>
#include <netdb.h>
#include <signal.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <time.h>
#include <unistd.h>

#include <cerrno>
#include <cmath>
#include <complex>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include "fastc/geometry.h"
#include "fastc/mac.h"
#include "fastc/wire.h"

namespace {

using fastc::Vec3;
using cplx = std::complex<double>;

constexpr double kPi = 3.14159265358979323846;
constexpr double kLightSpeed = 299792458.0;

// Biên độ RMS mong muốn sau lượng tử hoá. Chừa dư địa ~3 bit cho đỉnh và cho
// thành phần nhiễu, tránh bão hoà int16 làm méo phi tuyến.
constexpr double kTargetRms = 4000.0;

volatile sig_atomic_t g_stop = 0;
void on_signal(int) { g_stop = 1; }

// --------------------------------------------------------------------------
// Tham số
// --------------------------------------------------------------------------

struct Person {
    double bpm = 15.0;
    Vec3 pos;
    double phase = 0.0;  // pha ban đầu của nhịp thở, rad
    double breathing_hz() const { return bpm / 60.0; }
};

struct NodeSpec {
    uint8_t id = 0;
    Vec3 pos;
    uint8_t mac[6] = {0, 0, 0, 0, 0, 0};
};

enum class FileFormat { kRawFrames, kCapture };

struct Options {
    std::string out_path;
    std::string truth_path;
    std::string udp_host;
    int udp_port = 0;
    bool use_udp = false;
    FileFormat format = FileFormat::kRawFrames;

    int n_nodes = 3;
    int n_sub = 64;
    int bandwidth_mhz = 20;
    double center_mhz = 2437.0;

    double rate_hz = 50.0;
    double duration_sec = 60.0;
    double jitter_frac = 0.02;  // rung nhịp gói, để RateEstimator có việc làm
    double speed = 1.0;         // chỉ dùng khi phát UDP theo thời gian thực

    // 35 dB là mức nhiễu biên độ điển hình của CSI thật (~1-2%). Dưới ~25 dB
    // thì hai người lệch 6 bpm bắt đầu không tách được trong cửa sổ 60 s --
    // đúng là thứ cần để kiểm thử ngưỡng chịu nhiễu.
    double snr_db = 35.0;
    double mod_depth = 0.05;      // độ sâu điều biên do nhịp thở
    bool motion = false;
    double motion_depth = 0.50;   // độ sâu thành phần chuyển động thân người
    double motion_lo_hz = 1.0;
    double motion_hi_hz = 3.0;
    double person_gain = 0.15;    // hệ số tán xạ của người (RCS quy đổi)
    int n_static_paths = 5;       // 1 đường thẳng + (n-1) phản xạ tĩnh

    uint64_t seed = 1;
    uint64_t t0_ns = 1000000000ull;

    Vec3 ap_pos{0.0, 2.7, 0.0};
    fastc::MacAddress tx_mac{0x02, 0x00, 0x00, 0xAA, 0xBB, 0xCC};
    std::vector<Person> people;
    std::vector<NodeSpec> nodes;  // rỗng => dùng bố cục mặc định
};

// Bố cục mặc định, khớp với config/site.toml: các node treo cao hơn
// (trần + cao ngực)/2 để bộ giải loại được nghiệm gương, AP ở giữa trần.
const Vec3 kDefaultNodePos[8] = {
    {-2.5, 2.4, -2.5}, {2.5, 2.4, -2.5}, {0.0, 2.4, 2.8},
    {-2.8, 2.4, 2.5},  {2.8, 2.4, 2.5},  {0.0, 2.4, -2.8},
    {-3.0, 2.4, 0.0},  {3.0, 2.4, 0.0},
};
constexpr int kMaxDefaultNodes = 8;

// --------------------------------------------------------------------------
// Phân tích tham số dòng lệnh
// --------------------------------------------------------------------------

[[noreturn]] void fail(const std::string& msg) { throw std::runtime_error(msg); }

double parse_double(const char* s, const char* what) {
    if (s == nullptr || *s == '\0') fail(std::string("thiếu giá trị cho ") + what);
    char* end = nullptr;
    errno = 0;
    const double v = std::strtod(s, &end);
    if (errno != 0 || end == s || *end != '\0' || !std::isfinite(v))
        fail(std::string("giá trị không hợp lệ cho ") + what + ": " + s);
    return v;
}

long parse_long(const char* s, const char* what) {
    if (s == nullptr || *s == '\0') fail(std::string("thiếu giá trị cho ") + what);
    char* end = nullptr;
    errno = 0;
    const long v = std::strtol(s, &end, 10);
    if (errno != 0 || end == s || *end != '\0')
        fail(std::string("giá trị không hợp lệ cho ") + what + ": " + s);
    return v;
}

// "BPM,X,Y,Z"
Person parse_person(const char* s) {
    std::string str(s);
    std::vector<std::string> parts;
    size_t start = 0;
    for (;;) {
        const size_t comma = str.find(',', start);
        parts.push_back(str.substr(start, comma == std::string::npos ? comma : comma - start));
        if (comma == std::string::npos) break;
        start = comma + 1;
    }
    if (parts.size() != 4)
        fail(std::string("--person cần đúng dạng BPM,X,Y,Z: ") + s);
    Person p;
    p.bpm = parse_double(parts[0].c_str(), "--person BPM");
    p.pos.x = parse_double(parts[1].c_str(), "--person X");
    p.pos.y = parse_double(parts[2].c_str(), "--person Y");
    p.pos.z = parse_double(parts[3].c_str(), "--person Z");
    if (p.bpm <= 0.0) fail("--person BPM phải dương");
    return p;
}

// "HOST:PORT" hoặc "PORT" (mặc định 127.0.0.1)
void parse_hostport(const char* s, std::string* host, int* port) {
    std::string str(s);
    // Dạng IPv6 phải viết [::1]:5000, nếu không dấu hai chấm sẽ nhập nhằng.
    if (!str.empty() && str[0] == '[') {
        const size_t rb = str.find(']');
        if (rb == std::string::npos || rb + 2 >= str.size() || str[rb + 1] != ':')
            fail(std::string("--udp dạng IPv6 phải là [addr]:port: ") + s);
        *host = str.substr(1, rb - 1);
        *port = static_cast<int>(parse_long(str.c_str() + rb + 2, "--udp PORT"));
        if (*port <= 0 || *port > 65535) fail("--udp: cổng ngoài dải 1..65535");
        return;
    }
    const size_t colon = str.rfind(':');
    if (colon == std::string::npos) {
        *host = "127.0.0.1";
        *port = static_cast<int>(parse_long(str.c_str(), "--udp PORT"));
    } else {
        *host = str.substr(0, colon);
        if (host->empty()) *host = "127.0.0.1";
        *port = static_cast<int>(parse_long(str.c_str() + colon + 1, "--udp PORT"));
    }
    if (*port <= 0 || *port > 65535) fail("--udp: cổng ngoài dải 1..65535");
}

void usage(FILE* f) {
    std::fprintf(f,
        "csi_synth -- sinh CSI tổng hợp kèm ground truth\n"
        "\n"
        "Cách dùng:\n"
        "  csi_synth [--out FILE | --udp HOST:PORT] [tuỳ chọn]\n"
        "\n"
        "Đầu ra:\n"
        "  --out FILE           ghi ra tệp (mặc định: các khung nối tiếp nhau)\n"
        "  --format raw|capture raw = khung trần; capture = có tiền tố\n"
        "                       8 byte mốc thời gian + 4 byte độ dài (csi_replay đọc được)\n"
        "  --udp HOST:PORT      phát datagram UDP theo thời gian thực\n"
        "  --truth FILE         nơi ghi JSON ground truth (mặc định FILE.truth.json)\n"
        "\n"
        "Kênh truyền:\n"
        "  --nodes N            số node thu (mặc định 3, tối đa 8)\n"
        "  --subcarriers N      số sóng mang, luỹ thừa 2 khuyến nghị (mặc định 64)\n"
        "  --bandwidth MHZ      băng thông (mặc định 20)\n"
        "  --center MHZ         tần số trung tâm (mặc định 2437)\n"
        "  --rate HZ            tốc độ gói mỗi node (mặc định 50)\n"
        "  --duration SEC       thời lượng (mặc định 60)\n"
        "  --jitter FRAC        rung nhịp gói theo tỉ lệ chu kỳ (mặc định 0.02)\n"
        "  --snr DB             tỉ số tín/tạp (mặc định 35)\n"
        "  --depth D            độ sâu điều biên nhịp thở (mặc định 0.05)\n"
        "  --motion             thêm thành phần chuyển động 1-3 Hz\n"
        "  --motion-depth D     độ sâu chuyển động (mặc định 0.5)\n"
        "  --person BPM,X,Y,Z   thêm một người (lặp lại được)\n"
        "  --node X,Y,Z         thay vị trí node thứ tự tiếp theo (lặp lại được)\n"
        "  --ap X,Y,Z           vị trí AP phát (mặc định 0,2.7,0)\n"
        "  --tx-mac MAC         MAC máy phát ghi vào CsiHeader\n"
        "  --seed N             hạt giống ngẫu nhiên (mặc định 1)\n"
        "  --speed S            hệ số tăng tốc khi phát UDP (mặc định 1.0)\n"
        "  -h, --help           trợ giúp này\n");
}

Vec3 parse_vec3(const char* s, const char* what) {
    std::string str(s);
    std::vector<std::string> parts;
    size_t start = 0;
    for (;;) {
        const size_t comma = str.find(',', start);
        parts.push_back(str.substr(start, comma == std::string::npos ? comma : comma - start));
        if (comma == std::string::npos) break;
        start = comma + 1;
    }
    if (parts.size() != 3) fail(std::string(what) + " cần dạng X,Y,Z: " + s);
    return Vec3(parse_double(parts[0].c_str(), what),
                parse_double(parts[1].c_str(), what),
                parse_double(parts[2].c_str(), what));
}

Options parse_args(int argc, char** argv, bool* want_exit) {
    Options o;
    std::vector<Vec3> node_override;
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
        } else if (a == "--out") {
            o.out_path = next("--out");
        } else if (a == "--truth") {
            o.truth_path = next("--truth");
        } else if (a == "--format") {
            const std::string v = next("--format");
            if (v == "raw") o.format = FileFormat::kRawFrames;
            else if (v == "capture") o.format = FileFormat::kCapture;
            else fail("--format chỉ nhận raw hoặc capture");
        } else if (a == "--udp") {
            parse_hostport(next("--udp"), &o.udp_host, &o.udp_port);
            o.use_udp = true;
        } else if (a == "--nodes") {
            o.n_nodes = static_cast<int>(parse_long(next("--nodes"), "--nodes"));
        } else if (a == "--subcarriers") {
            o.n_sub = static_cast<int>(parse_long(next("--subcarriers"), "--subcarriers"));
        } else if (a == "--bandwidth") {
            o.bandwidth_mhz = static_cast<int>(parse_long(next("--bandwidth"), "--bandwidth"));
        } else if (a == "--center") {
            o.center_mhz = parse_double(next("--center"), "--center");
        } else if (a == "--rate") {
            o.rate_hz = parse_double(next("--rate"), "--rate");
        } else if (a == "--duration") {
            o.duration_sec = parse_double(next("--duration"), "--duration");
        } else if (a == "--jitter") {
            o.jitter_frac = parse_double(next("--jitter"), "--jitter");
        } else if (a == "--snr") {
            o.snr_db = parse_double(next("--snr"), "--snr");
        } else if (a == "--depth") {
            o.mod_depth = parse_double(next("--depth"), "--depth");
        } else if (a == "--motion") {
            o.motion = true;
        } else if (a == "--motion-depth") {
            o.motion_depth = parse_double(next("--motion-depth"), "--motion-depth");
        } else if (a == "--person") {
            o.people.push_back(parse_person(next("--person")));
        } else if (a == "--node") {
            node_override.push_back(parse_vec3(next("--node"), "--node"));
        } else if (a == "--ap") {
            o.ap_pos = parse_vec3(next("--ap"), "--ap");
        } else if (a == "--tx-mac") {
            const std::string value = next("--tx-mac");
            if (!fastc::parse_mac(value, &o.tx_mac))
                fail("--tx-mac cần dạng aa:bb:cc:dd:ee:ff");
        } else if (a == "--seed") {
            o.seed = static_cast<uint64_t>(parse_long(next("--seed"), "--seed"));
        } else if (a == "--speed") {
            o.speed = parse_double(next("--speed"), "--speed");
        } else {
            fail("tham số không nhận ra: " + a);
        }
    }

    if (o.out_path.empty() && !o.use_udp)
        fail("cần --out FILE hoặc --udp HOST:PORT");
    if (o.n_nodes < 1 || o.n_nodes > kMaxDefaultNodes)
        fail("--nodes phải trong 1.." + std::to_string(kMaxDefaultNodes) +
             " (thêm --node X,Y,Z nếu muốn bố cục khác)");
    if (o.n_sub < 1 || o.n_sub > static_cast<int>(fastc::kMaxSubcarriers))
        fail("--subcarriers ngoài dải 1..4096");
    if (o.bandwidth_mhz <= 0 || o.bandwidth_mhz > 65535) fail("--bandwidth không hợp lệ");
    if (o.rate_hz <= 0.0) fail("--rate phải dương");
    if (o.duration_sec <= 0.0) fail("--duration phải dương");
    if (o.jitter_frac < 0.0 || o.jitter_frac > 0.45) fail("--jitter phải trong [0, 0.45]");
    if (o.speed <= 0.0) fail("--speed phải dương");
    if (o.mod_depth < 0.0 || o.mod_depth > 1.0) fail("--depth phải trong [0, 1]");
    if (static_cast<size_t>(node_override.size()) > static_cast<size_t>(o.n_nodes))
        fail("số --node nhiều hơn --nodes");

    o.nodes.resize(static_cast<size_t>(o.n_nodes));
    for (int i = 0; i < o.n_nodes; ++i) {
        NodeSpec& n = o.nodes[static_cast<size_t>(i)];
        n.id = static_cast<uint8_t>(i + 1);
        n.pos = (static_cast<size_t>(i) < node_override.size())
                    ? node_override[static_cast<size_t>(i)]
                    : kDefaultNodePos[i];
        n.mac[0] = 0x02;
        n.mac[5] = n.id;
    }

    if (o.people.empty()) {
        // Một người thở 15 bpm, ngồi lệch tâm phòng: mặc định có ích để chạy thử.
        Person p;
        p.bpm = 15.0;
        p.pos = Vec3(1.0, 1.2, 0.5);
        o.people.push_back(p);
    }
    if (o.truth_path.empty() && !o.out_path.empty())
        o.truth_path = o.out_path + ".truth.json";

    return o;
}

// --------------------------------------------------------------------------
// Đầu ra
// --------------------------------------------------------------------------

bool write_all(int fd, const void* buf, size_t len) {
    const uint8_t* p = static_cast<const uint8_t*>(buf);
    size_t off = 0;
    while (off < len) {
        const ssize_t n = ::write(fd, p + off, len - off);
        if (n < 0) {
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

// Gộp ghi tệp và gửi UDP sau một giao diện, để vòng lặp sinh tín hiệu không
// phải quan tâm đích đến.
class Sink {
public:
    ~Sink() { close_fd(); }

    void open_file(const std::string& path, FileFormat fmt) {
        fd_ = ::open(path.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
        if (fd_ < 0) fail("không mở được " + path + ": " + std::strerror(errno));
        is_udp_ = false;
        fmt_ = fmt;
        buf_.reserve(1u << 16);
    }

    void open_udp(const std::string& host, int port) {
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
        is_udp_ = true;
    }

    // Trả về false nếu ghi/gửi hỏng; gọi err() để biết lý do.
    bool emit(const uint8_t* frame, size_t len, uint64_t t_ns) {
        if (is_udp_) {
            if (len <= fastc::kMaxCsiDatagram)
                return send_datagram(frame, len);
            size_t full_len = 0;
            if (!fastc::csi_validate(frame, len, &full_len) ||
                full_len != len) {
                err_ = "khung lớn không phải CSI đầy đủ hợp lệ";
                return false;
            }
            fastc::CsiHeader h{};
            std::memcpy(&h, frame, sizeof(h));
            const uint8_t count =
                fastc::csi_fragment_count(h.n_subcarriers);
            fragment_.resize(fastc::kMaxCsiDatagram);
            for (uint8_t index = 0; index < count; ++index) {
                size_t fragment_len = 0;
                if (!fastc::csi_write_fragment(
                        frame, len, index, fragment_.data(), fragment_.size(),
                        &fragment_len)) {
                    err_ = "không phân mảnh được khung CSI";
                    return false;
                }
                if (!send_datagram(fragment_.data(), fragment_len))
                    return false;
            }
            return true;
        }
        if (fmt_ == FileFormat::kCapture) {
            uint8_t hdr[12];
            put_u64_le(hdr, t_ns);
            put_u32_le(hdr + 8, static_cast<uint32_t>(len));
            buf_.insert(buf_.end(), hdr, hdr + sizeof(hdr));
        }
        buf_.insert(buf_.end(), frame, frame + len);
        if (buf_.size() >= (1u << 16)) return flush();
        return true;
    }

    bool flush() {
        if (is_udp_ || buf_.empty()) return true;
        if (!write_all(fd_, buf_.data(), buf_.size())) {
            err_ = std::string("ghi tệp thất bại: ") + std::strerror(errno);
            return false;
        }
        buf_.clear();
        return true;
    }

    bool finish() {
        if (!flush()) return false;
        return close_fd();
    }

    const std::string& err() const { return err_; }

private:
    bool send_datagram(const uint8_t* data, size_t len) {
        for (;;) {
            const ssize_t n = ::sendto(
                fd_, data, len, 0,
                reinterpret_cast<const sockaddr*>(&addr_), addr_len_);
            if (n >= 0) {
                if (static_cast<size_t>(n) != len) {
                    err_ = "sendto gửi thiếu byte";
                    return false;
                }
                return true;
            }
            if (errno == EINTR) continue;
            if (errno == ENOBUFS || errno == EAGAIN ||
                errno == EWOULDBLOCK) {
                timespec ts{0, 1000000};
                ::nanosleep(&ts, nullptr);
                continue;
            }
            err_ = std::string("sendto thất bại: ") +
                   std::strerror(errno);
            return false;
        }
    }

    bool close_fd() {
        if (fd_ < 0) return true;
        const int fd = fd_;
        fd_ = -1;
        // close() có thể báo lỗi ghi trễ trên NFS -- không được bỏ qua.
        if (::close(fd) != 0) {
            err_ = std::string("close thất bại: ") + std::strerror(errno);
            return false;
        }
        return true;
    }

    int fd_ = -1;
    bool is_udp_ = false;
    FileFormat fmt_ = FileFormat::kRawFrames;
    std::vector<uint8_t> buf_;
    std::vector<uint8_t> fragment_;
    sockaddr_storage addr_{};
    socklen_t addr_len_ = 0;
    std::string err_;
};

// --------------------------------------------------------------------------
// Mô hình kênh
// --------------------------------------------------------------------------

struct PersonPath {
    double d_tx = 0.0;    // AP -> người
    double d_rx = 0.0;    // người -> node
    double path_len = 0.0;
    double excess = 0.0;  // vượt quá đường thẳng AP->node (cái mà DSP đo được)
    double amp = 0.0;
};

struct NodeChannel {
    std::vector<cplx> stat;                 // [k]
    std::vector<std::vector<cplx>> person;  // [p][k]
    std::vector<PersonPath> paths;          // [p]
    double los_len = 0.0;
    double noise_sigma = 0.0;  // độ lệch chuẩn mỗi thành phần I/Q (trước lượng tử)
    double scale = 1.0;        // hệ số sang int16
    int8_t rssi_dbm = -50;
    uint32_t seq = 0;
    uint64_t next_t_ns = 0;
};

// Thành phần chuyển động dải rộng 1-3 Hz: tổng các sin ngẫu nhiên, chuẩn hoá
// để phương sai không phụ thuộc số thành phần.
struct MotionProcess {
    std::vector<double> f;
    std::vector<double> phi;
    double gain = 0.0;

    double value(double t) const {
        double s = 0.0;
        for (size_t i = 0; i < f.size(); ++i) s += std::sin(2.0 * kPi * f[i] * t + phi[i]);
        return gain * s;
    }
};

std::string mac_to_string(const uint8_t mac[6]) {
    char b[18];
    std::snprintf(b, sizeof(b), "%02x:%02x:%02x:%02x:%02x:%02x",
                  static_cast<unsigned>(mac[0]), static_cast<unsigned>(mac[1]),
                  static_cast<unsigned>(mac[2]), static_cast<unsigned>(mac[3]),
                  static_cast<unsigned>(mac[4]), static_cast<unsigned>(mac[5]));
    return std::string(b);
}

int16_t quantise(double v) {
    const double r = std::nearbyint(v);
    if (r > 32767.0) return 32767;
    if (r < -32768.0) return -32768;
    return static_cast<int16_t>(r);
}

// --------------------------------------------------------------------------
// JSON ground truth (viết tay -- dự án không được phép có phụ thuộc ngoài)
// --------------------------------------------------------------------------

// 12 chữ số có nghĩa: ground truth phải chính xác hơn mọi dung sai mà kiểm thử
// dùng, nếu không chính tệp tham chiếu lại thành nguồn sai số.
std::string jnum(double v, int prec = 12) {
    char b[64];
    std::snprintf(b, sizeof(b), "%.*g", prec, v);
    return std::string(b);
}

std::string jstr(const std::string& s) {
    std::string out = "\"";
    for (const char c : s) {
        switch (c) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default:
                if (static_cast<unsigned char>(c) < 0x20) {
                    char b[8];
                    std::snprintf(b, sizeof(b), "\\u%04x", static_cast<unsigned>(c) & 0xFFu);
                    out += b;
                } else {
                    out += c;
                }
        }
    }
    out += "\"";
    return out;
}

std::string build_truth_json(const Options& o,
                             const std::vector<NodeChannel>& chans,
                             uint64_t n_frames,
                             double subcarrier_spacing_hz,
                             double center_hz,
                             uint64_t wall_ns) {
    std::string j;
    j += "{\n";
    j += "  \"tool\": \"csi_synth\",\n";
    j += "  \"truth_version\": 1,\n";
    j += "  \"generated_unix_ns\": " + std::to_string(wall_ns) + ",\n";
    j += "  \"seed\": " + std::to_string(o.seed) + ",\n";
    j += "  \"output\": " + jstr(o.use_udp ? (o.udp_host + ":" + std::to_string(o.udp_port))
                                           : o.out_path) + ",\n";
    j += "  \"file_format\": " +
         jstr(o.use_udp ? "udp_datagrams"
                        : (o.format == FileFormat::kCapture ? "capture_ts8_len4"
                                                            : "raw_frames")) + ",\n";
    j += "  \"wire\": {\n";
    j += "    \"version\": " + std::to_string(static_cast<int>(fastc::kWireVersion)) + ",\n";
    j += "    \"header_bytes\": 32,\n";
    j += "    \"n_subcarriers\": " + std::to_string(o.n_sub) + ",\n";
    j += "    \"bandwidth_mhz\": " + std::to_string(o.bandwidth_mhz) + ",\n";
    j += "    \"center_freq_hz\": " + jnum(center_hz, 12) + ",\n";
    j += "    \"subcarrier_spacing_hz\": " + jnum(subcarrier_spacing_hz, 12) + ",\n";
    j += "    \"subcarrier_index_base\": " + std::to_string(-o.n_sub / 2) + "\n";
    j += "  },\n";
    j += "  \"capture\": {\n";
    j += "    \"rate_hz\": " + jnum(o.rate_hz) + ",\n";
    j += "    \"duration_sec\": " + jnum(o.duration_sec) + ",\n";
    j += "    \"frames_per_node\": " + std::to_string(n_frames) + ",\n";
    j += "    \"total_frames\": " + std::to_string(n_frames * o.nodes.size()) + ",\n";
    j += "    \"jitter_frac\": " + jnum(o.jitter_frac) + ",\n";
    j += "    \"t0_device_ns\": " + std::to_string(o.t0_ns) + "\n";
    j += "  },\n";
    j += "  \"channel\": {\n";
    j += "    \"snr_db\": " + jnum(o.snr_db) + ",\n";
    j += "    \"breathing_mod_depth\": " + jnum(o.mod_depth) + ",\n";
    j += "    \"motion_enabled\": " + std::string(o.motion ? "true" : "false") + ",\n";
    j += "    \"motion_depth\": " + jnum(o.motion ? o.motion_depth : 0.0) + ",\n";
    j += "    \"motion_band_hz\": [" + jnum(o.motion_lo_hz) + ", " + jnum(o.motion_hi_hz) + "],\n";
    j += "    \"person_gain\": " + jnum(o.person_gain) + ",\n";
    j += "    \"static_paths_per_node\": " + std::to_string(o.n_static_paths) + ",\n";
    j += "    \"speed_of_light_m_s\": " + jnum(kLightSpeed, 12) + "\n";
    j += "  },\n";
    j += "  \"ap\": {\"x\": " + jnum(o.ap_pos.x) + ", \"y\": " + jnum(o.ap_pos.y) +
         ", \"z\": " + jnum(o.ap_pos.z) + ", \"mac\": " +
         jstr(mac_to_string(o.tx_mac.data())) + "},\n";

    j += "  \"nodes\": [\n";
    for (size_t i = 0; i < o.nodes.size(); ++i) {
        const NodeSpec& n = o.nodes[i];
        const NodeChannel& c = chans[i];
        j += "    {\"id\": " + std::to_string(static_cast<int>(n.id)) +
             ", \"x\": " + jnum(n.pos.x) + ", \"y\": " + jnum(n.pos.y) +
             ", \"z\": " + jnum(n.pos.z) +
             ", \"mac\": " + jstr(mac_to_string(n.mac)) +
             ", \"los_len_m\": " + jnum(c.los_len) +
             ", \"rssi_dbm\": " + std::to_string(static_cast<int>(c.rssi_dbm)) +
             ", \"quant_scale\": " + jnum(c.scale) +
             ", \"noise_sigma\": " + jnum(c.noise_sigma) + "}";
        j += (i + 1 == o.nodes.size()) ? "\n" : ",\n";
    }
    j += "  ],\n";

    j += "  \"people\": [\n";
    for (size_t p = 0; p < o.people.size(); ++p) {
        const Person& per = o.people[p];
        j += "    {\n";
        j += "      \"index\": " + std::to_string(p) + ",\n";
        j += "      \"bpm\": " + jnum(per.bpm) + ",\n";
        j += "      \"breathing_hz\": " + jnum(per.breathing_hz()) + ",\n";
        j += "      \"x\": " + jnum(per.pos.x) + ", \"y\": " + jnum(per.pos.y) +
             ", \"z\": " + jnum(per.pos.z) + ",\n";
        j += "      \"phase_rad\": " + jnum(per.phase) + ",\n";
        j += "      \"paths\": [\n";
        for (size_t i = 0; i < o.nodes.size(); ++i) {
            const PersonPath& pp = chans[i].paths[p];
            j += "        {\"node_id\": " + std::to_string(static_cast<int>(o.nodes[i].id)) +
                 ", \"tx_to_person_m\": " + jnum(pp.d_tx) +
                 ", \"person_to_rx_m\": " + jnum(pp.d_rx) +
                 ", \"path_len_m\": " + jnum(pp.path_len) +
                 ", \"excess_over_los_m\": " + jnum(pp.excess) +
                 ", \"amplitude\": " + jnum(pp.amp) + "}";
            j += (i + 1 == o.nodes.size()) ? "\n" : ",\n";
        }
        j += "      ]\n";
        j += "    }";
        j += (p + 1 == o.people.size()) ? "\n" : ",\n";
    }
    j += "  ]\n";
    j += "}\n";
    return j;
}

uint64_t wall_clock_ns() {
    timespec ts{};
    if (::clock_gettime(CLOCK_REALTIME, &ts) != 0) return 0;
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ull + static_cast<uint64_t>(ts.tv_nsec);
}

// Ngủ tới mốc tuyệt đối trên đồng hồ đơn điệu: không trôi dồn như sleep tương đối.
void sleep_until_mono(uint64_t deadline_ns) {
    timespec ts{};
    ts.tv_sec = static_cast<time_t>(deadline_ns / 1000000000ull);
    ts.tv_nsec = static_cast<long>(deadline_ns % 1000000000ull);
    for (;;) {
        const int rc = ::clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr);
        if (rc == 0 || rc != EINTR) return;
        if (g_stop) return;
    }
}

uint64_t mono_ns() {
    timespec ts{};
    if (::clock_gettime(CLOCK_MONOTONIC, &ts) != 0) return 0;
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ull + static_cast<uint64_t>(ts.tv_nsec);
}

int run(int argc, char** argv) {
    bool want_exit = false;
    Options o = parse_args(argc, argv, &want_exit);
    if (want_exit) return 0;

    const size_t n_sub = static_cast<size_t>(o.n_sub);
    const size_t n_nodes = o.nodes.size();
    const size_t n_people = o.people.size();
    const double center_hz = o.center_mhz * 1e6;
    const double spacing_hz =
        static_cast<double>(o.bandwidth_mhz) * 1e6 / static_cast<double>(o.n_sub);
    const uint64_t n_frames =
        static_cast<uint64_t>(o.duration_sec * o.rate_hz + 0.5);
    if (n_frames == 0) fail("thời lượng quá ngắn: không sinh được khung nào");

    std::mt19937_64 rng(o.seed);
    std::uniform_real_distribution<double> uni(0.0, 1.0);
    std::normal_distribution<double> gauss(0.0, 1.0);

    // Pha ban đầu của từng người: cố định theo seed nên tái lập được.
    for (Person& p : o.people) p.phase = 2.0 * kPi * uni(rng);

    // Chuyển động thân người: mỗi người một quá trình dải rộng riêng.
    std::vector<MotionProcess> motions(n_people);
    if (o.motion) {
        constexpr int kTones = 8;
        for (size_t p = 0; p < n_people; ++p) {
            motions[p].f.resize(kTones);
            motions[p].phi.resize(kTones);
            for (int i = 0; i < kTones; ++i) {
                motions[p].f[static_cast<size_t>(i)] =
                    o.motion_lo_hz + (o.motion_hi_hz - o.motion_lo_hz) * uni(rng);
                motions[p].phi[static_cast<size_t>(i)] = 2.0 * kPi * uni(rng);
            }
            motions[p].gain = o.motion_depth / std::sqrt(static_cast<double>(kTones));
        }
    }

    // --- dựng kênh cho từng node ------------------------------------------
    std::vector<NodeChannel> chans(n_nodes);
    for (size_t i = 0; i < n_nodes; ++i) {
        NodeChannel& c = chans[i];
        const Vec3& rx = o.nodes[i].pos;
        c.los_len = fastc::distance(o.ap_pos, rx);
        if (c.los_len < 1e-3) fail("node trùng vị trí AP");

        c.stat.assign(n_sub, cplx(0.0, 0.0));
        // Đường thẳng + các phản xạ tĩnh (tường, đồ đạc): biên độ ~ 1/d.
        struct StaticPath { double amp; double delay; double phase; };
        std::vector<StaticPath> sp;
        sp.push_back({1.0 / c.los_len, c.los_len / kLightSpeed, 0.0});
        for (int s = 1; s < o.n_static_paths; ++s) {
            const double extra = 0.5 + 4.0 * uni(rng);
            const double d = c.los_len + extra;
            sp.push_back({0.35 * (0.4 + 0.6 * uni(rng)) / d, d / kLightSpeed,
                          2.0 * kPi * uni(rng)});
        }
        for (size_t k = 0; k < n_sub; ++k) {
            const double kk = static_cast<double>(static_cast<long>(k) -
                                                  static_cast<long>(n_sub / 2));
            const double f_k = center_hz + kk * spacing_hz;
            cplx h(0.0, 0.0);
            for (const StaticPath& s : sp)
                h += std::polar(s.amp, s.phase - 2.0 * kPi * f_k * s.delay);
            c.stat[k] = h;
        }

        // Thành phần của từng người: tán xạ song tĩnh AP -> người -> node.
        c.person.assign(n_people, std::vector<cplx>(n_sub, cplx(0.0, 0.0)));
        c.paths.assign(n_people, PersonPath{});
        for (size_t p = 0; p < n_people; ++p) {
            PersonPath& pp = c.paths[p];
            pp.d_tx = fastc::distance(o.ap_pos, o.people[p].pos);
            pp.d_rx = fastc::distance(o.people[p].pos, rx);
            pp.path_len = pp.d_tx + pp.d_rx;
            pp.excess = pp.path_len - c.los_len;
            if (pp.d_tx < 1e-3 || pp.d_rx < 1e-3) fail("người trùng vị trí AP hoặc node");
            pp.amp = o.person_gain / (pp.d_tx * pp.d_rx);
            const double tau = pp.path_len / kLightSpeed;
            for (size_t k = 0; k < n_sub; ++k) {
                const double kk = static_cast<double>(static_cast<long>(k) -
                                                      static_cast<long>(n_sub / 2));
                const double f_k = center_hz + kk * spacing_hz;
                c.person[p][k] = std::polar(pp.amp, -2.0 * kPi * f_k * tau);
            }
        }

        // Công suất trung bình của tín hiệu sạch -> mức nhiễu và hệ số lượng tử.
        double power = 0.0;
        for (size_t k = 0; k < n_sub; ++k) {
            cplx h = c.stat[k];
            for (size_t p = 0; p < n_people; ++p) h += c.person[p][k];
            power += std::norm(h);
        }
        power /= static_cast<double>(n_sub);
        if (power <= 0.0) fail("công suất kênh bằng 0 -- hình học sai?");
        const double rms = std::sqrt(power);
        c.scale = kTargetRms / rms;
        // sigma cho MỖI thành phần I/Q: tổng phương sai phức = power/SNR.
        c.noise_sigma = std::sqrt(power / std::pow(10.0, o.snr_db / 10.0) * 0.5);
        // RSSI ~ suy hao đường truyền tự do, đủ hợp lý để tầng trên dùng được.
        const double rssi = -30.0 - 20.0 * std::log10(c.los_len > 1.0 ? c.los_len : 1.0);
        c.rssi_dbm = static_cast<int8_t>(std::lrint(rssi < -128.0 ? -128.0
                                                                 : (rssi > 127.0 ? 127.0 : rssi)));
        c.next_t_ns = o.t0_ns;
    }

    // --- mở đích ----------------------------------------------------------
    Sink sink;
    if (o.use_udp) sink.open_udp(o.udp_host, o.udp_port);
    else sink.open_file(o.out_path, o.format);

    struct sigaction sa{};
    sa.sa_handler = on_signal;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = 0;
    if (::sigaction(SIGINT, &sa, nullptr) != 0 || ::sigaction(SIGTERM, &sa, nullptr) != 0)
        fail(std::string("sigaction thất bại: ") + std::strerror(errno));
    // Không để một đích UDP đóng (ICMP) hay đường ống gãy giết tiến trình.
    std::signal(SIGPIPE, SIG_IGN);

    // --- vòng lặp sinh ----------------------------------------------------
    std::vector<uint8_t> frame(fastc::csi_frame_size(static_cast<uint16_t>(o.n_sub)));
    fastc::CsiHeader hdr{};
    hdr.magic[0] = fastc::kWireMagic0;
    hdr.magic[1] = fastc::kWireMagic1;
    hdr.version = fastc::kWireVersion;
    hdr.n_subcarriers = static_cast<uint16_t>(o.n_sub);
    hdr.bandwidth_mhz = static_cast<uint16_t>(o.bandwidth_mhz);
    hdr.agc_gain = 32;
    hdr.antenna_idx = 0;
    hdr.flags = fastc::kFlagLosPresent;
    std::copy(o.tx_mac.begin(), o.tx_mac.end(), hdr.tx_mac);

    std::vector<double> mod(n_people, 1.0);
    const double dt = 1.0 / o.rate_hz;
    const uint64_t mono_start = mono_ns();
    uint64_t emitted = 0;

    for (uint64_t i = 0; i < n_frames && !g_stop; ++i) {
        const double t = static_cast<double>(i) * dt;

        if (o.use_udp) {
            const double wait_s = t / o.speed;
            sleep_until_mono(mono_start + static_cast<uint64_t>(wait_s * 1e9));
            if (g_stop) break;
        }

        for (size_t nd = 0; nd < n_nodes && !g_stop; ++nd) {
            NodeChannel& c = chans[nd];

            // Dấu thời gian thiết bị: có rung nhịp, và luôn tăng đơn điệu.
            const double jit = o.jitter_frac > 0.0
                                   ? (uni(rng) * 2.0 - 1.0) * o.jitter_frac * dt
                                   : 0.0;
            double tt = t + jit;
            if (tt < 0.0) tt = 0.0;
            uint64_t t_ns = o.t0_ns + static_cast<uint64_t>(tt * 1e9);
            if (t_ns <= c.next_t_ns && i > 0) t_ns = c.next_t_ns + 1;
            c.next_t_ns = t_ns;

            hdr.node_id = o.nodes[nd].id;
            hdr.seq = c.seq++;
            hdr.t_device_ns = t_ns;
            hdr.rssi_dbm = c.rssi_dbm;
            std::memcpy(frame.data(), &hdr, sizeof(hdr));

            // Hệ số điều biên của từng người tại thời điểm này -- ĐÂY là trục
            // thời gian thật mà tầng DSP phải biến đổi Fourier trên đó.
            for (size_t p = 0; p < n_people; ++p) {
                const Person& per = o.people[p];
                double m = 1.0 + o.mod_depth *
                                     std::sin(2.0 * kPi * per.breathing_hz() * t + per.phase);
                if (o.motion) m += motions[p].value(t);
                mod[p] = m;
            }

            uint8_t* out = frame.data() + sizeof(fastc::CsiHeader);
            for (size_t k = 0; k < n_sub; ++k) {
                cplx h = c.stat[k];
                for (size_t p = 0; p < n_people; ++p) h += c.person[p][k] * mod[p];
                h += cplx(gauss(rng) * c.noise_sigma, gauss(rng) * c.noise_sigma);
                const int16_t re = quantise(h.real() * c.scale);
                const int16_t im = quantise(h.imag() * c.scale);
                // int16 little-endian, khớp mô tả trong wire.h.
                const uint16_t ure = static_cast<uint16_t>(re);
                const uint16_t uim = static_cast<uint16_t>(im);
                out[k * 4 + 0] = static_cast<uint8_t>(ure & 0xFFu);
                out[k * 4 + 1] = static_cast<uint8_t>((ure >> 8) & 0xFFu);
                out[k * 4 + 2] = static_cast<uint8_t>(uim & 0xFFu);
                out[k * 4 + 3] = static_cast<uint8_t>((uim >> 8) & 0xFFu);
            }

            if (!sink.emit(frame.data(), frame.size(), t_ns))
                fail(sink.err());
            ++emitted;
        }
    }

    if (!sink.finish()) fail(sink.err());

    // --- ground truth -----------------------------------------------------
    const std::string truth =
        build_truth_json(o, chans, n_frames, spacing_hz, center_hz, wall_clock_ns());
    if (!o.truth_path.empty()) {
        const int fd = ::open(o.truth_path.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
        if (fd < 0) fail("không mở được " + o.truth_path + ": " + std::strerror(errno));
        const bool ok = write_all(fd, truth.data(), truth.size());
        const int write_errno = errno;
        const bool closed = (::close(fd) == 0);
        if (!ok) fail("không ghi được " + o.truth_path + ": " + std::strerror(write_errno));
        if (!closed) fail("không đóng được " + o.truth_path + ": " + std::strerror(errno));
    }

    std::fputs(truth.c_str(), stdout);
    std::fprintf(stderr, "csi_synth: %llu khung (%zu node x %llu), %s%s\n",
                 static_cast<unsigned long long>(emitted), n_nodes,
                 static_cast<unsigned long long>(n_frames),
                 o.use_udp ? (o.udp_host + ":" + std::to_string(o.udp_port)).c_str()
                           : o.out_path.c_str(),
                 g_stop ? " (dừng sớm do tín hiệu)" : "");
    if (!o.truth_path.empty())
        std::fprintf(stderr, "csi_synth: ground truth -> %s\n", o.truth_path.c_str());
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    try {
        return run(argc, argv);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "csi_synth: lỗi: %s\n", e.what());
        return 1;
    }
}
