// API HTTP + SSE: phát kết quả hợp nhất ra ngoài.
//
// Khác biệt so với dự án cũ (đều là lỗi đã thực sự làm chết tiến trình render):
//   - MỘT vòng lặp epoll cho MỌI kết nối. Dự án cũ tạo một thread cho mỗi
//     socket rồi read() chặn vô thời hạn, nên 80 kết nối treo = 80 thread và
//     một slowloris tầm thường là đủ để hạ dịch vụ.
//   - Gom request tới khi thấy CRLFCRLF mới phân tích. Dự án cũ read() đúng một
//     lần và coi như cả request đã tới trọn vẹn.
//   - Mọi send() đều kiểm tra giá trị trả về và dùng MSG_NOSIGNAL. Dự án cũ để
//     mặc SIGPIPE: một request /api/v1/debug bị người dùng huỷ giữa chừng là
//     giết luôn cả tiến trình, vĩnh viễn, vì không có gì khởi động lại nó.
//   - Trang điều hành nhúng thẳng trong binary: mặt bằng trực tiếp tự chứa,
//     không CDN hay thư viện ngoài. Vì vậy mạng LAN cô lập vẫn dùng đầy đủ.
//
// Nguyên tắc dữ liệu: vị trí là null khi fusion chưa đo được cự ly. Toàn bộ
// mục đích của lần viết lại này là KHÔNG BAO GIỜ bịa ra toạ độ.

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <string.h>
#include <sys/epoll.h>
#include <sys/eventfd.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <time.h>
#include <unistd.h>
#include <poll.h>
#include <thread>

#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include "fastc/fusion.h"
#include "fastc/geometry.h"
#include "fastc/observation.h"
#include "spatial_console.h"

namespace fastc {

// ---------------------------------------------------------------------------
// API công khai (khai báo tại chỗ theo hợp đồng của module)
// ---------------------------------------------------------------------------

struct ApiConfig {
    uint16_t port = 8765;
    std::string bind_address = "127.0.0.1";
};

class ApiServer {
public:
    ApiServer(const ApiConfig& cfg, const SiteConfig& site);
    ~ApiServer();

    ApiServer(const ApiServer&) = delete;
    ApiServer& operator=(const ApiServer&) = delete;

    void start();  // chặn; chạy vòng accept
    void stop();
    void publish(const std::vector<FusedPerson>& persons, uint64_t t_ns);
    void publish_node_report(const NodeReport& report);

private:
    struct Conn {
        std::string in;             // request đang gom, có trần cứng
        std::string out;            // dữ liệu chờ ghi (socket non-blocking)
        uint64_t last_active_ns = 0;
        bool sse = false;           // đã nâng cấp thành text/event-stream
        bool closing = false;       // đóng ngay sau khi xả hết out
        bool handled = false;       // đã trả lời một request rồi
    };

    // --- vòng lặp sự kiện ---
    void on_accept();
    void on_readable(int fd);
    void dispatch(Conn& c);
    void flush(int fd);
    void close_conn(int fd);
    bool arm(int fd, const Conn& c);
    void sweep(uint64_t now);
    void drain_wake();
    void broadcast(const std::string& payload);
    void queue(Conn& c, const std::string& s);

    // --- sinh JSON ---
    std::string json_persons() const;
    std::string json_nodes() const;
    std::string json_health() const;

    ApiConfig cfg_;
    SiteConfig site_;

    int listen_fd_ = -1;
    int epoll_fd_ = -1;
    int wake_fd_ = -1;
    uint64_t start_ns_ = 0;
    uint64_t last_hb_ns_ = 0;
    std::atomic<bool> running_{false};

    std::unordered_map<int, Conn> conns_;

    // Ảnh chụp dùng chung với luồng fusion.
    mutable std::mutex mu_;
    std::vector<FusedPerson> persons_;
    uint64_t publish_t_ns_ = 0;     // dấu thời gian do fusion cung cấp
    uint64_t publish_mono_ns_ = 0;  // đồng hồ của chính server, để tính tuổi
    uint64_t publish_count_ = 0;
    std::vector<uint64_t> node_seen_ns_;  // song song với site_.nodes
    std::vector<NodeReport> node_reports_;
    std::vector<bool> node_report_valid_;
};

// ---------------------------------------------------------------------------
// Tiện ích cục bộ
// ---------------------------------------------------------------------------

namespace {

constexpr size_t kMaxRequestBytes = 8u * 1024u;      // trần bộ đệm đọc
constexpr uint64_t kIdleTimeoutNs = 10ull * 1000000000ull;
constexpr uint64_t kHeartbeatNs = 15ull * 1000000000ull;
constexpr size_t kMaxOutBytes = 256u * 1024u;        // client SSE quá chậm -> cắt
constexpr size_t kMaxConns = 256;
constexpr uint64_t kNodeFreshNs = 5ull * 1000000000ull;

const char* report_mode_name(uint8_t mode) {
    if (!node_mode_valid(mode)) return "unknown";
    return node_mode_name(static_cast<NodeMode>(mode));
}

uint64_t now_ns() {
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) return 0;
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ull +
           static_cast<uint64_t>(ts.tv_nsec);
}

void json_escape(const std::string& s, std::string* out) {
    for (char ch : s) {
        const unsigned char c = static_cast<unsigned char>(ch);
        switch (c) {
            case '"':  *out += "\\\""; break;
            case '\\': *out += "\\\\"; break;
            case '\n': *out += "\\n"; break;
            case '\r': *out += "\\r"; break;
            case '\t': *out += "\\t"; break;
            case '\b': *out += "\\b"; break;
            case '\f': *out += "\\f"; break;
            default:
                if (c < 0x20u || c == 0x7fu) {
                    char b[8];
                    std::snprintf(b, sizeof(b), "\\u%04x", static_cast<unsigned>(c));
                    *out += b;
                } else {
                    *out += ch;  // byte UTF-8 >= 0x20 đi thẳng, JSON cho phép
                }
        }
    }
}

// NaN/Inf không phải JSON hợp lệ -- phát null thay vì chuỗi rác mà JSON.parse
// của trình duyệt sẽ ném lỗi.
std::string json_num(double v) {
    if (!std::isfinite(v)) return "null";
    char b[40];
    const int n = std::snprintf(b, sizeof(b), "%.6g", v);
    if (n <= 0) return "null";
    return std::string(b, static_cast<size_t>(n));
}

std::string json_int(long long v) {
    char b[32];
    const int n = std::snprintf(b, sizeof(b), "%lld", v);
    if (n <= 0) return "0";
    return std::string(b, static_cast<size_t>(n));
}

void json_vec3(const Vec3& v, std::string* out) {
    *out += "{\"x\":" + json_num(v.x) +
            ",\"y\":" + json_num(v.y) +
            ",\"z\":" + json_num(v.z) + "}";
}

const char* topology_name(Topology t) {
    switch (t) {
        case Topology::kSharedAp:    return "shared_ap";
        case Topology::kColocatedTx: return "colocated_tx";
        case Topology::kMesh:        return "mesh";
    }
    return "unknown";
}

double ns_to_sec(uint64_t ns) { return static_cast<double>(ns) * 1e-9; }

std::string http_head(const char* status, const char* ctype, size_t len) {
    std::string h;
    h.reserve(220);
    h += "HTTP/1.1 ";
    h += status;
    h += "\r\nContent-Type: ";
    h += ctype;
    h += "\r\nContent-Length: ";
    h += json_int(static_cast<long long>(len));
    h += "\r\nCache-Control: no-store\r\n"
         "X-Content-Type-Options: nosniff\r\n"
         "Access-Control-Allow-Origin: *\r\n"
         "Connection: close\r\n\r\n";
    return h;
}


}  // namespace

// ---------------------------------------------------------------------------
// Vòng đời
// ---------------------------------------------------------------------------

ApiServer::ApiServer(const ApiConfig& cfg, const SiteConfig& site)
    : cfg_(cfg), site_(site) {
    node_seen_ns_.assign(site_.nodes.size(), 0);
    node_reports_.resize(site_.nodes.size());
    node_report_valid_.assign(site_.nodes.size(), false);
    start_ns_ = now_ns();
}

ApiServer::~ApiServer() {
    stop();
    for (auto& kv : conns_) {
        if (kv.first >= 0) ::close(kv.first);
    }
    conns_.clear();
    if (listen_fd_ >= 0) ::close(listen_fd_);
    if (epoll_fd_ >= 0) ::close(epoll_fd_);
    if (wake_fd_ >= 0) ::close(wake_fd_);
    listen_fd_ = epoll_fd_ = wake_fd_ = -1;
}

void ApiServer::stop() {
    if (!running_.exchange(false)) return;
    // Đánh thức vòng lặp để nó thoát ngay thay vì chờ hết timeout.
    if (wake_fd_ >= 0) {
        const uint64_t one = 1;
        ssize_t w;
        do { w = ::write(wake_fd_, &one, sizeof(one)); } while (w < 0 && errno == EINTR);
        (void)w;
    }
}

void ApiServer::start() {
    start_ns_ = now_ns();
    last_hb_ns_ = start_ns_;

    listen_fd_ = ::socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (listen_fd_ < 0) {
        std::fprintf(stderr, "api: socket: %s\n", strerror(errno));
        return;
    }
    int one = 1;
    if (::setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one)) != 0) {
        std::fprintf(stderr, "api: SO_REUSEADDR: %s\n", strerror(errno));
    }

    struct sockaddr_in addr;
    std::memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    if (::inet_pton(AF_INET, cfg_.bind_address.c_str(), &addr.sin_addr) != 1) {
        std::fprintf(stderr, "api: http_bind không phải IPv4 hợp lệ: %s\n",
                     cfg_.bind_address.c_str());
        ::close(listen_fd_);
        listen_fd_ = -1;
        return;
    }
    addr.sin_port = htons(cfg_.port);
    if (::bind(listen_fd_, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) != 0) {
        std::fprintf(stderr, "api: bind %u: %s\n", cfg_.port, strerror(errno));
        ::close(listen_fd_);
        listen_fd_ = -1;
        return;
    }
    if (::listen(listen_fd_, 64) != 0) {
        std::fprintf(stderr, "api: listen: %s\n", strerror(errno));
        ::close(listen_fd_);
        listen_fd_ = -1;
        return;
    }

    epoll_fd_ = ::epoll_create1(EPOLL_CLOEXEC);
    wake_fd_ = ::eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
    if (epoll_fd_ < 0 || wake_fd_ < 0) {
        std::fprintf(stderr, "api: epoll/eventfd: %s\n", strerror(errno));
        return;
    }

    struct epoll_event ev;
    std::memset(&ev, 0, sizeof(ev));
    ev.events = static_cast<uint32_t>(EPOLLIN);
    ev.data.fd = listen_fd_;
    if (::epoll_ctl(epoll_fd_, EPOLL_CTL_ADD, listen_fd_, &ev) != 0) {
        std::fprintf(stderr, "api: epoll_ctl listen: %s\n", strerror(errno));
        return;
    }
    ev.data.fd = wake_fd_;
    if (::epoll_ctl(epoll_fd_, EPOLL_CTL_ADD, wake_fd_, &ev) != 0) {
        std::fprintf(stderr, "api: epoll_ctl wake: %s\n", strerror(errno));
        return;
    }

    running_.store(true);
    std::fprintf(stderr, "api: nghe %s:%u\n", cfg_.bind_address.c_str(), cfg_.port);

    struct epoll_event events[64];
    while (running_.load()) {
        const int n = ::epoll_wait(epoll_fd_, events, 64, 1000);
        if (n < 0) {
            if (errno == EINTR) continue;
            std::fprintf(stderr, "api: epoll_wait: %s\n", strerror(errno));
            break;
        }
        for (int i = 0; i < n; ++i) {
            const int fd = events[i].data.fd;
            const uint32_t mask = events[i].events;
            if (fd == listen_fd_) {
                on_accept();
            } else if (fd == wake_fd_) {
                drain_wake();
            } else {
                // Có thể fd này đã bị đóng bởi một sự kiện trước trong cùng lô.
                if (conns_.find(fd) == conns_.end()) continue;
                if (mask & (static_cast<uint32_t>(EPOLLHUP) | static_cast<uint32_t>(EPOLLERR))) {
                    close_conn(fd);
                    continue;
                }
                if (mask & static_cast<uint32_t>(EPOLLOUT)) flush(fd);
                if (conns_.find(fd) == conns_.end()) continue;
                if (mask & (static_cast<uint32_t>(EPOLLIN) | static_cast<uint32_t>(EPOLLRDHUP))) {
                    on_readable(fd);
                }
            }
        }
        sweep(now_ns());
    }

    for (auto& kv : conns_) ::close(kv.first);
    conns_.clear();
    running_.store(false);
}

// ---------------------------------------------------------------------------
// Nhận kết nối / đọc / ghi
// ---------------------------------------------------------------------------

void ApiServer::on_accept() {
    for (;;) {
        const int fd = ::accept4(listen_fd_, nullptr, nullptr,
                                 SOCK_NONBLOCK | SOCK_CLOEXEC);
        if (fd < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) return;
            if (errno == EINTR || errno == ECONNABORTED) continue;
            // EMFILE/ENFILE: đừng quay tít, để lượt epoll sau thử lại.
            std::fprintf(stderr, "api: accept: %s\n", strerror(errno));
            return;
        }
        if (conns_.size() >= kMaxConns) {
            ::close(fd);  // quá tải: từ chối sớm thay vì cạn fd
            continue;
        }
        int one = 1;
        // SSE cần đi ngay, không chờ Nagle gom gói.
        (void)::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));

        Conn c;
        c.last_active_ns = now_ns();
        conns_.emplace(fd, std::move(c));

        struct epoll_event ev;
        std::memset(&ev, 0, sizeof(ev));
        ev.events = static_cast<uint32_t>(EPOLLIN) | static_cast<uint32_t>(EPOLLRDHUP);
        ev.data.fd = fd;
        if (::epoll_ctl(epoll_fd_, EPOLL_CTL_ADD, fd, &ev) != 0) {
            conns_.erase(fd);
            ::close(fd);
        }
    }
}

bool ApiServer::arm(int fd, const Conn& c) {
    struct epoll_event ev;
    std::memset(&ev, 0, sizeof(ev));
    ev.events = static_cast<uint32_t>(EPOLLIN) | static_cast<uint32_t>(EPOLLRDHUP);
    if (!c.out.empty()) ev.events |= static_cast<uint32_t>(EPOLLOUT);
    ev.data.fd = fd;
    return ::epoll_ctl(epoll_fd_, EPOLL_CTL_MOD, fd, &ev) == 0;
}

void ApiServer::close_conn(int fd) {
    auto it = conns_.find(fd);
    if (it == conns_.end()) return;
    conns_.erase(it);
    (void)::epoll_ctl(epoll_fd_, EPOLL_CTL_DEL, fd, nullptr);
    ::close(fd);
}

void ApiServer::queue(Conn& c, const std::string& s) {
    c.out += s;
}

void ApiServer::flush(int fd) {
    auto it = conns_.find(fd);
    if (it == conns_.end()) return;
    Conn& c = it->second;

    size_t sent = 0;
    while (sent < c.out.size()) {
        // MSG_NOSIGNAL: không bao giờ để SIGPIPE quyết định số phận tiến trình.
        const ssize_t n = ::send(fd, c.out.data() + sent, c.out.size() - sent,
                                 MSG_NOSIGNAL);
        if (n > 0) {
            sent += static_cast<size_t>(n);
            continue;
        }
        if (n < 0 && errno == EINTR) continue;
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) break;
        // EPIPE / ECONNRESET / n == 0: peer đã đi, chỉ việc dọn dẹp.
        c.out.erase(0, sent);
        close_conn(fd);
        return;
    }
    c.out.erase(0, sent);
    if (sent > 0) c.last_active_ns = now_ns();

    if (c.out.empty() && c.closing) {
        close_conn(fd);
        return;
    }
    if (c.out.size() > kMaxOutBytes) {
        // Client tiêu thụ chậm hơn tốc độ publish: cắt, đừng để nó ăn hết RAM.
        close_conn(fd);
        return;
    }
    (void)arm(fd, c);
}

void ApiServer::on_readable(int fd) {
    char buf[2048];
    for (;;) {
        auto it = conns_.find(fd);
        if (it == conns_.end()) return;
        Conn& c = it->second;

        const ssize_t n = ::recv(fd, buf, sizeof(buf), 0);
        if (n == 0) {  // peer đóng nửa ghi
            close_conn(fd);
            return;
        }
        if (n < 0) {
            if (errno == EINTR) continue;
            if (errno == EAGAIN || errno == EWOULDBLOCK) break;
            close_conn(fd);
            return;
        }
        c.last_active_ns = now_ns();

        // Không hỗ trợ pipelining, và một kết nối SSE thì mọi byte client gửi
        // thêm đều vô nghĩa -- vứt đi, tuyệt đối không phân tích lại (nếu không
        // một request thứ hai sẽ khiến ta phát lại header giữa dòng sự kiện).
        if (c.handled || c.sse) continue;

        c.in.append(buf, static_cast<size_t>(n));
        if (c.in.size() > kMaxRequestBytes) {
            const std::string body = "{\"error\":\"request too large\"}";
            queue(c, http_head("431 Request Header Fields Too Large",
                               "application/json", body.size()) + body);
            c.handled = true;
            c.closing = true;
            break;
        }
        // Chỉ phân tích khi đã thấy hết header. Dự án cũ giả định một read()
        // là đủ, nên request bị chia gói làm nó trả 400 ngẫu nhiên.
        if (c.in.find("\r\n\r\n") != std::string::npos) {
            dispatch(c);
            break;
        }
    }
    flush(fd);
}

// ---------------------------------------------------------------------------
// Định tuyến
// ---------------------------------------------------------------------------

void ApiServer::dispatch(Conn& c) {
    c.handled = true;

    // Dòng đầu: METHOD SP TARGET SP VERSION
    const size_t eol = c.in.find("\r\n");
    const std::string line = c.in.substr(0, eol == std::string::npos ? 0 : eol);
    const size_t s1 = line.find(' ');
    const size_t s2 = (s1 == std::string::npos) ? std::string::npos
                                                : line.find(' ', s1 + 1);
    std::string method, target;
    if (s1 != std::string::npos && s2 != std::string::npos) {
        method = line.substr(0, s1);
        target = line.substr(s1 + 1, s2 - s1 - 1);
    }
    const size_t q = target.find('?');
    const std::string path = (q == std::string::npos) ? target : target.substr(0, q);

    if (method != "GET") {
        const std::string body = "{\"error\":\"method not allowed\"}";
        queue(c, http_head("405 Method Not Allowed", "application/json",
                           body.size()) + body);
        c.closing = true;
        return;
    }

    // Danh sách trắng khớp CHÍNH XÁC. Không có đường nào chạm tới hệ thống tệp,
    // nên không tồn tại lớp lỗi path traversal.
    if (path == "/") {
        const std::string body(kSpatialConsoleHtml, sizeof(kSpatialConsoleHtml) - 1);
        queue(c, http_head("200 OK", "text/html; charset=utf-8", body.size()) + body);
        c.closing = true;
        return;
    }
    if (path == "/api/v1/persons") {
        const std::string body = json_persons();
        queue(c, http_head("200 OK", "application/json", body.size()) + body);
        c.closing = true;
        return;
    }
    if (path == "/api/v1/nodes") {
        const std::string body = json_nodes();
        queue(c, http_head("200 OK", "application/json", body.size()) + body);
        c.closing = true;
        return;
    }
    if (path == "/api/v1/health") {
        const std::string body = json_health();
        queue(c, http_head("200 OK", "application/json", body.size()) + body);
        c.closing = true;
        return;
    }
    if (path == "/api/v1/stream") {
        c.sse = true;      // kết nối sống tiếp, không đặt closing
        c.in.clear();
        c.in.shrink_to_fit();
        queue(c,
              "HTTP/1.1 200 OK\r\n"
              "Content-Type: text/event-stream; charset=utf-8\r\n"
              "Cache-Control: no-store\r\n"
              "Access-Control-Allow-Origin: *\r\n"
              "X-Accel-Buffering: no\r\n"
              "Connection: keep-alive\r\n\r\n"
              "retry: 2000\n\n");
        queue(c, "data: " + json_persons() + "\n\n");  // trạng thái hiện tại ngay
        return;
    }

    const std::string body = "{\"error\":\"not found\"}";
    queue(c, http_head("404 Not Found", "application/json", body.size()) + body);
    c.closing = true;
}

// ---------------------------------------------------------------------------
// Hết giờ nhàn rỗi + nhịp tim
// ---------------------------------------------------------------------------

void ApiServer::sweep(uint64_t now) {
    const bool hb = (now - last_hb_ns_) >= kHeartbeatNs;
    if (hb) last_hb_ns_ = now;

    std::vector<int> doomed;
    for (auto& kv : conns_) {
        Conn& c = kv.second;
        if (c.sse) {
            // Kết nối SSE nhàn rỗi là chuyện bình thường; thay vì hết giờ, gửi
            // comment định kỳ để phát hiện peer đã chết qua EPIPE.
            if (hb) queue(c, ": hb\n\n");
            continue;
        }
        if (now - c.last_active_ns >= kIdleTimeoutNs) doomed.push_back(kv.first);
    }
    for (int fd : doomed) close_conn(fd);

    if (hb) {
        std::vector<int> fds;
        fds.reserve(conns_.size());
        for (auto& kv : conns_) {
            if (!kv.second.out.empty()) fds.push_back(kv.first);
        }
        for (int fd : fds) flush(fd);
    }
}

void ApiServer::drain_wake() {
    uint64_t v = 0;
    for (;;) {
        const ssize_t n = ::read(wake_fd_, &v, sizeof(v));
        if (n < 0 && errno == EINTR) continue;
        break;  // EAGAIN hoặc đã đọc xong bộ đếm
    }
    if (!running_.load()) return;
    broadcast("data: " + json_persons() + "\n\n");
}

void ApiServer::broadcast(const std::string& payload) {
    std::vector<int> fds;
    fds.reserve(conns_.size());
    for (auto& kv : conns_) {
        if (kv.second.sse) {
            kv.second.out += payload;
            fds.push_back(kv.first);
        }
    }
    for (int fd : fds) flush(fd);  // flush có thể xoá phần tử -> lặp trên bản sao
}

// ---------------------------------------------------------------------------
// publish(): gọi từ luồng fusion
// ---------------------------------------------------------------------------

void ApiServer::publish(const std::vector<FusedPerson>& persons, uint64_t t_ns) {
    {
        std::lock_guard<std::mutex> lk(mu_);
        persons_ = persons;
        publish_t_ns_ = t_ns;
        publish_mono_ns_ = now_ns();
        ++publish_count_;
    }
    // Đánh thức vòng lặp: SSE phải được đẩy ngay, không đợi timeout epoll.
    if (wake_fd_ >= 0) {
        const uint64_t one = 1;
        ssize_t w;
        do { w = ::write(wake_fd_, &one, sizeof(one)); } while (w < 0 && errno == EINTR);
        if (w < 0 && errno != EAGAIN) {
            std::fprintf(stderr, "api: write eventfd: %s\n", strerror(errno));
        }
    }
}

void ApiServer::publish_node_report(const NodeReport& report) {
    if (!node_mode_valid(report.mode)) return;
    const uint64_t seen_ns = now_ns();
    std::lock_guard<std::mutex> lk(mu_);
    for (size_t i = 0; i < site_.nodes.size(); ++i) {
        if (site_.nodes[i].id != report.node_id) continue;
        node_reports_[i] = report;
        node_report_valid_[i] = true;
        node_seen_ns_[i] = seen_ns;
        return;
    }
}

// ---------------------------------------------------------------------------
// Sinh JSON
// ---------------------------------------------------------------------------

std::string ApiServer::json_persons() const {
    std::vector<FusedPerson> snap;
    uint64_t t_ns = 0;
    uint64_t mono = 0;
    {
        std::lock_guard<std::mutex> lk(mu_);
        snap = persons_;
        t_ns = publish_t_ns_;
        mono = publish_mono_ns_;
    }

    std::string j;
    j.reserve(256 + snap.size() * 220);
    j += "{\"t_ns\":" + json_int(static_cast<long long>(t_ns));
    j += ",\"age_sec\":";
    j += (mono == 0) ? "null" : json_num(ns_to_sec(now_ns() - mono));
    j += ",\"count\":" + json_int(static_cast<long long>(snap.size()));
    j += ",\"persons\":[";
    for (size_t i = 0; i < snap.size(); ++i) {
        const FusedPerson& p = snap[i];
        if (i) j += ',';
        j += "{\"id\":" + json_int(p.id);
        j += ",\"breathing_hz\":" + json_num(p.breathing_hz);
        j += ",\"breathing_bpm\":" + json_num(p.breathing_bpm);
        j += ",\"confidence\":" + json_num(p.confidence);
        j += ",\"position\":";
        // null khi băng thông không cho phép đo cự ly. Không bịa toạ độ.
        if (p.position.has_value()) {
            json_vec3(*p.position, &j);
        } else {
            j += "null";
        }
        j += ",\"position_rms\":" + json_num(p.position_rms);
        j += ",\"strongest_node\":" + json_int(static_cast<long long>(p.strongest_node));
        // Vùng thô là phép đo SNR tương đối, không phải toạ độ. Giữ cả tên
        // phương pháp trong hợp đồng để client không hiểu nhầm node_id là một
        // vị trí chính xác.
        j += ",\"zone\":";
        if (p.strongest_node != 0) {
            j += "{\"method\":\"strongest_node\",\"node_id\":";
            j += json_int(static_cast<long long>(p.strongest_node));
            j += "}";
        } else {
            j += "null";
        }
        j += ",\"contributing_nodes\":[";
        for (size_t k = 0; k < p.contributing_nodes.size(); ++k) {
            if (k) j += ',';
            j += json_int(static_cast<long long>(p.contributing_nodes[k]));
        }
        j += "]}";
    }
    j += "]}";
    return j;
}

std::string ApiServer::json_nodes() const {
    std::vector<NodeReport> reports;
    std::vector<bool> valid;
    std::vector<uint64_t> seen;
    {
        std::lock_guard<std::mutex> lk(mu_);
        reports = node_reports_;
        valid = node_report_valid_;
        seen = node_seen_ns_;
    }
    const uint64_t now = now_ns();

    std::string j;
    j.reserve(256 + site_.nodes.size() * 160);
    j += "{\"topology\":\"";
    j += topology_name(site_.topology);
    j += "\",\"room\":{\"lo\":";
    json_vec3(site_.room.lo, &j);
    j += ",\"hi\":";
    json_vec3(site_.room.hi, &j);
    j += "},\"default_chest_height\":" + json_num(site_.default_chest_height);
    j += ",\"ap\":{\"known\":";
    j += site_.ap_known ? "true" : "false";
    j += ",\"pos\":";
    json_vec3(site_.ap_pos, &j);
    j += "},\"nodes\":[";
    for (size_t i = 0; i < site_.nodes.size(); ++i) {
        const NodeSite& n = site_.nodes[i];
        if (i) j += ',';
        j += "{\"id\":" + json_int(static_cast<long long>(n.id));
        j += ",\"mac\":\"";
        json_escape(n.mac, &j);
        j += "\",\"pos\":";
        json_vec3(n.pos, &j);
        j += ",\"tx_pos\":";
        json_vec3(n.tx_pos, &j);
        const bool have = i < valid.size() && valid[i];
        const uint64_t seen_ns = i < seen.size() ? seen[i] : 0;
        j += ",\"state\":";
        if (have) {
            j += '"';
            j += report_mode_name(reports[i].mode);
            j += '"';
        } else {
            j += "null";
        }
        j += ",\"fresh\":";
        j += (seen_ns != 0 && now >= seen_ns &&
              now - seen_ns < kNodeFreshNs)
                 ? "true"
                 : "false";
        j += ",\"age_sec\":";
        j += seen_ns == 0 || now < seen_ns
                 ? "null"
                 : json_num(ns_to_sec(now - seen_ns));
        j += ",\"frame_rate_hz\":";
        j += have ? json_num(reports[i].frame_rate_hz) : "null";
        j += ",\"motion_energy\":";
        j += have ? json_num(reports[i].motion_energy) : "null";
        j += "}";
    }
    j += "]}";
    return j;
}

std::string ApiServer::json_health() const {
    const uint64_t now = now_ns();

    uint64_t mono = 0;
    uint64_t count = 0;
    size_t n_persons = 0;
    std::vector<uint64_t> seen;
    {
        std::lock_guard<std::mutex> lk(mu_);
        mono = publish_mono_ns_;
        count = publish_count_;
        n_persons = persons_.size();
        seen = node_seen_ns_;
    }

    size_t sse = 0;
    for (const auto& kv : conns_) {
        if (kv.second.sse) ++sse;
    }

    std::string j;
    j.reserve(256 + seen.size() * 90);
    j += "{\"uptime_sec\":" + json_num(ns_to_sec(now - start_ns_));
    j += ",\"last_publish_age_sec\":";
    j += (mono == 0) ? "null" : json_num(ns_to_sec(now - mono));
    j += ",\"publish_count\":" + json_int(static_cast<long long>(count));
    j += ",\"persons\":" + json_int(static_cast<long long>(n_persons));
    j += ",\"connections\":" + json_int(static_cast<long long>(conns_.size()));
    j += ",\"sse_clients\":" + json_int(static_cast<long long>(sse));
    j += ",\"nodes\":[";
    for (size_t i = 0; i < site_.nodes.size(); ++i) {
        if (i) j += ',';
        const uint64_t t = (i < seen.size()) ? seen[i] : 0;
        j += "{\"id\":" + json_int(static_cast<long long>(site_.nodes[i].id));
        j += ",\"age_sec\":";
        j += (t == 0) ? "null" : json_num(ns_to_sec(now - t));
        j += ",\"fresh\":";
        j += (t != 0 && (now - t) < kNodeFreshNs) ? "true" : "false";
        j += "}";
    }
    j += "]}";
    return j;
}

// ---------------------------------------------------------------------------
// Tiến trình con: fusion + API
//
// Fusion chạy ngay trong tiến trình này. Một luồng đọc N ống NodeReport, gọi
// Associator::update() rồi fuse(), và đẩy kết quả sang ApiServer::publish().
// Luồng chính chạy vòng lặp sự kiện của server.
//
// Lưu ý: đọc ống bằng poll() với timeout, KHÔNG chặn vô hạn -- nếu không, khi
// mọi node im lặng thì luồng này không bao giờ chạy lại fuse() để cho các mục
// tiêu cũ hết hạn, và giao diện sẽ hiển thị người ma vĩnh viễn. Đó đúng là lỗi
// của dự án cũ: persons[] không bao giờ được xoá khi node ngừng gửi.
// ---------------------------------------------------------------------------
int run_api_child(uint16_t http_port, const SiteConfig& site,
                  const std::vector<int>& report_read_fds) {
    ApiConfig cfg;
    cfg.port = http_port;
    cfg.bind_address = site.network.http_bind;
    ApiServer server(cfg, site);
    Associator assoc(site);

    std::atomic<bool> running{true};

    std::thread fusion_thread([&] {
        std::vector<pollfd> pfds;
        pfds.reserve(report_read_fds.size());
        for (int fd : report_read_fds) {
            if (fd >= 0) {
                int fl = ::fcntl(fd, F_GETFL, 0);
                if (fl >= 0) ::fcntl(fd, F_SETFL, fl | O_NONBLOCK);
            }
            pfds.push_back(pollfd{fd, POLLIN, 0});
        }

        // Mỗi ống có bộ đệm gom riêng: NodeReport có thể tới từng phần.
        std::vector<std::string> acc(pfds.size());

        while (running.load(std::memory_order_relaxed)) {
            const int rc = ::poll(pfds.data(), static_cast<nfds_t>(pfds.size()), 200);
            if (rc < 0) {
                if (errno == EINTR) continue;
                break;
            }

            for (size_t i = 0; i < pfds.size(); ++i) {
                if (pfds[i].fd < 0) continue;
                if (!(pfds[i].revents & (POLLIN | POLLHUP | POLLERR))) continue;

                char buf[4096];
                for (;;) {
                    const ssize_t n = ::read(pfds[i].fd, buf, sizeof(buf));
                    if (n > 0) {
                        acc[i].append(buf, static_cast<size_t>(n));
                        continue;
                    }
                    if (n < 0 && errno == EINTR) continue;
                    break;  // EAGAIN hoặc EOF
                }

                while (acc[i].size() >= sizeof(NodeReport)) {
                    NodeReport rep{};
                    std::memcpy(&rep, acc[i].data(), sizeof(NodeReport));
                    acc[i].erase(0, sizeof(NodeReport));
                    if (rep.version != kReportVersion) continue;
                    server.publish_node_report(rep);
                    assoc.update(rep, now_ns());
                }
            }

            // Luôn fuse mỗi vòng, kể cả khi không có dữ liệu mới: đó là cách
            // các mục tiêu cũ hết hạn thay vì đóng băng trên giao diện.
            const uint64_t t = now_ns();
            server.publish(assoc.fuse(t), t);
        }
    });

    server.start();  // chặn tới khi stop()

    running.store(false, std::memory_order_relaxed);
    if (fusion_thread.joinable()) fusion_thread.join();
    return 0;
}

}  // namespace fastc
