// Hợp nhất: nhiều NodeReport -> vị trí người.
//
// Chỉ NƠI NÀY mới sinh ra toạ độ.
#pragma once

#include <cstdint>
#include <array>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "fastc/geometry.h"
#include "fastc/mac.h"
#include "fastc/observation.h"

namespace fastc {

// ---------------------------------------------------------------------------
// Bộ giải vị trí
// ---------------------------------------------------------------------------

struct SolveResult {
    Vec3 position;
    double residual_rms = 0.0;  // phần dư RMS, mét -- dùng để loại nghiệm xấu
    int iterations = 0;
    bool converged = false;
    bool mirror_rejected = false;  // đã loại được nghiệm gương hay chưa
};

// Giải vị trí từ danh sách liên kết bằng Gauss-Newton có giảm chấn
// (Levenberg-Marquardt).
//
// Một hàm duy nhất cho MỌI topology, vì cả ba chế độ phần cứng đều quy về cùng
// phương trình L = |TX-P| + |P-RX|. Mặt cầu chỉ là trường hợp riêng khi
// tx == rx. Không cần trilaterate()/bilaterate() riêng như dự án cũ.
//
// Ba liên kết trong không gian 3D luôn cho HAI nghiệm đối xứng gương qua mặt
// phẳng chứa các tiêu điểm. Hàm này thử cả hai điểm khởi tạo (trên và dưới mặt
// phẳng node) và dùng room để loại nghiệm ảo -- đó là lý do quy tắc lắp đặt
// yêu cầu node cao hơn (trần + chiều cao ngực)/2.
std::optional<SolveResult> solve_position(const std::vector<Link>& links,
                                          const RoomBounds& room,
                                          Vec3 init_guess,
                                          int max_iter = 60);

// Khi chỉ có 2 liên kết, bài toán thiếu ràng buộc trong 3D. Cố định chiều cao
// rồi giải trong mặt phẳng ngang.
std::optional<SolveResult> solve_position_2d(const std::vector<Link>& links,
                                             const RoomBounds& room,
                                             double fixed_height,
                                             Vec3 init_guess,
                                             int max_iter = 60);

// ---------------------------------------------------------------------------
// Cấu hình hiện trường
// ---------------------------------------------------------------------------

enum class Topology {
    kSharedAp,    // một AP phát, các node thu -> ellipsoid tiêu điểm (AP, node)
    kColocatedTx, // mỗi node có TX sát bên   -> gần như mặt cầu
    kMesh,        // node phát/thu lẫn nhau   -> ellipsoid tiêu điểm cặp node
};

struct NodeSite {
    uint8_t id = 0;
    Vec3 pos;
    Vec3 tx_pos;  // dùng ở chế độ kColocatedTx
    std::string mac;
    std::string tx_mac;  // TX sát node ở colocated; mặc định dùng mac
};

struct SelfSurveyMeasurements {
    // Phép đo tuyệt đối do FTM/ToF cung cấp lúc khởi động, theo ID node:
    // [d(1,2), d(1,3), d(2,3)] và [d(AP,1), d(AP,2), d(AP,3)].
    // Không được điền bằng khoảng cách suy ngược từ nodes.pos.
    std::vector<double> node_los_m;
    std::vector<double> ap_los_m;
};

// Chính sách mạng của phương án bảo mật A trong kehoach.md: dữ liệu CSI
// không mã hoá/xác thực, nên phải thu hẹp bề mặt mạng bằng địa chỉ bind,
// danh sách nguồn IPv4/CIDR và trần datagram theo từng địa chỉ nguồn.
struct NetworkPolicy {
    std::string udp_bind = "127.0.0.1";
    std::string http_bind = "127.0.0.1";
    std::vector<std::string> allowed_udp_sources{"127.0.0.1/32"};
    double max_udp_datagrams_per_sec = 10000.0;
};

struct SiteConfig {
    RoomBounds room;
    Topology topology = Topology::kSharedAp;
    std::vector<NodeSite> nodes;
    Vec3 ap_pos;
    std::string ap_mac;
    bool ap_known = false;
    double default_chest_height = 1.2;
    bool self_survey = false;
    double self_survey_threshold_m = 0.3;
    SelfSurveyMeasurements startup_survey;
    NetworkPolicy network;

    // Dựng danh sách liên kết cho topology hiện tại, gán path_len từ quan sát.
    std::vector<Link> build_links(const std::vector<const TargetObservation*>& obs,
                                  const std::vector<uint8_t>& node_ids,
                                  const std::vector<MacAddress>& tx_macs) const;
};

// Dựng tam giác ba node từ d12,d13,d23, giữ chiều cao đo tay.
std::vector<Vec3> self_survey_from_los(const std::vector<double>& d12_d13_d23,
                                       const std::vector<double>& heights,
                                       std::string* err = nullptr);

// Sai lệch cạnh lớn nhất giữa hình học khai báo và phép đo.
double verify_geometry(const std::vector<Vec3>& declared,
                       const std::vector<double>& measured_d12_d13_d23);

// Áp phép đo khởi động vào hình học chạy. Khi self_survey=true, thiếu phép đo
// node là lỗi cấu hình thay vì âm thầm dùng toạ độ chưa được kiểm chứng.
bool apply_self_survey(SiteConfig* site,
                       const SelfSurveyMeasurements& measurements,
                       std::string* err = nullptr);

// Đọc cấu hình TOML tối giản. Trả về nullopt nếu hỏng.
std::optional<SiteConfig> load_site_config(const std::string& path,
                                           std::string* err = nullptr);

// ---------------------------------------------------------------------------
// Ghép mục tiêu giữa các node
// ---------------------------------------------------------------------------

// Người đã hợp nhất từ nhiều node.
struct FusedPerson {
    int id = 0;
    double breathing_hz = 0.0;
    double breathing_bpm = 0.0;
    std::optional<Vec3> position;  // chỉ có khi băng thông cho phép đo cự ly
    double position_rms = 0.0;
    std::vector<uint8_t> contributing_nodes;
    double confidence = 0.0;
    uint64_t observation_t_ns = 0;
    // Ước lượng vùng khi chưa đo được cự ly: node nghe rõ nhất.
    uint8_t strongest_node = 0;
};

struct TrackerConfig {
    double acceleration_sigma_mps2 = 1.5;
    double measurement_sigma_floor_m = 0.20;
    double mahalanobis_gate_sq = 9.21;  // chi-square 2D, 99%
    double breathing_gate_hz = 0.04;
    double coast_sec = 2.0;
    double stale_sec = 10.0;
};

// Theo dõi [x,z,vx,vz] bằng Kalman hiệp phương sai 4x4 đầy đủ. Liên kết toàn
// cục dùng Hungarian với chi phí Mahalanobis và nhịp thở làm tín hiệu phụ.
class MultiTargetTracker {
public:
    explicit MultiTargetTracker(const TrackerConfig& cfg = {});
    ~MultiTargetTracker();
    MultiTargetTracker(MultiTargetTracker&&) noexcept;
    MultiTargetTracker& operator=(MultiTargetTracker&&) noexcept;
    MultiTargetTracker(const MultiTargetTracker&) = delete;
    MultiTargetTracker& operator=(const MultiTargetTracker&) = delete;

    std::vector<FusedPerson> update(
        const std::vector<FusedPerson>& detections, uint64_t now_ns);
    void reset();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

// Ghép các quan sát theo TẦN SỐ NHỊP THỞ. Đây là khoá định danh tự nhiên: mọi
// node đều thấy cùng một người thở ở cùng tần số. Dự án cũ ghép theo chỉ số
// mảng, tức là ghép bừa.
class Associator {
public:
    explicit Associator(const SiteConfig& site);
    ~Associator();

    void update(const NodeReport& report, uint64_t now_ns);
    std::vector<FusedPerson> fuse(uint64_t now_ns);

    // Dung sai ghép: hai đỉnh coi là cùng người nếu lệch dưới ngưỡng này.
    double match_tolerance_hz = 0.02;  // ~1.2 bpm
    uint64_t stale_ns = 5ull * 1000000000ull;

private:
    SiteConfig site_;
    struct Slot {
        NodeReport report{};
        uint64_t t_ns = 0;
        bool valid = false;
    };
    // Một slot cho mỗi (RX node, TX MAC). Mesh có nhiều luồng TX đi vào cùng
    // một node; ghi đè theo node_id sẽ làm mất phần lớn liên kết.
    std::vector<Slot> slots_;
    std::unique_ptr<MultiTargetTracker> tracker_;
};

}  // namespace fastc
