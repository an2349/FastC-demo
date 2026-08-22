// Định dạng node -> fusion.
//
// Đây là thay đổi kiến trúc quan trọng nhất so với dự án cũ.
//
// Dự án cũ: mỗi node tự tính ra (x, z) HOÀN CHỈNH rồi gửi đi khoảng cách phái
// sinh từ chính vị trí đó; fusion "tam giác hoá" ba con số ấy và dựng lại đúng
// vị trí đã bịa -- một phép đồng nhất rỗng. Một node không thể biết (x, z): đó
// là hai ẩn từ một phép đo.
//
// Ở đây node chỉ gửi ĐẠI LƯỢNG VÔ HƯỚNG đo được. Chỉ fusion mới sinh ra toạ độ.
#pragma once

#include <cstdint>
#include <limits>

namespace fastc {

inline constexpr int kMaxTargets = 4;

enum class NodeMode : uint8_t {
    kMotion = 0,  // có người đang di chuyển: nhịp thở không đo được
    kStill = 1,   // có người tĩnh: đã xác nhận bằng đỉnh nhịp thở
    kAbsent = 2,  // không có bằng chứng chuyển động hay nhịp thở
};

inline bool node_mode_valid(uint8_t value) {
    return value <= static_cast<uint8_t>(NodeMode::kAbsent);
}

inline const char* node_mode_name(NodeMode mode) {
    switch (mode) {
        case NodeMode::kMotion: return "moving";
        case NodeMode::kStill: return "still";
        case NodeMode::kAbsent: return "absent";
    }
    return "unknown";
}

// Giá trị báo "không đo được cự ly" (băng thông không đủ).
inline constexpr float kRangeUnavailable = std::numeric_limits<float>::infinity();

struct TargetObservation {
    // Tần số nhịp thở, Hz. Đây đồng thời là KHOÁ GHÉP giữa các node: node nào
    // cũng thấy cùng một người thở ở cùng tần số, nên bài toán liên kết dữ
    // liệu giữa các node được giải miễn phí.
    float breathing_hz = 0.0f;

    // Độ dài đường đi TX -> người -> RX, mét. Bằng 0 khi chưa đo được.
    float path_len_m = 0.0f;

    // Độ lệch chuẩn của path_len_m. kRangeUnavailable nghĩa là băng thông
    // không cho phép đo cự ly (ví dụ 20 MHz), lúc đó fusion tự chuyển sang
    // ước lượng vùng dựa trên snr_db.
    float path_sigma_m = kRangeUnavailable;

    float snr_db = 0.0f;      // độ mạnh của đỉnh nhịp thở so với nền
    float confidence = 0.0f;  // [0, 1]
};

#pragma pack(push, 1)
struct NodeReport {
    uint8_t node_id;
    uint8_t mode;      // NodeMode: moving / still / absent
    uint8_t n_targets;
    uint8_t version;

    uint32_t seq;
    uint64_t t_capture_ns;  // đồng hồ THẬT; dự án cũ hoàn toàn không đo thời gian

    float frame_rate_hz;  // tốc độ gói ĐO ĐƯỢC, không phải giả định
    float motion_energy;  // dùng ở chế độ kMotion

    // Máy phát của TOÀN BỘ quan sát trong báo cáo này. Một tiến trình node giữ
    // trạng thái DSP riêng cho từng TX và phát một NodeReport cho mỗi luồng.
    // Nếu làm mất trường này, topology mesh/colocated sẽ gán sai ellipsoid.
    uint8_t tx_mac[6];
    uint8_t reserved[2];

    TargetObservation targets[kMaxTargets];
};
#pragma pack(pop)

inline constexpr uint8_t kReportVersion = 2;

}  // namespace fastc
