// Bộ xử lý một node: CSI thô -> NodeReport.
//
// Node KHÔNG BAO GIỜ sinh ra toạ độ. Nó chỉ xuất đại lượng vô hướng đo được.
#pragma once

#include <complex>
#include <cstdint>
#include <deque>
#include <vector>

#include "fastc/dsp.h"
#include "fastc/observation.h"
#include "fastc/ranging.h"
#include "fastc/wire.h"

namespace fastc {

struct NodeConfig {
    uint8_t node_id = 1;

    // Cửa sổ nhịp thở. 60 s là điểm cân bằng: đủ để tách hai người lệch 2 bpm
    // (giới hạn Rayleigh cần T >= 2/df) mà vẫn phản hồi trong thời gian chấp
    // nhận được.
    double breathing_window_sec = 60.0;
    // FFT/PCA trên cửa sổ dài chỉ cần cập nhật mỗi 5–10 s. Motion vẫn được
    // chấm theo báo cáo nhanh; không đốt lại FFT 4096x3000 mỗi giây.
    double breathing_update_sec = 5.0;
    double motion_window_sec = 2.0;

    // Băng tần quan tâm.
    double breathing_lo_hz = 0.15;  // 9 bpm
    double breathing_hi_hz = 0.50;  // 30 bpm
    double motion_lo_hz = 0.5;
    double motion_hi_hz = 5.0;

    // Ngưỡng chuyển chế độ: tỉ lệ năng lượng băng chuyển động.
    double motion_threshold = 0.35;

    // Ngưỡng hiện diện áp lên nền đã học.
    double presence_factor = 3.0;
    double motion_energy_floor = 1e-5;
    double min_presence_confidence = 0.75;
    // Tỉ phần năng lượng toàn ma trận được thành phần PCA thứ nhất giải thích.
    // Một đỉnh phổ cao trong một chuỗi nhiễu đơn lẻ chưa đủ là người; chuyển
    // động lồng ngực phải là thành phần kết hợp qua nhiều sóng mang.
    // CSI đa đường thật/tổng hợp phân tán năng lượng qua nhiều thành phần;
    // capture end-to-end đo được coherence ~0,06. SNR/confidence phía sau vẫn
    // là cổng quyết định, nên ngưỡng này chỉ loại trace hoàn toàn vô cấu trúc.
    double min_breathing_coherence = 0.04;

    // Debounce tính theo dấu thời gian thiết bị, không theo số báo cáo/khung.
    double motion_enter_sec = 0.4;
    double still_enter_sec = 1.0;
    double absent_enter_sec = 3.0;

    // Nền chỉ học trong trạng thái vắng đã xác nhận. Hằng số thời gian điều
    // khiển EMA; min_empty_sec buộc phải quan sát phòng trống liên tục trước
    // khi dùng nền làm ngưỡng.
    double baseline_time_constant_sec = 60.0;
    double baseline_min_empty_sec = 10.0;

    // Số khung tối thiểu trước khi báo kết quả nhịp thở.
    int min_frames_for_breathing = 256;

    // Đo cự ly miền trễ. Chỉ chạy khi người gọi nạp CSI PHỨC (xem overload
    // push_frame có tham số iq) VÀ đã gọi set_channel().
    //
    // LƯU Ý: ranging.window_sec / f_lo / f_hi nên khớp với breathing_window_sec
    // / breathing_lo_hz / breathing_hi_hz ở trên. Mặc định của hai bên đã trùng
    // nhau (60 s, 0.15..0.50 Hz); nếu đổi một bên thì phải đổi cả bên kia, ở
    // đây không có phép đồng bộ ngầm nào cả.
    RangingConfig ranging;
    bool enable_ranging = true;
};

// Đo tốc độ khung thật từ dấu thời gian. Dự án cũ không hề đo thời gian và
// giả định nhịp cố định ở nhiều chỗ mâu thuẫn nhau (10 Hz ở Kalman, 50 Hz ở
// nơi khác), khiến mọi hằng số thời gian sai tới 5 lần.
class RateEstimator {
public:
    void add(uint64_t t_ns);
    double rate_hz() const { return rate_hz_; }
    bool ready() const { return count_ >= 16; }
    void reset();

private:
    uint64_t last_ns_ = 0;
    double mean_dt_ns_ = 0.0;
    uint64_t count_ = 0;
    double rate_hz_ = 0.0;
};

class NodeProcessor {
public:
    explicit NodeProcessor(const NodeConfig& cfg);

    // Nạp một khung CSI đã phân tích. amps là biên độ mỗi sóng mang.
    // Đường này KHÔNG đo cự ly: biên độ không mang trễ. Mọi mục tiêu báo ra sẽ
    // giữ path_sigma_m = kRangeUnavailable.
    void push_frame(uint64_t t_ns, const std::vector<double>& amps);

    // Như trên nhưng kèm CSI PHỨC, bật thêm đo cự ly miền trễ. iq[k] là hệ số
    // kênh phức của sóng mang k. Phải gọi set_channel() trước, nếu không phần
    // đo cự ly im lặng bỏ qua (và mục tiêu vẫn báo kRangeUnavailable).
    void push_frame(uint64_t t_ns, const std::vector<double>& amps,
                    const std::vector<std::complex<double>>& iq);

    // Khai báo kênh cho tầng đo cự ly. n_subcarriers/bandwidth_mhz lấy từ
    // CsiHeader; known_los_len_m là |TX - RX| hình học đã biết từ sơ đồ lắp
    // đặt, dùng để khử lệch đồng hồ. <= 0 nghĩa là không biết.
    void set_channel(uint16_t n_subcarriers, uint16_t bandwidth_mhz, double known_los_len_m);

    // Sinh báo cáo từ trạng thái hiện tại. Trả về false nếu chưa đủ dữ liệu.
    bool make_report(NodeReport* out);

    double frame_rate_hz() const { return rate_.rate_hz(); }
    size_t frames_buffered() const { return history_.empty() ? 0 : history_[0].size(); }
    NodeMode mode() const { return mode_; }
    double motion_ratio() const { return motion_ratio_; }
    double motion_energy() const { return motion_energy_; }
    double breathing_coherence() const { return breathing_coherence_; }
    bool baseline_valid() const { return baseline_valid_; }
    double baseline_motion_energy() const { return baseline_motion_; }
    uint64_t breathing_evaluations() const { return breathing_evaluations_; }

    // Băng thông đã khai báo có đủ để phân giải cự ly không.
    bool ranging_available() const {
        return cfg_.enable_ranging && ranger_.configured() && ranger_.bandwidth_sufficient();
    }
    const Ranger& ranger() const { return ranger_; }

private:
    void update_motion_metrics();
    void debounce_mode(NodeMode raw_mode);
    void learn_empty_baseline(bool confirmed_empty);
    std::vector<TargetObservation> detect_breathing();

    NodeConfig cfg_;
    RateEstimator rate_;
    Ranger ranger_;

    // Chỉ giữ biên độ float32: 4096 * 3000 ~= 49,2 MB. Không lưu pha thô hay
    // bản sao cấu trúc sóng mang; DSP đổi sang double khi dựng cửa sổ tính.
    std::vector<std::deque<float>> history_;
    size_t n_sub_ = 0;
    size_t max_frames_ = 0;

    uint64_t last_t_ns_ = 0;
    uint32_t seq_ = 0;

    NodeMode mode_ = NodeMode::kAbsent;
    NodeMode candidate_mode_ = NodeMode::kAbsent;
    uint64_t candidate_since_ns_ = 0;
    bool mode_initialized_ = false;
    double motion_ratio_ = 0.0;
    double motion_energy_ = 0.0;
    double breathing_coherence_ = 0.0;
    std::vector<TargetObservation> cached_breathing_targets_;
    uint64_t last_breathing_eval_ns_ = 0;
    uint64_t breathing_evaluations_ = 0;

    // Nền học được, dùng cho quyết định hiện diện.
    double baseline_motion_ = 0.0;
    bool baseline_valid_ = false;
    uint64_t baseline_last_ns_ = 0;
    double baseline_empty_sec_ = 0.0;
};

}  // namespace fastc
