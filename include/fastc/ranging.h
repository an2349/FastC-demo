// Đo cự ly trong miền trễ: từ CSI phức -> độ dài đường đi TX -> người -> RX.
//
// VÌ SAO ĐO ĐƯỢC
// --------------
// Chuyển động lồng ngực chỉ điều chế MỘT thành phần đa đường: đúng thành phần
// phản xạ từ người. Tường, bàn ghế, sàn không thở. Nên nếu tách lấy phần của
// CSI biến thiên ở đúng tần số nhịp thở f_b, ta đã tách được riêng đường phản
// xạ của người, sạch mọi tán xạ tĩnh.
//
// Pha của thành phần đó quay tuyến tính theo trục sóng mang với độ dốc bằng
// trễ của chính đường đó, nên IFFT dọc trục sóng mang cho ra hồ sơ trễ, và
// trễ nhân c cho ra L = |TX->người| + |người->RX| -- đúng đại lượng mà Link
// của tầng fusion cần.
//
// Node vẫn KHÔNG sinh ra toạ độ: ở đây chỉ có một số vô hướng L kèm sigma.
//
// BỘ NHỚ
// ------
// Không lưu lịch sử phức đầy đủ (4096 sóng mang x 3000 khung = 196 MB). Thay
// vào đó giữ một DÀN tích luỹ: với mỗi tần số ứng viên trên lưới [f_lo, f_hi]
// giữ một tích luỹ phức CHO MỖI SÓNG MANG, cập nhật tăng dần theo từng khung.
// 36 bin x 4096 sóng mang x 16 byte = 2.4 MB, không phụ thuộc độ dài cửa sổ.
//
// LỆCH ĐỒNG HỒ (STO)
// ------------------
// Trễ tuyệt đối luôn cộng thêm một lượng lệch đồng hồ TX/RX không biết được.
// Đại lượng bền vững là HIỆU giữa đường phản xạ của người và đường truyền
// thẳng (LoS), vì lượng lệch đó triệt tiêu. Đường LoS là đường TĨNH nên nó
// nằm ở hồ sơ trễ của kênh TĨNH (trung bình chạy của H), không nằm ở hồ sơ
// động. Ranger dựng cả hai hồ sơ từ cùng một khối dữ liệu, nên chúng mang
// đúng cùng một lượng lệch đồng hồ và phép trừ khử sạch nó.
#pragma once

#include <complex>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace fastc {

// Tốc độ ánh sáng trong chân không, m/s.
inline constexpr double kSpeedOfLight = 299792458.0;

struct RangingConfig {
    // Hai cổng vật lý khác nhau, không được nhập làm một:
    //   - HT40 có c/B ~= 7,5 m: đủ kiểm chứng đỉnh LoS/phản xạ và khử STO;
    //   - chỉ băng thông có c/B <= 3 m mới được cấp cự ly cho fusion.
    double max_diagnostic_resolution_m = 8.0;
    double max_localization_resolution_m = 3.0;

    // Lưới tần số ứng viên của dàn tích luỹ.
    int n_freq_bins = 36;   // 0.15..0.50 Hz, bước 0.01 Hz
    double f_lo = 0.15;
    double f_hi = 0.50;

    // Hằng số thời gian của bộ quên mũ, giây. Nên đặt bằng
    // NodeConfig::breathing_window_sec.
    double window_sec = 60.0;

    // Thời lượng tối thiểu đã nạp trước khi kết quả được coi là tin được.
    double min_dwell_sec = 20.0;

    // Hệ số đệm 0 dọc trục sóng mang trước IFFT. Đệm 0 không thêm độ phân giải
    // (vẫn là c/B) mà chỉ nội suy hồ sơ trễ, giúp nội suy parabol bám sát hơn.
    int pad_factor = 4;

    // Ngưỡng tương đối để nhận một đỉnh trong hồ sơ TĨNH là đường LoS.
    double los_rel_threshold = 0.30;

    // Đỉnh trễ yếu hơn mức này thì không báo cự ly.
    double min_peak_snr_db = 6.0;
};

struct RangeEstimate {
    // Vị trí hai đỉnh trên trục trễ biểu kiến. Cả hai cùng mang một lệch STO,
    // nên hiệu của chúng mới là đại lượng bền vững.
    double los_peak_m = 0.0;
    double reflection_peak_m = 0.0;
    double excess_path_m = 0.0;  // reflection_peak_m - los_peak_m

    // L = |TX->người| + |người->RX| sau khi lấy known_los_len_m làm mốc.
    // Khi không tìm được LoS, đây chỉ là trễ tuyệt đối và sigma bị nới rộng.
    double path_len_m = 0.0;
    double sigma_m = 0.0;
    double snr_db = 0.0;         // SNR đỉnh phản xạ trong hồ sơ trễ động
    double resolution_m = 0.0;   // c/B, không phải bước lưới sau zero padding

    bool valid = false;          // có chẩn đoán đỉnh hợp lệ
    bool los_referenced = false;
    bool usable_for_localization = false;
};

class Ranger {
public:
    explicit Ranger(const RangingConfig& cfg);

    // Khai báo kênh. n_subcarriers/bandwidth_mhz lấy từ CsiHeader.
    // known_los_len_m là độ dài hình học |TX - RX| do người gọi biết từ sơ đồ
    // lắp đặt; <= 0 nghĩa là không biết, khi đó Ranger lùi về trễ tuyệt đối và
    // nới sigma. Gọi lại với n_subcarriers khác sẽ xoá dàn tích luỹ.
    void configure(uint16_t n_subcarriers, uint16_t bandwidth_mhz, double known_los_len_m);

    // Nạp một khung CSI PHỨC (không phải biên độ). H.size() phải khớp với
    // n_subcarriers đã khai báo, nếu không khung bị bỏ qua.
    void push_frame(double t_sec, const std::vector<std::complex<double>>& H);

    // Ước lượng cự ly của người thở ở tần số breathing_hz.
    RangeEstimate estimate(double breathing_hz) const;

    // Xoá dàn tích luỹ, giữ nguyên cấu hình kênh.
    void reset();

    bool configured() const { return n_sub_ != 0; }
    bool diagnostic_available() const { return diagnostic_ok_; }
    bool localization_available() const { return localization_ok_; }
    // Tên cũ giữ tương thích, nhưng nghĩa chính xác là đủ cho fusion.
    bool bandwidth_sufficient() const { return localization_available(); }
    // Ô phân giải trễ c/B, mét. 0 nếu chưa khai báo băng thông.
    double delay_resolution_m() const;
    size_t frames() const { return n_frames_; }
    double dwell_sec() const { return have_last_ ? (last_t_ - t_first_) : 0.0; }

private:
    // Hồ sơ trễ |IFFT_k(X)| sau cửa sổ Hann dọc trục sóng mang. Trả về n_pad_
    // giá trị biên độ, ô cách nhau delay_bin_m().
    std::vector<double> delay_profile(const std::vector<std::complex<double>>& X) const;
    double delay_bin_m() const;

    RangingConfig cfg_;

    std::vector<double> bin_hz_;                  // n_bins_ tần số ứng viên
    std::vector<std::complex<double>> acc_;       // n_bins_ * n_sub_, hàng-chính theo bin
    std::vector<std::complex<double>> dc_;        // n_sub_, kênh tĩnh (trung bình chạy)
    std::vector<std::complex<double>> dyn_;       // n_sub_, bộ đệm tạm mỗi khung

    size_t n_sub_ = 0;
    size_t n_bins_ = 0;
    size_t n_pad_ = 0;

    double bw_hz_ = 0.0;
    double sub_spacing_hz_ = 0.0;
    double los_len_m_ = 0.0;
    bool diagnostic_ok_ = false;
    bool localization_ok_ = false;

    double last_t_ = 0.0;
    double t_first_ = 0.0;
    bool have_last_ = false;
    size_t n_frames_ = 0;
};

}  // namespace fastc
