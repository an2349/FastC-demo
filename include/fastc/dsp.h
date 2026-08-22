// Khối xử lý tín hiệu dùng chung.
//
// Nguyên tắc nền (rút ra từ các lỗi của dự án cũ):
//   1. Không bao giờ dùng pha thô. Pha CSI trên chip thương mại bị hỏng bởi
//      CFO/STO rút thăm lại mỗi gói. Dự án cũ unwrap theo TRỤC THỜI GIAN và
//      tạo ra bước đi ngẫu nhiên không chặn, khiến phòng trống bị chốt vĩnh
//      viễn ở trạng thái "có người". Làm sạch đúng cách là unwrap theo TRỤC
//      SÓNG MANG trong từng gói rồi trừ đi phần tuyến tính.
//   2. Mọi biến đổi tần số phải theo trục thời gian, ở tốc độ gói ĐO ĐƯỢC.
//   3. Đặc trưng phải không phụ thuộc thang đo.
#pragma once

#include <complex>
#include <cstddef>
#include <span>
#include <vector>

namespace fastc::dsp {

// ---------------------------------------------------------------------------
// Làm sạch
// ---------------------------------------------------------------------------

// Lọc Hampel: thay giá trị ngoại lai bằng trung vị cửa sổ trượt.
// Loại xung nhiễu do AGC nhảy. window_half là bán kính cửa sổ.
void hampel(std::span<double> x, int window_half = 3, double n_sigma = 3.0);

// Khử trung bình tại chỗ.
void remove_mean(std::span<double> x);

// Cửa sổ Hann tuần hoàn, nhân tại chỗ.
void apply_hann(std::span<double> x);

// Unwrap pha dọc TRỤC SÓNG MANG (đúng trục, khác dự án cũ) rồi khớp bình
// phương tối thiểu phi = a*k + b và trừ đi. Khử chính xác STO và CFO dư.
// Lưu ý: phép này cũng khử luôn trễ lan truyền tuyệt đối, nên nó dùng cho
// phân tích biên độ/ổn định chứ không dùng cho đo cự ly.
void sanitize_phase_across_subcarriers(std::span<double> phase);

// ---------------------------------------------------------------------------
// Biến đổi
// ---------------------------------------------------------------------------

// FFT cơ số 2 tại chỗ. n phải là luỹ thừa của 2.
void fft(std::vector<std::complex<double>>& a, bool inverse = false);

// Biên độ phổ một phía của tín hiệu thực. Trả về n/2+1 giá trị.
// Tự đệm 0 lên luỹ thừa 2 gần nhất.
std::vector<double> magnitude_spectrum(std::span<const double> x);

// ---------------------------------------------------------------------------
// Gộp sóng mang
// ---------------------------------------------------------------------------

// Thành phần chính thứ nhất qua các sóng mang, tính bằng lặp luỹ thừa trên ma
// trận hiệp phương sai. Đầu vào là ma trận [n_sub][n_frame] đã khử trung bình.
// Gộp bằng PCA thay vì trung bình cộng cho thêm khoảng 10*log10(n_sub) dB SNR.
std::vector<double> principal_component(const std::vector<std::vector<double>>& rows,
                                        int n_iter = 60);

// ---------------------------------------------------------------------------
// Dò đỉnh
// ---------------------------------------------------------------------------

struct SpectralPeak {
    double freq_hz = 0.0;
    double magnitude = 0.0;
    double snr_db = 0.0;
};

// Dò cực trị cục bộ trong [f_lo, f_hi], các đỉnh cách nhau ít nhất một búp
// chính Hann (2/T). Tách đúng khoảng cách này là bắt buộc: nếu không, các bin
// trong cùng một búp bị đếm thành nhiều đỉnh và kết quả thành rác.
// Có nội suy parabol để đạt độ chính xác dưới mức bin.
std::vector<SpectralPeak> find_peaks(std::span<const double> spectrum,
                                     double bin_hz,
                                     double window_sec,
                                     double f_lo,
                                     double f_hi,
                                     double rel_threshold = 0.30,
                                     int max_peaks = 4);

// Năng lượng phổ trong một dải tần, chuẩn hoá theo tổng năng lượng.
// Không phụ thuộc thang đo nên dùng được làm chỉ báo chuyển động.
double band_energy_ratio(std::span<const double> spectrum,
                         double bin_hz,
                         double f_lo,
                         double f_hi);

}  // namespace fastc::dsp
