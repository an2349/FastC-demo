// Cài đặt đo cự ly miền trễ.
//
// Xem ranging.h cho phần vật lý. Ghi chú hiện thực:
//
// CỬA SỔ TRƯỢT BẰNG QUÊN MŨ (chọn có chủ ý)
// -----------------------------------------
// Hai cách khả dĩ để dàn tích luỹ chỉ phản ánh khoảng breathing_window_sec gần
// nhất: (a) giữ vòng đệm phức đã giảm mẫu rồi tính lại định kỳ, (b) nhân hệ số
// quên mũ mỗi khung. Ở đây chọn (b) vì:
//   - bộ nhớ đúng bằng dàn tích luỹ, không phụ thuộc độ dài cửa sổ; cách (a)
//     ở 4096 sóng mang / 4 Hz / 60 s vẫn tốn 15.7 MB và phải giữ lịch sử;
//   - chi phí mỗi khung là hằng số và trải đều, không có cú giật khi "tính
//     lại định kỳ";
//   - quan trọng nhất: hệ số quên là một bộ lọc TUYẾN TÍNH THEO TRỤC THỜI
//     GIAN và được áp GIỐNG HỆT NHAU cho mọi sóng mang, nên nó không thể làm
//     lệch độ dốc pha dọc trục sóng mang -- tức là không thể làm sai trễ. Nó
//     chỉ ảnh hưởng tới biên độ (do đó tới SNR), điều đã được tính vào sigma.
// Cửa sổ mũ có băng thông tương đương 1/(2*tau) thay vì búp Hann; đổi lại nó
// không cần biết trước độ dài dữ liệu.
//
// KHỬ MỘT CHIỀU TRƯỚC KHI TÍCH LUỸ
// --------------------------------
// Tán xạ tĩnh mạnh hơn phản xạ từ người tới vài chục dB. Rò phổ từ vạch một
// chiều sang bin nhịp thở của cửa sổ mũ chỉ khoảng -39 dB, chưa chắc đủ. Nên
// trước khi tích luỹ ta trừ đi một trung bình phức chạy (cũng theo cùng hằng
// số thời gian). Đây là bộ lọc thông cao có cùng hệ số cho MỌI sóng mang, nên
// lại một lần nữa không làm lệch trễ.
// Trung bình phức chạy này chính là ước lượng KÊNH TĨNH, và ta dùng lại nó để
// tìm đỉnh LoS.

#include "fastc/ranging.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

#include "fastc/dsp.h"

namespace fastc {
namespace {

constexpr double kPi = 3.14159265358979323846;

// Sàn chống chia 0 / log(0).
constexpr double kTiny = 1e-300;

// Khoảng trống lớn hơn mức này là đứt liên kết, không phải một khung: phải
// khởi động lại tích luỹ thay vì để một bước nhảy pha khổng lồ đi vào dàn.
constexpr double kMaxGapSec = 10.0;

// Số khung tối thiểu, độc lập với min_dwell_sec (chặn trường hợp vài khung
// nhưng dấu thời gian trải rất rộng).
constexpr size_t kMinFrames = 64;

// Kích thước IFFT tối đa dọc trục sóng mang.
constexpr size_t kMaxPad = 65536;

// SNR quy chiếu khi nới sigma theo chất lượng đỉnh, tuyến tính (10 dB).
constexpr double kSnrRefLinear = 10.0;

// Nới sigma khi không tìm được LoS: trễ tuyệt đối còn nguyên lệch đồng hồ.
constexpr double kNoLosSigmaFactor = 3.0;

size_t next_pow2(size_t v) {
    size_t p = 2;
    while (p < v && p < kMaxPad) p <<= 1;
    return p;
}

// Nội suy parabol quanh ô cực đại. Trả về độ lệch trong [-0.5, 0.5].
double parabolic_delta(const std::vector<double>& y, size_t i) {
    if (i == 0 || i + 1 >= y.size()) return 0.0;
    const double a = y[i - 1];
    const double b = y[i];
    const double c = y[i + 1];
    const double den = a - 2.0 * b + c;
    if (!(std::fabs(den) > kTiny)) return 0.0;
    const double d = 0.5 * (a - c) / den;
    if (!std::isfinite(d)) return 0.0;
    return std::clamp(d, -0.5, 0.5);
}

double median_of(std::vector<double> v) {
    if (v.empty()) return 0.0;
    const size_t mid = v.size() / 2;
    std::nth_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(mid), v.end());
    return v[mid];
}

}  // namespace

Ranger::Ranger(const RangingConfig& cfg) : cfg_(cfg) {
    // Chuẩn hoá cấu hình một lần ở đây để phần còn lại không phải phòng thủ.
    if (cfg_.n_freq_bins < 2) cfg_.n_freq_bins = 2;
    if (!(cfg_.f_hi > cfg_.f_lo)) cfg_.f_hi = cfg_.f_lo + 0.01;
    if (!(cfg_.window_sec > 0.0)) cfg_.window_sec = 60.0;
    if (cfg_.pad_factor < 1) cfg_.pad_factor = 1;
    if (!(cfg_.max_diagnostic_resolution_m > 0.0))
        cfg_.max_diagnostic_resolution_m = 8.0;
    if (!(cfg_.max_localization_resolution_m > 0.0))
        cfg_.max_localization_resolution_m = 3.0;
}

double Ranger::delay_resolution_m() const {
    return (bw_hz_ > 0.0) ? (kSpeedOfLight / bw_hz_) : 0.0;
}

double Ranger::delay_bin_m() const {
    if (n_pad_ == 0 || !(sub_spacing_hz_ > 0.0)) return 0.0;
    return kSpeedOfLight / (static_cast<double>(n_pad_) * sub_spacing_hz_);
}

void Ranger::configure(uint16_t n_subcarriers, uint16_t bandwidth_mhz, double known_los_len_m) {
    los_len_m_ = std::isfinite(known_los_len_m) ? known_los_len_m : 0.0;

    const size_t n_sub = static_cast<size_t>(n_subcarriers);
    const double bw_hz = static_cast<double>(bandwidth_mhz) * 1e6;

    const bool geometry_changed = (n_sub != n_sub_) || (bw_hz != bw_hz_);
    bw_hz_ = bw_hz;
    // Khoảng cách sóng mang suy từ băng thông và số sóng mang, không cứng hoá.
    sub_spacing_hz_ = (n_sub > 0) ? (bw_hz / static_cast<double>(n_sub)) : 0.0;

    const double resolution =
        (bw_hz_ > 0.0) ? (kSpeedOfLight / bw_hz_)
                       : std::numeric_limits<double>::infinity();
    diagnostic_ok_ = resolution <= cfg_.max_diagnostic_resolution_m;
    localization_ok_ = resolution <= cfg_.max_localization_resolution_m;

    if (!geometry_changed) return;

    n_sub_ = n_sub;
    n_bins_ = static_cast<size_t>(cfg_.n_freq_bins);
    n_pad_ = (n_sub_ > 0) ? next_pow2(n_sub_ * static_cast<size_t>(cfg_.pad_factor)) : 0;

    bin_hz_.assign(n_bins_, 0.0);
    const double step = (cfg_.f_hi - cfg_.f_lo) / static_cast<double>(n_bins_ - 1);
    for (size_t b = 0; b < n_bins_; ++b) {
        bin_hz_[b] = cfg_.f_lo + static_cast<double>(b) * step;
    }

    acc_.assign(n_bins_ * n_sub_, std::complex<double>(0.0, 0.0));
    dc_.assign(n_sub_, std::complex<double>(0.0, 0.0));
    dyn_.assign(n_sub_, std::complex<double>(0.0, 0.0));
    reset();
}

void Ranger::reset() {
    std::fill(acc_.begin(), acc_.end(), std::complex<double>(0.0, 0.0));
    std::fill(dc_.begin(), dc_.end(), std::complex<double>(0.0, 0.0));
    last_t_ = 0.0;
    t_first_ = 0.0;
    have_last_ = false;
    n_frames_ = 0;
}

void Ranger::push_frame(double t_sec, const std::vector<std::complex<double>>& H) {
    if (n_sub_ == 0 || H.size() != n_sub_) return;
    if (!std::isfinite(t_sec)) return;

    if (!have_last_) {
        // Khung đầu chỉ khởi tạo kênh tĩnh: chưa có dt nên chưa có hệ số quên.
        for (size_t k = 0; k < n_sub_; ++k) dc_[k] = H[k];
        t_first_ = t_sec;
        last_t_ = t_sec;
        have_last_ = true;
        n_frames_ = 1;
        return;
    }

    const double dt = t_sec - last_t_;
    if (!(dt > 0.0) || dt > kMaxGapSec) {
        // Đồng hồ nhảy hoặc liên kết đứt: bỏ toàn bộ tích luỹ cũ và khởi động
        // lại từ khung này. Giữ lại dữ liệu cũ ở đây sẽ nhét một bước nhảy pha
        // vào dàn và làm hỏng độ dốc trễ.
        reset();
        for (size_t k = 0; k < n_sub_; ++k) dc_[k] = H[k];
        t_first_ = t_sec;
        last_t_ = t_sec;
        have_last_ = true;
        n_frames_ = 1;
        return;
    }
    last_t_ = t_sec;

    // Hệ số quên theo THỜI GIAN THẬT, không theo số khung: cùng một cửa sổ
    // giây ở mọi tốc độ gói.
    const double lam = std::exp(-dt / cfg_.window_sec);

    // Tách phần động rồi mới cập nhật kênh tĩnh (trừ bằng ước lượng trước đó).
    for (size_t k = 0; k < n_sub_; ++k) {
        dyn_[k] = H[k] - dc_[k];
        dc_[k] = lam * dc_[k] + (1.0 - lam) * H[k];
    }

    // Dàn Goertzel: một tích luỹ phức cho mỗi (bin tần số, sóng mang).
    for (size_t b = 0; b < n_bins_; ++b) {
        const std::complex<double> rot = std::polar(1.0, -2.0 * kPi * bin_hz_[b] * t_sec);
        std::complex<double>* row = acc_.data() + b * n_sub_;
        for (size_t k = 0; k < n_sub_; ++k) {
            row[k] = lam * row[k] + dyn_[k] * rot;
        }
    }
    ++n_frames_;
}

std::vector<double> Ranger::delay_profile(const std::vector<std::complex<double>>& X) const {
    std::vector<double> out;
    if (n_pad_ < 2 || X.size() != n_sub_ || n_sub_ == 0) return out;

    std::vector<std::complex<double>> buf(n_pad_, std::complex<double>(0.0, 0.0));

    // Cửa sổ Hann dọc TRỤC SÓNG MANG. Búp phụ tụt từ -13 dB xuống -31 dB, đổi
    // lại búp chính rộng gấp đôi. Đáng đổi: một đường mạnh còn sót lại chỉ cần
    // -13 dB búp phụ là đã đủ đè lên đỉnh của người. Cửa sổ đối xứng nên không
    // dịch vị trí đỉnh.
    const double n = static_cast<double>(n_sub_);
    for (size_t k = 0; k < n_sub_; ++k) {
        const double w = 0.5 - 0.5 * std::cos(2.0 * kPi * (static_cast<double>(k) + 0.5) / n);
        buf[k] = X[k] * w;
    }

    // IFFT dọc trục sóng mang: p[m] = sum_k B_k exp(+j2*pi*k*m/n_pad).
    dsp::fft(buf, true);

    out.resize(n_pad_);
    for (size_t m = 0; m < n_pad_; ++m) out[m] = std::abs(buf[m]);
    return out;
}

RangeEstimate Ranger::estimate(double breathing_hz) const {
    RangeEstimate out;

    // --- các cổng từ chối, theo thứ tự rẻ trước -----------------------------
    if (!diagnostic_ok_) return out;        // 20 MHz: cả phòng trong một ô trễ
    if (n_sub_ < 8 || n_pad_ < 4) return out;
    if (n_frames_ < kMinFrames) return out;
    if (!have_last_ || (last_t_ - t_first_) < cfg_.min_dwell_sec) return out;
    if (!std::isfinite(breathing_hz)) return out;

    const double step = (cfg_.f_hi - cfg_.f_lo) / static_cast<double>(n_bins_ - 1);
    if (breathing_hz < cfg_.f_lo - step || breathing_hz > cfg_.f_hi + step) return out;

    // --- lấy vector B_k tại f_b ---------------------------------------------
    // Nội suy tuyến tính giữa hai bin kề: tổ hợp tuyến tính của hai bộ tích luỹ
    // vẫn là một bộ lọc thời gian áp đồng nhất cho mọi sóng mang, nên trễ không
    // bị lệch; chỉ đáp ứng biên độ ở giữa hai bin được làm phẳng lại.
    double x = (breathing_hz - cfg_.f_lo) / step;
    x = std::clamp(x, 0.0, static_cast<double>(n_bins_ - 1));
    const size_t b0 = static_cast<size_t>(std::floor(x));
    const size_t b1 = std::min(b0 + 1, n_bins_ - 1);
    const double w1 = x - static_cast<double>(b0);
    const double w0 = 1.0 - w1;

    std::vector<std::complex<double>> B(n_sub_);
    const std::complex<double>* r0 = acc_.data() + b0 * n_sub_;
    const std::complex<double>* r1 = acc_.data() + b1 * n_sub_;
    for (size_t k = 0; k < n_sub_; ++k) B[k] = w0 * r0[k] + w1 * r1[k];

    // --- hồ sơ trễ ĐỘNG: chỉ còn đường phản xạ từ người ---------------------
    const std::vector<double> pd = delay_profile(B);
    if (pd.size() != n_pad_) return out;

    size_t im = 0;
    double peak = 0.0;
    for (size_t m = 0; m < n_pad_; ++m) {
        if (pd[m] > peak) {
            peak = pd[m];
            im = m;
        }
    }
    if (!(peak > 0.0) || !std::isfinite(peak)) return out;

    const double bin_m = delay_bin_m();
    if (!(bin_m > 0.0)) return out;

    const double d_dyn = (static_cast<double>(im) + parabolic_delta(pd, im)) * bin_m;
    out.reflection_peak_m = d_dyn;

    // Nền = trung vị của toàn hồ sơ. Trung vị bền với việc có vài đỉnh thật.
    const double floor_amp = std::max(median_of(pd), kTiny);
    const double snr_db = 20.0 * std::log10(peak / floor_amp);
    if (!std::isfinite(snr_db) || snr_db < cfg_.min_peak_snr_db) return out;

    // --- hồ sơ trễ TĨNH: tìm đường truyền thẳng để khử lệch đồng hồ ---------
    // LoS không thở nên nó KHÔNG có trong hồ sơ động; nó nằm ở kênh tĩnh dc_.
    // Hai hồ sơ dựng từ cùng khối dữ liệu nên mang cùng một lệch đồng hồ.
    bool have_los = false;
    double d_los = 0.0;
    if (los_len_m_ > 0.0) {
        const std::vector<double> ps = delay_profile(dc_);
        if (ps.size() == n_pad_) {
            double smax = 0.0;
            for (double v : ps) smax = std::max(smax, v);
            const double thr = cfg_.los_rel_threshold * smax;
            if (smax > 0.0) {
                for (size_t m = 0; m + 1 < n_pad_; ++m) {
                    if (ps[m] < thr) continue;
                    const bool rising_ok = (m == 0) || (ps[m] >= ps[m - 1]);
                    if (rising_ok && ps[m] >= ps[m + 1]) {
                        d_los = (static_cast<double>(m) + parabolic_delta(ps, m)) * bin_m;
                        have_los = true;
                        break;
                    }
                }
            }
        }
    }

    // --- sigma ---------------------------------------------------------------
    // Cơ sở là (c/B)/3: một đỉnh phân giải tốt định vị được tới khoảng 1/3 ô
    // phân giải. Nới theo SNR của chính đỉnh đó.
    const double res_m = kSpeedOfLight / bw_hz_;
    out.resolution_m = res_m;
    out.usable_for_localization = localization_ok_;
    const double snr_lin = std::pow(10.0, snr_db / 10.0);
    double sigma = (res_m / 3.0) * std::sqrt(1.0 + kSnrRefLinear / std::max(snr_lin, kTiny));

    if (have_los) {
        // Quan sát bền vững: phần TRỄ DƯ so với đường thẳng. Lệch đồng hồ có
        // trong cả hai số hạng nên triệt tiêu ở hiệu.
        const double excess = d_dyn - d_los;
        if (excess < -0.5 * res_m) return out;  // vô lý về vật lý: không báo
        out.los_peak_m = d_los;
        out.excess_path_m = std::max(0.0, excess);
        out.path_len_m = los_len_m_ + std::max(0.0, excess);
        out.los_referenced = true;
    } else {
        // Không có LoS: đành dùng trễ tuyệt đối, còn nguyên lệch đồng hồ chưa
        // biết. Nói thật điều đó bằng cách nới sigma.
        out.path_len_m = d_dyn;
        sigma *= kNoLosSigmaFactor;
    }

    if (!std::isfinite(out.path_len_m) || !(out.path_len_m > 0.0)) {
        return RangeEstimate{};
    }

    out.sigma_m = sigma;
    out.snr_db = snr_db;
    out.valid = true;
    return out;
}

}  // namespace fastc
