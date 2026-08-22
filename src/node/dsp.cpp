// Cài đặt khối xử lý tín hiệu dùng chung.
//
// Đây là đường nóng: mọi khung CSI của mọi node đều đi qua đây. Nguyên tắc
// hiện thực: không cấp phát trong vòng lặp trong, dùng bộ đệm tái sử dụng,
// và mọi phép chia đều có mẫu số được chặn dưới.
//
// Nhắc lại ba ràng buộc kiến trúc (xem dsp.h):
//   - pha chỉ được làm sạch dọc TRỤC SÓNG MANG, không bao giờ dọc trục thời gian
//   - mọi phổ ở đây là phổ theo trục thời gian, tần số do người gọi quy đổi từ
//     tốc độ gói ĐO ĐƯỢC
//   - đặc trưng trả về không phụ thuộc thang đo

#include "fastc/dsp.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace fastc::dsp {
namespace {

constexpr double kPi = 3.14159265358979323846;

// Hệ số quy MAD về độ lệch chuẩn với phân phối chuẩn.
constexpr double kMadToSigma = 1.4826;

// Sàn chống chia 0 / log(0). Đủ nhỏ để không bóp méo dữ liệu thật.
constexpr double kTiny = 1e-12;

// Trung vị phá huỷ dữ liệu trong bộ đệm (nth_element, không sort đầy đủ).
double median_inplace(double* p, size_t m) {
    if (m == 0) return 0.0;
    const size_t mid = m / 2;
    std::nth_element(p, p + mid, p + m);
    const double upper = p[mid];
    if (m % 2 == 1) return upper;
    // Số phần tử chẵn: nth_element đã phân hoạch nên nửa dưới nằm ở [0, mid).
    const double lower = *std::max_element(p, p + mid);
    return 0.5 * (lower + upper);
}

// Luỹ thừa 2 nhỏ nhất >= v, tối thiểu 2 (FFT cơ số 2 cần ít nhất 2 điểm).
size_t next_pow2(size_t v) {
    size_t p = 2;
    while (p < v) p <<= 1;
    return p;
}

bool is_pow2(size_t v) { return v != 0 && (v & (v - 1)) == 0; }

// Bảng twiddle cho FFT độ dài n, giữ lại giữa các lần gọi vì node chạy cùng
// một độ dài cửa sổ hàng nghìn lần. thread_local để mỗi tiến trình/luồng node
// có bảng riêng, không cần khoá.
const std::complex<double>* twiddles_for(size_t n) {
    thread_local std::vector<std::complex<double>> table;
    thread_local size_t table_n = 0;
    if (table_n != n) {
        table.resize(n / 2);
        // Tính từng phần tử bằng polar thay vì nhân dồn: nhân dồn tích luỹ sai
        // số pha tuyến tính theo n và làm nhiễu nền phổ dâng lên.
        for (size_t j = 0; j < n / 2; ++j) {
            const double ang = -2.0 * kPi * static_cast<double>(j) / static_cast<double>(n);
            table[j] = std::polar(1.0, ang);
        }
        table_n = n;
    }
    return table.data();
}

// FFT thuận tại chỗ. Người gọi đã bảo đảm n là luỹ thừa của 2 và n >= 2.
void fft_forward(std::complex<double>* a, size_t n) {
    // Hoán vị đảo bit.
    for (size_t i = 1, j = 0; i < n; ++i) {
        size_t bit = n >> 1;
        for (; (j & bit) != 0; bit >>= 1) j ^= bit;
        j |= bit;
        if (i < j) std::swap(a[i], a[j]);
    }

    const std::complex<double>* tw = twiddles_for(n);
    for (size_t len = 2; len <= n; len <<= 1) {
        const size_t half = len >> 1;
        const size_t step = n / len;  // bước lấy mẫu trên bảng twiddle đầy đủ
        for (size_t base = 0; base < n; base += len) {
            for (size_t j = 0; j < half; ++j) {
                const std::complex<double> w = tw[j * step];
                const std::complex<double> u = a[base + j];
                const std::complex<double> v = a[base + j + half] * w;
                a[base + j] = u + v;
                a[base + j + half] = u - v;
            }
        }
    }
}

}  // namespace

// ---------------------------------------------------------------------------
// Làm sạch
// ---------------------------------------------------------------------------

void hampel(std::span<double> x, int window_half, double n_sigma) {
    const size_t n = x.size();
    if (n < 3 || window_half <= 0 || !(n_sigma > 0.0)) return;

    const size_t w = static_cast<size_t>(window_half);

    // Lọc phải đọc dữ liệu GỐC: nếu đọc bản đã sửa thì một xung bị thay sẽ kéo
    // theo cả cửa sổ kế tiếp và làm mất mẫu thật.
    thread_local std::vector<double> orig;
    thread_local std::vector<double> win;
    thread_local std::vector<double> dev;
    orig.assign(x.begin(), x.end());
    win.resize(2 * w + 1);
    dev.resize(2 * w + 1);

    for (size_t i = 0; i < n; ++i) {
        // Biên: co cửa sổ lại thay vì đệm, để không bịa ra dữ liệu ở hai đầu.
        const size_t lo = (i > w) ? (i - w) : 0;
        const size_t hi = std::min(n - 1, i + w);
        const size_t m = hi - lo + 1;

        std::copy(orig.begin() + static_cast<ptrdiff_t>(lo),
                  orig.begin() + static_cast<ptrdiff_t>(hi + 1), win.begin());
        const double med = median_inplace(win.data(), m);

        for (size_t j = 0; j < m; ++j) dev[j] = std::fabs(orig[lo + j] - med);
        const double mad = median_inplace(dev.data(), m);

        double thr = n_sigma * kMadToSigma * mad;
        // MAD = 0 xảy ra khi cửa sổ gần như hằng (một xung đơn lẻ giữa nền
        // phẳng). Không có sàn thì đúng trường hợp cần lọc nhất lại lọt lưới.
        const double floor_thr = kTiny * (std::fabs(med) + 1.0);
        if (thr < floor_thr) thr = floor_thr;

        if (std::fabs(orig[i] - med) > thr) x[i] = med;
    }
}

void remove_mean(std::span<double> x) {
    const size_t n = x.size();
    if (n == 0) return;

    // Tổng bù Neumaier: cửa sổ nhịp thở dài (60 s) cộng với biên độ CSI lệch
    // DC lớn thì tổng ngây thơ mất chữ số có nghĩa.
    double sum = 0.0;
    double comp = 0.0;
    for (double v : x) {
        const double t = sum + v;
        comp += (std::fabs(sum) >= std::fabs(v)) ? ((sum - t) + v) : ((v - t) + sum);
        sum = t;
    }
    const double mean = (sum + comp) / static_cast<double>(n);
    for (double& v : x) v -= mean;
}

void apply_hann(std::span<double> x) {
    const size_t n = x.size();
    if (n <= 1) return;  // không có cửa sổ nào có nghĩa, giữ nguyên dữ liệu

    // Dạng TUẦN HOÀN 0.5*(1-cos(2*pi*i/n)), không phải dạng đối xứng /(n-1):
    // dạng tuần hoàn mới khớp giả định của DFT nên rò rỉ phổ đúng như lý
    // thuyết (búp chính rộng 2 bin, đúng bằng ngưỡng tách đỉnh 2/T).
    const double scale = 2.0 * kPi / static_cast<double>(n);
    for (size_t i = 0; i < n; ++i) {
        x[i] *= 0.5 * (1.0 - std::cos(scale * static_cast<double>(i)));
    }
}

void sanitize_phase_across_subcarriers(std::span<double> phase) {
    const size_t n = phase.size();
    if (n == 0) return;
    if (n == 1) {
        phase[0] = 0.0;  // một điểm thì thành phần tuyến tính khớp khít
        return;
    }

    // Bước 1: unwrap dọc TRỤC SÓNG MANG (trong cùng MỘT gói). Đây là trục hợp
    // lệ duy nhất: CFO/STO là hằng số trong một gói nhưng rút thăm lại ở gói
    // sau, nên unwrap theo thời gian chỉ sinh ra bước đi ngẫu nhiên.
    double offset = 0.0;
    double prev_raw = phase[0];
    for (size_t k = 1; k < n; ++k) {
        const double raw = phase[k];
        const double d = raw - prev_raw;
        prev_raw = raw;
        // Dùng round thay vì vòng lặp while: chịu được cả bước nhảy nhiều vòng.
        offset -= 2.0 * kPi * std::round(d / (2.0 * kPi));
        phase[k] = raw + offset;
    }

    // Bước 2: khớp bình phương tối thiểu phi_k = a*k + b rồi trừ đi.
    // a hấp thụ dốc do STO (trễ lấy mẫu), b hấp thụ lệch hằng số do CFO dư.
    const double nd = static_cast<double>(n);
    double sum_k = 0.0, sum_kk = 0.0, sum_y = 0.0, sum_ky = 0.0;
    for (size_t k = 0; k < n; ++k) {
        const double kd = static_cast<double>(k);
        sum_k += kd;
        sum_kk += kd * kd;
        sum_y += phase[k];
        sum_ky += kd * phase[k];
    }
    const double denom = nd * sum_kk - sum_k * sum_k;
    double a = 0.0;
    if (std::fabs(denom) > kTiny) a = (nd * sum_ky - sum_k * sum_y) / denom;
    const double b = (sum_y - a * sum_k) / nd;

    for (size_t k = 0; k < n; ++k) phase[k] -= a * static_cast<double>(k) + b;
}

// ---------------------------------------------------------------------------
// Biến đổi
// ---------------------------------------------------------------------------

void fft(std::vector<std::complex<double>>& a, bool inverse) {
    const size_t n = a.size();
    if (n <= 1) return;
    if (!is_pow2(n)) {
        throw std::invalid_argument("fastc::dsp::fft: n phải là luỹ thừa của 2");
    }

    // Nghịch đảo = liên hợp -> FFT thuận -> liên hợp -> chia n. Giữ lõi FFT chỉ
    // có một chiều nên chỉ có một đường mã cần đúng.
    if (inverse) {
        for (auto& v : a) v = std::conj(v);
    }

    fft_forward(a.data(), n);

    if (inverse) {
        const double inv_n = 1.0 / static_cast<double>(n);
        for (auto& v : a) v = std::conj(v) * inv_n;
    }
}

std::vector<double> magnitude_spectrum(std::span<const double> x) {
    const size_t n = x.size();
    if (n == 0) return {};

    // LƯU Ý QUAN TRỌNG CHO NGƯỜI GỌI: đầu vào được đệm 0 lên luỹ thừa 2, nên
    // KHOẢNG CÁCH BIN LÀ fs/n_padded, KHÔNG PHẢI fs/n. Để chỗ này không mơ hồ,
    // vector trả về luôn có đúng n_padded/2 + 1 phần tử, tức là người gọi suy
    // ra được n_padded = (size() - 1) * 2 và tính bin_hz = fs / n_padded.
    // Đệm 0 không thêm thông tin (độ phân giải thật vẫn là fs/n) mà chỉ nội
    // suy phổ; bù lại nội suy parabol trong find_peaks bám sát hơn.
    const size_t n_pad = next_pow2(n);

    thread_local std::vector<std::complex<double>> buf;
    buf.assign(n_pad, std::complex<double>(0.0, 0.0));
    for (size_t i = 0; i < n; ++i) buf[i] = std::complex<double>(x[i], 0.0);

    fft_forward(buf.data(), n_pad);

    std::vector<double> out(n_pad / 2 + 1);
    for (size_t k = 0; k < out.size(); ++k) out[k] = std::abs(buf[k]);
    return out;
}

// ---------------------------------------------------------------------------
// Gộp sóng mang
// ---------------------------------------------------------------------------

std::vector<double> principal_component(const std::vector<std::vector<double>>& rows,
                                        int n_iter) {
    const size_t n_sub = rows.size();
    if (n_sub == 0) return {};

    // Phòng thủ với ma trận răng cưa: chỉ dùng phần chung của mọi hàng.
    size_t n_frame = rows[0].size();
    for (const auto& r : rows) n_frame = std::min(n_frame, r.size());
    if (n_frame == 0) return {};

    if (n_iter < 1) n_iter = 1;

    std::vector<double> w(n_frame, 0.0);
    std::vector<double> v(n_sub, 0.0);
    std::vector<double> vn(n_sub, 0.0);

    // Khởi tạo bằng chuẩn từng hàng: sóng mang mạnh được ưu tiên nên lặp luỹ
    // thừa hội tụ sau vài vòng thay vì vài chục, và không bao giờ trực giao
    // với vector riêng chính như khởi tạo toàn 1 có thể gặp.
    double init_norm = 0.0;
    for (size_t i = 0; i < n_sub; ++i) {
        const double* row = rows[i].data();
        double e = 0.0;
        for (size_t t = 0; t < n_frame; ++t) e += row[t] * row[t];
        v[i] = std::sqrt(e);
        init_norm += v[i] * v[i];
    }
    init_norm = std::sqrt(init_norm);
    if (!(init_norm > kTiny)) return std::vector<double>(n_frame, 0.0);
    for (size_t i = 0; i < n_sub; ++i) v[i] /= init_norm;

    // Lặp luỹ thừa KHÔNG dựng ma trận: v <- R (R^T v). Dựng hiệp phương sai
    // n_sub x n_sub tốn O(n_sub^2 * n_frame), cách này chỉ O(n_sub * n_frame).
    for (int it = 0; it < n_iter; ++it) {
        std::fill(w.begin(), w.end(), 0.0);
        for (size_t i = 0; i < n_sub; ++i) {
            const double vi = v[i];
            if (vi == 0.0) continue;
            const double* row = rows[i].data();
            for (size_t t = 0; t < n_frame; ++t) w[t] += vi * row[t];
        }
        double norm = 0.0;
        for (size_t i = 0; i < n_sub; ++i) {
            const double* row = rows[i].data();
            double d = 0.0;
            for (size_t t = 0; t < n_frame; ++t) d += row[t] * w[t];
            vn[i] = d;
            norm += d * d;
        }
        norm = std::sqrt(norm);
        if (!(norm > kTiny)) return std::vector<double>(n_frame, 0.0);

        double delta = 0.0;
        for (size_t i = 0; i < n_sub; ++i) {
            const double nv = vn[i] / norm;
            delta += std::fabs(nv - v[i]);
            v[i] = nv;
        }
        if (delta < 1e-12) break;  // đã hội tụ, lặp thêm chỉ đốt CPU
    }

    // v là vector riêng đơn vị bên trái; R^T v chính là chuỗi thời gian thành
    // phần chính, đã mang sẵn thang đo bằng giá trị kỳ dị (|R^T v| = sigma_1).
    std::fill(w.begin(), w.end(), 0.0);
    double sign_sum = 0.0;
    for (size_t i = 0; i < n_sub; ++i) {
        const double vi = v[i];
        sign_sum += vi;
        if (vi == 0.0) continue;
        const double* row = rows[i].data();
        for (size_t t = 0; t < n_frame; ++t) w[t] += vi * row[t];
    }
    // Dấu của vector riêng là tuỳ ý; cố định nó để kết quả tái lập được.
    if (sign_sum < 0.0) {
        for (double& val : w) val = -val;
    }
    return w;
}

// ---------------------------------------------------------------------------
// Dò đỉnh
// ---------------------------------------------------------------------------

std::vector<SpectralPeak> find_peaks(std::span<const double> spectrum,
                                     double bin_hz,
                                     double window_sec,
                                     double f_lo,
                                     double f_hi,
                                     double rel_threshold,
                                     int max_peaks) {
    std::vector<SpectralPeak> out;
    const size_t n = spectrum.size();
    if (n < 3 || !(bin_hz > 0.0) || max_peaks <= 0 || !(f_hi > f_lo)) return out;

    // Bỏ bin DC (k=0) và bin cuối: cực trị cục bộ cần cả hai hàng xóm.
    ptrdiff_t k_lo = static_cast<ptrdiff_t>(std::ceil(f_lo / bin_hz));
    ptrdiff_t k_hi = static_cast<ptrdiff_t>(std::floor(f_hi / bin_hz));
    k_lo = std::max<ptrdiff_t>(k_lo, 1);
    k_hi = std::min<ptrdiff_t>(k_hi, static_cast<ptrdiff_t>(n) - 2);
    if (k_lo > k_hi) return out;

    const size_t band_lo = static_cast<size_t>(k_lo);
    const size_t band_hi = static_cast<size_t>(k_hi);
    const size_t band_n = band_hi - band_lo + 1;

    double max_in_band = 0.0;
    for (size_t k = band_lo; k <= band_hi; ++k) max_in_band = std::max(max_in_band, spectrum[k]);
    if (!(max_in_band > 0.0)) return out;

    // Nền để tính SNR: trung vị trong băng, không phải trung bình -- trung bình
    // bị chính đỉnh cần đo kéo lên và làm SNR tụt xuống một cách giả tạo.
    thread_local std::vector<double> band;
    band.assign(spectrum.begin() + static_cast<ptrdiff_t>(band_lo),
                spectrum.begin() + static_cast<ptrdiff_t>(band_hi) + 1);
    double noise = median_inplace(band.data(), band_n);
    if (!(noise > kTiny)) noise = kTiny;

    const double thr = rel_threshold * max_in_band;

    // Khoảng tách tối thiểu = độ rộng búp chính Hann = 2/T. BẮT BUỘC: thiếu nó
    // thì các bin trong cùng một búp bị đếm thành nhiều người và kết quả đếm
    // người thành rác. Khi phổ đã đệm 0, một búp trải trên nhiều bin nên số
    // đỉnh giả còn nhiều hơn.
    const double min_sep_hz = (window_sec > 0.0) ? (2.0 / window_sec) : bin_hz;

    thread_local std::vector<SpectralPeak> cand;
    cand.clear();
    for (size_t k = band_lo; k <= band_hi; ++k) {
        const double y0 = spectrum[k - 1];
        const double y1 = spectrum[k];
        const double y2 = spectrum[k + 1];
        // ">" một bên và ">=" bên kia: giữ đúng một đại diện cho cao nguyên phẳng.
        if (!(y1 > y0 && y1 >= y2)) continue;
        if (y1 < thr) continue;

        // Nội suy parabol trên 3 biên độ -> chính xác dưới mức bin. Với cửa sổ
        // 60 s thì một bin đã là 0.017 Hz (~1 bpm), sai số này đủ để hỏng khoá
        // ghép giữa các node (dung sai 0.02 Hz), nên tinh chỉnh là bắt buộc.
        const double denom = y0 - 2.0 * y1 + y2;
        double d = 0.0;
        if (std::fabs(denom) > kTiny) d = 0.5 * (y0 - y2) / denom;
        d = std::clamp(d, -0.5, 0.5);

        SpectralPeak p;
        p.freq_hz = (static_cast<double>(k) + d) * bin_hz;
        p.magnitude = y1 - 0.25 * (y0 - y2) * d;
        if (p.magnitude < y1) p.magnitude = y1;  // nội suy chỉ được nâng đỉnh
        p.snr_db = 20.0 * std::log10(std::max(p.magnitude / noise, kTiny));
        cand.push_back(p);
    }
    if (cand.empty()) return out;

    std::sort(cand.begin(), cand.end(), [](const SpectralPeak& a, const SpectralPeak& b) {
        if (a.magnitude != b.magnitude) return a.magnitude > b.magnitude;
        return a.freq_hz < b.freq_hz;  // thứ tự xác định khi biên độ bằng nhau
    });

    // Tham lam từ đỉnh mạnh nhất: đỉnh yếu nằm trong búp chính của đỉnh đã nhận
    // chỉ là rò rỉ phổ của chính nó.
    out.reserve(static_cast<size_t>(max_peaks));
    for (const SpectralPeak& p : cand) {
        bool too_close = false;
        for (const SpectralPeak& kept : out) {
            if (std::fabs(p.freq_hz - kept.freq_hz) < min_sep_hz) {
                too_close = true;
                break;
            }
        }
        if (too_close) continue;
        out.push_back(p);
        if (out.size() >= static_cast<size_t>(max_peaks)) break;
    }
    return out;
}

double band_energy_ratio(std::span<const double> spectrum,
                         double bin_hz,
                         double f_lo,
                         double f_hi) {
    const size_t n = spectrum.size();
    if (n < 2 || !(bin_hz > 0.0) || !(f_hi > f_lo)) return 0.0;

    ptrdiff_t k_lo = static_cast<ptrdiff_t>(std::ceil(f_lo / bin_hz));
    ptrdiff_t k_hi = static_cast<ptrdiff_t>(std::floor(f_hi / bin_hz));
    k_lo = std::max<ptrdiff_t>(k_lo, 1);
    k_hi = std::min<ptrdiff_t>(k_hi, static_cast<ptrdiff_t>(n) - 1);

    // Mẫu số bỏ bin DC: DC là mức nền tĩnh của kênh, thường lớn hơn phần động
    // vài bậc, để lại thì mọi tỉ lệ đều dí về 0 và ngưỡng chuyển chế độ vô dụng.
    double total = 0.0;
    for (size_t k = 1; k < n; ++k) total += spectrum[k] * spectrum[k];
    if (!(total > kTiny)) return 0.0;

    double band = 0.0;
    if (k_lo <= k_hi) {
        for (size_t k = static_cast<size_t>(k_lo); k <= static_cast<size_t>(k_hi); ++k) {
            band += spectrum[k] * spectrum[k];
        }
    }
    return std::clamp(band / total, 0.0, 1.0);
}

}  // namespace fastc::dsp
