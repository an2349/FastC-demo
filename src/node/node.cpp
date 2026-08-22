// Cài đặt bộ xử lý một node.
//
// Node chỉ xuất ĐẠI LƯỢNG VÔ HƯỚNG (nhịp thở, SNR, năng lượng chuyển động).
// Không có một dòng nào ở đây sinh ra toạ độ: hai ẩn (x, y) không thể suy ra
// từ một phép đo của một node.
//
// Mọi hằng số thời gian đều quy chiếu theo tốc độ khung ĐO ĐƯỢC (RateEstimator),
// không có chỗ nào giả định nhịp cố định.
#include "fastc/node.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace fastc {
namespace {

// EMA đủ chậm để lọc jitter mạng nhưng vẫn bám kịp khi AP đổi nhịp phát.
constexpr double kRateAlpha = 0.05;

// dt lớn hơn 10 s là gián đoạn liên kết chứ không phải một khung, không được
// phép kéo tụt ước lượng nhịp.
constexpr double kMaxDtNs = 1e9 * 10.0;

// Nhịp giả định trước khi đo được nhịp thật. CHỈ dùng để định cỡ bộ đệm; mọi
// phép biến đổi tần số đều chờ rate_.ready().
constexpr double kAssumedRateHz = 50.0;

constexpr size_t kMinHistory = 256;
constexpr size_t kMaxHistory = 8192;

// Cửa sổ chuyển động tối thiểu: dưới 64 mẫu thì phân giải tần số quá thô để
// tách được băng 0.5-5 Hz.
constexpr size_t kMinMotionWindow = 64;

double clamp_unit(double v) {
    if (!(v > 0.0)) return 0.0;  // bắt luôn NaN
    return v > 1.0 ? 1.0 : v;
}

}  // namespace

// ---------------------------------------------------------------------------
// RateEstimator
// ---------------------------------------------------------------------------

void RateEstimator::add(uint64_t t_ns) {
    if (last_ns_ == 0) {  // mẫu đầu tiên: chưa có dt để đo
        last_ns_ = t_ns;
        return;
    }

    const double dt = static_cast<double>(t_ns) - static_cast<double>(last_ns_);

    // Luôn tái đồng bộ mốc, kể cả khi dt vô lý. Nếu giữ nguyên last_ns_, một
    // lần nhảy/quay lui đồng hồ sẽ khiến mọi dt sau đó cũng vô lý và bộ ước
    // lượng chết vĩnh viễn.
    last_ns_ = t_ns;

    if (!(dt > 0.0) || dt > kMaxDtNs) return;

    if (count_ == 0) {
        mean_dt_ns_ = dt;
    } else {
        mean_dt_ns_ += kRateAlpha * (dt - mean_dt_ns_);
    }
    ++count_;

    if (mean_dt_ns_ > 0.0) rate_hz_ = 1e9 / mean_dt_ns_;
}

void RateEstimator::reset() {
    last_ns_ = 0;
    mean_dt_ns_ = 0.0;
    count_ = 0;
    rate_hz_ = 0.0;
}

// ---------------------------------------------------------------------------
// NodeProcessor
// ---------------------------------------------------------------------------

NodeProcessor::NodeProcessor(const NodeConfig& cfg) : cfg_(cfg), ranger_(cfg.ranging) {}

void NodeProcessor::set_channel(uint16_t n_subcarriers, uint16_t bandwidth_mhz,
                                double known_los_len_m) {
    ranger_.configure(n_subcarriers, bandwidth_mhz, known_los_len_m);
}

void NodeProcessor::push_frame(uint64_t t_ns, const std::vector<double>& amps,
                               const std::vector<std::complex<double>>& iq) {
    push_frame(t_ns, amps);
    if (!cfg_.enable_ranging || iq.empty()) return;
    // Ranger tự kiểm tra iq.size() khớp với kênh đã khai báo và tự bỏ qua nếu
    // chưa configure(). Chia 1e9 ở đây: double giữ được mốc thời gian epoch cỡ
    // 1.7e9 s với độ phân giải dưới micro giây, thừa cho băng 0.15-0.50 Hz.
    ranger_.push_frame(static_cast<double>(t_ns) * 1e-9, iq);
}

void NodeProcessor::push_frame(uint64_t t_ns, const std::vector<double>& amps) {
    if (amps.empty()) return;

    // Đổi băng thông giữa chừng: lịch sử cũ có số sóng mang khác nên không còn
    // ghép được thành ma trận cho PCA.
    if (amps.size() != n_sub_) {
        n_sub_ = amps.size();
        history_.assign(n_sub_, std::deque<float>());
        // Đổi hình học kênh làm mọi thống kê nền cũ mất nghĩa. Không mang nền
        // giữa 64 và 4096 sóng mang rồi gọi đó là cùng một phép đo.
        mode_ = NodeMode::kAbsent;
        candidate_mode_ = NodeMode::kAbsent;
        candidate_since_ns_ = t_ns;
        mode_initialized_ = false;
        motion_ratio_ = 0.0;
        motion_energy_ = 0.0;
        breathing_coherence_ = 0.0;
        cached_breathing_targets_.clear();
        last_breathing_eval_ns_ = 0;
        baseline_motion_ = 0.0;
        baseline_valid_ = false;
        baseline_last_ns_ = 0;
        baseline_empty_sec_ = 0.0;
    }

    rate_.add(t_ns);
    last_t_ns_ = t_ns;

    // Chiều dài bộ đệm bám theo nhịp thật: cùng một cửa sổ GIÂY ở mọi tốc độ
    // gói, đó là điều dự án cũ làm sai khi cố định số khung.
    const double rate = rate_.ready() ? rate_.rate_hz() : kAssumedRateHz;
    const double want = std::ceil(cfg_.breathing_window_sec * rate);
    size_t cap = kMinHistory;
    if (want > 0.0) {
        cap = static_cast<size_t>(std::min(want, static_cast<double>(kMaxHistory)));
    }
    max_frames_ = std::clamp(cap, kMinHistory, kMaxHistory);

    for (size_t k = 0; k < n_sub_; ++k) {
        std::deque<float>& d = history_[k];
        const double finite = std::isfinite(amps[k]) ? amps[k] : 0.0;
        d.push_back(static_cast<float>(finite));
        while (d.size() > max_frames_) d.pop_front();
    }
}

void NodeProcessor::update_motion_metrics() {
    const size_t have = frames_buffered();
    if (n_sub_ == 0 || have < kMinMotionWindow) return;

    const double rate = rate_.ready() ? rate_.rate_hz() : kAssumedRateHz;
    const double want = std::ceil(cfg_.motion_window_sec * rate);
    size_t n_win = kMinMotionWindow;
    if (want > static_cast<double>(kMinMotionWindow)) {
        n_win = static_cast<size_t>(std::min(want, static_cast<double>(kMaxHistory)));
    }
    n_win = std::min(n_win, have);

    // Một lần sao chép deque -> vector cho mỗi sóng mang, mỗi báo cáo.
    std::vector<std::vector<double>> rows(n_sub_);
    double sum_sq = 0.0;
    for (size_t k = 0; k < n_sub_; ++k) {
        const std::deque<float>& d = history_[k];
        const auto first = d.begin() + static_cast<std::ptrdiff_t>(d.size() - n_win);
        rows[k].assign(first, d.end());
        for (double v : rows[k]) sum_sq += v * v;
        dsp::remove_mean(rows[k]);
    }
    const double mean_sq = sum_sq / (static_cast<double>(n_sub_) * static_cast<double>(n_win));

    std::vector<double> ts = dsp::principal_component(rows);
    if (ts.size() < 8) return;
    dsp::remove_mean(ts);
    dsp::apply_hann(ts);

    const std::vector<double> spec = dsp::magnitude_spectrum(ts);
    if (spec.size() < 2) return;

    // bin_hz suy từ nhịp gói ĐO ĐƯỢC và độ dài đã đệm 0, không phải từ số khung.
    const size_t n_padded = (spec.size() - 1) * 2;
    const double bin_hz = rate / static_cast<double>(n_padded);

    motion_ratio_ =
        dsp::band_energy_ratio(spec, bin_hz, cfg_.motion_lo_hz,
                               cfg_.motion_hi_hz);

    // Năng lượng TUYỆT ĐỐI trong băng chuyển động. Chia cho n_padded^2 để độc
    // lập với chiều dài cửa sổ, rồi chia cho biên độ bình phương trung bình để
    // độc lập với đơn vị ADC/AGC của chip (cùng hệ số khuếch đại triệt tiêu ở
    // cả tử và mẫu).
    double inband = 0.0;
    if (bin_hz > 0.0) {
        const double max_idx = static_cast<double>(spec.size() - 1);
        double lo_f = std::ceil(cfg_.motion_lo_hz / bin_hz);
        double hi_f = std::floor(cfg_.motion_hi_hz / bin_hz);
        lo_f = std::max(0.0, std::min(lo_f, max_idx));
        hi_f = std::max(0.0, std::min(hi_f, max_idx));
        const size_t lo = static_cast<size_t>(lo_f);
        const size_t hi = static_cast<size_t>(hi_f);
        for (size_t i = lo; i <= hi; ++i) inband += spec[i] * spec[i];
    }
    const double np = static_cast<double>(n_padded);
    motion_energy_ = (mean_sq > 0.0) ? (inband / (np * np * mean_sq)) : 0.0;
    if (!std::isfinite(motion_energy_)) motion_energy_ = 0.0;
}

void NodeProcessor::debounce_mode(NodeMode raw_mode) {
    // Lần phân loại đầu tiên đã dựa trên cửa sổ 2 s (motion) hoặc cửa sổ nhịp
    // thở dài; không có trạng thái trước đó để debounce nên nhận trực tiếp.
    if (!mode_initialized_) {
        mode_ = raw_mode;
        candidate_mode_ = raw_mode;
        candidate_since_ns_ = last_t_ns_;
        mode_initialized_ = true;
        return;
    }

    if (raw_mode == mode_) {
        candidate_mode_ = mode_;
        candidate_since_ns_ = last_t_ns_;
        return;
    }
    if (candidate_mode_ != raw_mode || last_t_ns_ < candidate_since_ns_) {
        candidate_mode_ = raw_mode;
        candidate_since_ns_ = last_t_ns_;
        return;
    }

    double required_sec = cfg_.absent_enter_sec;
    if (raw_mode == NodeMode::kMotion) required_sec = cfg_.motion_enter_sec;
    if (raw_mode == NodeMode::kStill) required_sec = cfg_.still_enter_sec;
    required_sec = std::max(0.0, required_sec);

    const double elapsed_sec =
        static_cast<double>(last_t_ns_ - candidate_since_ns_) * 1e-9;
    if (elapsed_sec >= required_sec) {
        mode_ = raw_mode;
        candidate_mode_ = raw_mode;
        candidate_since_ns_ = last_t_ns_;
    }
}

void NodeProcessor::learn_empty_baseline(bool confirmed_empty) {
    if (!confirmed_empty) {
        baseline_last_ns_ = 0;
        // Nếu chưa từng xác thực đủ lâu thì một người xuất hiện giữa quá trình
        // học làm vô hiệu toàn bộ đoạn trước, thay vì ghép các mẩu "trống".
        if (!baseline_valid_) baseline_empty_sec_ = 0.0;
        return;
    }

    if (baseline_last_ns_ == 0 || last_t_ns_ <= baseline_last_ns_) {
        baseline_last_ns_ = last_t_ns_;
        if (baseline_empty_sec_ == 0.0) baseline_motion_ = motion_energy_;
        return;
    }

    const double dt =
        static_cast<double>(last_t_ns_ - baseline_last_ns_) * 1e-9;
    baseline_last_ns_ = last_t_ns_;
    if (!(dt > 0.0) || dt > 10.0) return;

    const double tau = std::max(1e-3, cfg_.baseline_time_constant_sec);
    const double alpha = 1.0 - std::exp(-dt / tau);
    baseline_motion_ += alpha * (motion_energy_ - baseline_motion_);
    baseline_empty_sec_ += dt;
    if (baseline_empty_sec_ >= std::max(0.0, cfg_.baseline_min_empty_sec))
        baseline_valid_ = true;
}

std::vector<TargetObservation> NodeProcessor::detect_breathing() {
    std::vector<TargetObservation> out;
    breathing_coherence_ = 0.0;

    const size_t have = frames_buffered();
    const size_t need = static_cast<size_t>(std::max(1, cfg_.min_frames_for_breathing));
    if (n_sub_ == 0 || have < need || !rate_.ready()) return out;

    const double rate = rate_.rate_hz();
    if (!(rate > 0.0)) return out;

    // Hampel trước, khử trung bình sau: xung AGC phải bị loại TRƯỚC khi nó kéo
    // lệch giá trị trung bình.
    std::vector<std::vector<double>> rows(n_sub_);
    double total_energy = 0.0;
    for (size_t k = 0; k < n_sub_; ++k) {
        const std::deque<float>& d = history_[k];
        rows[k].assign(d.begin(), d.end());
        dsp::hampel(rows[k]);
        dsp::remove_mean(rows[k]);
        for (double value : rows[k]) total_energy += value * value;
    }
    if (!(total_energy > 0.0) || !std::isfinite(total_energy)) return out;

    // Gộp sóng mang bằng PCA: các sóng mang thấy cùng một chuyển động lồng ngực
    // với hệ số khác nhau (kể cả dấu), nên trung bình cộng sẽ tự triệt tiêu.
    std::vector<double> ts = dsp::principal_component(rows);
    if (ts.size() < 8) return out;
    double component_energy = 0.0;
    for (double value : ts) component_energy += value * value;
    breathing_coherence_ =
        std::clamp(component_energy / total_energy, 0.0, 1.0);
    if (!std::isfinite(breathing_coherence_) ||
        breathing_coherence_ < cfg_.min_breathing_coherence) {
        return out;
    }
    dsp::remove_mean(ts);
    dsp::apply_hann(ts);

    const std::vector<double> spec = dsp::magnitude_spectrum(ts);
    if (spec.size() < 2) return out;

    const size_t n_padded = (spec.size() - 1) * 2;
    const double bin_hz = rate / static_cast<double>(n_padded);
    const double window_sec = static_cast<double>(have) / rate;

    const std::vector<dsp::SpectralPeak> peaks =
        dsp::find_peaks(spec, bin_hz, window_sec, cfg_.breathing_lo_hz, cfg_.breathing_hi_hz,
                        0.30, kMaxTargets);

    out.reserve(peaks.size());
    for (const dsp::SpectralPeak& p : peaks) {
        if (out.size() >= static_cast<size_t>(kMaxTargets)) break;
        TargetObservation t;
        t.breathing_hz = static_cast<float>(p.freq_hz);
        t.snr_db = static_cast<float>(p.snr_db);
        t.confidence = static_cast<float>(clamp_unit((p.snr_db - 3.0) / 12.0));

        // Mặc định là KHÔNG ĐO ĐƯỢC. Ở 20 MHz thì c/B ~ 15 m nên Ranger sẽ từ
        // chối và giá trị này giữ nguyên: báo thẳng là không biết thay vì bịa
        // một con số như dự án cũ; fusion sẽ tự chuyển sang ước lượng vùng.
        t.path_len_m = 0.0f;
        t.path_sigma_m = kRangeUnavailable;

        if (cfg_.enable_ranging && ranger_.localization_available()) {
            // Đo cự ly ở ĐÚNG tần số của đỉnh này. Mỗi người thở một nhịp khác
            // nhau nên mỗi người có một vector B_k riêng, và mỗi mục tiêu nhận
            // được cự ly của chính mình.
            const RangeEstimate r = ranger_.estimate(p.freq_hz);
            if (r.valid) {
                t.path_len_m = static_cast<float>(r.path_len_m);
                t.path_sigma_m = static_cast<float>(r.sigma_m);
            }
            // snr_db vẫn là SNR PHỔ của đỉnh nhịp thở (r.snr_db là SNR của hồ
            // sơ trễ, một đại lượng khác; không trộn hai thứ vào một trường).
        }
        out.push_back(t);
    }
    return out;
}

bool NodeProcessor::make_report(NodeReport* out) {
    if (out == nullptr) return false;
    // Chưa đo được nhịp gói thì chưa có phổ nào đáng tin: thà không báo còn hơn
    // báo một tần số suy ra từ nhịp giả định.
    if (n_sub_ == 0 || !rate_.ready()) return false;

    update_motion_metrics();

    // Không dùng riêng motion_ratio: trong phòng gần như không có năng lượng,
    // một ít nhiễu vẫn có thể chiếm 100% phổ và tạo ratio lớn. Bằng chứng
    // chuyển động phải vượt cả tỉ lệ phổ lẫn năng lượng tuyệt đối/so với nền.
    double motion_gate = std::max(0.0, cfg_.motion_energy_floor);
    if (baseline_valid_) {
        motion_gate =
            std::max(motion_gate,
                     baseline_motion_ * std::max(1.0, cfg_.presence_factor));
    }
    const bool moving_evidence =
        motion_ratio_ > cfg_.motion_threshold && motion_energy_ > motion_gate;

    std::vector<TargetObservation> targets;
    if (moving_evidence) {
        // Chuyển động thân người làm mọi đỉnh nhịp thở cũ không còn đáng tin.
        // Khi yên lại phải đo mới ngay, không phát cache trước chuyển động.
        cached_breathing_targets_.clear();
        last_breathing_eval_ns_ = 0;
    } else {
        const double cadence_sec = std::max(0.0, cfg_.breathing_update_sec);
        const uint64_t cadence_ns = static_cast<uint64_t>(cadence_sec * 1e9);
        const bool clock_rewound = last_t_ns_ < last_breathing_eval_ns_;
        const bool due = last_breathing_eval_ns_ == 0 || clock_rewound ||
                         cadence_ns == 0 ||
                         last_t_ns_ - last_breathing_eval_ns_ >= cadence_ns;
        if (due) {
            cached_breathing_targets_ = detect_breathing();
            last_breathing_eval_ns_ = last_t_ns_;
            ++breathing_evaluations_;
        }
        targets = cached_breathing_targets_;
    }
    bool breathing_evidence = false;
    for (const TargetObservation& target : targets) {
        if (std::isfinite(target.confidence) &&
            target.confidence >= cfg_.min_presence_confidence) {
            breathing_evidence = true;
            break;
        }
    }

    const NodeMode raw_mode =
        moving_evidence
            ? NodeMode::kMotion
            : (breathing_evidence ? NodeMode::kStill : NodeMode::kAbsent);
    debounce_mode(raw_mode);
    learn_empty_baseline(raw_mode == NodeMode::kAbsent &&
                         mode_ == NodeMode::kAbsent);

    *out = NodeReport{};  // targets về mặc định: path_sigma_m = kRangeUnavailable
    out->node_id = cfg_.node_id;
    out->version = kReportVersion;
    out->mode = static_cast<uint8_t>(mode_);
    out->n_targets = 0;
    out->seq = seq_++;
    out->t_capture_ns = last_t_ns_;
    out->frame_rate_hz = static_cast<float>(rate_.rate_hz());
    out->motion_energy = static_cast<float>(motion_energy_);

    if (mode_ == NodeMode::kStill) {
        const size_t n = std::min(targets.size(), static_cast<size_t>(kMaxTargets));
        for (size_t i = 0; i < n; ++i) out->targets[i] = targets[i];
        out->n_targets = static_cast<uint8_t>(n);
    }
    // Ở kMotion không báo mục tiêu: biên độ chuyển động lồng ngực nhỏ hơn
    // chuyển động thân người 2-3 bậc, mọi đỉnh tìm được lúc đó đều là giả.
    // Ở kAbsent cũng không báo đỉnh yếu dưới ngưỡng hiện diện.

    return true;
}

}  // namespace fastc
