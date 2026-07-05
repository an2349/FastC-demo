#include "CsiWorker.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <ostream>
#include <unistd.h>
#include <algorithm>
#include <numeric>

#include "Protocol.h"
#include "wifi_sensing_base_udp_packet.h"
#include "ws_config.h"
#include "config.h"

// === Hệ số smoothing ===
static constexpr double BASELINE_WARMUP     = 50;
static constexpr double BASELINE_EMA_ALPHA  = 0.003;
static constexpr double BASELINE_FACTOR     = 0.7;
static constexpr double MOTION_EMA_ALPHA    = 0.15;
static constexpr int    DEBOUNCE_FRAMES     = 4;
static constexpr double PRESENCE_THRESHOLD  = 0.03;

static constexpr double PEAK_THRESHOLD      = 0.35;
static constexpr double MIN_SEPARATION      = 3.0;
static constexpr int    GRID_SIZE           = 20;
static constexpr double X_SCALE             = 0.6;  // mét/ô
static constexpr double Z_SCALE             = 0.5;  // mét/ô
static constexpr double CENTER              = (GRID_SIZE - 1) / 2.0; // 9.5

// === COCO-17 keypoint offsets (pixel) ===
static constexpr double KP_OFFSET[17][2] = {
    {   0, -80 },   // 0: nose
    {  -8, -88 },   // 1: left_eye
    {   8, -88 },   // 2: right_eye
    { -16, -82 },   // 3: left_ear
    {  16, -82 },   // 4: right_ear
    { -30, -50 },   // 5: left_shoulder
    {  30, -50 },   // 6: right_shoulder
    { -45, -15 },   // 7: left_elbow
    {  45, -15 },   // 8: right_elbow
    { -50,  20 },   // 9: left_wrist
    {  50,  20 },   // 10: right_wrist
    { -20,  20 },   // 11: left_hip
    {  20,  20 },   // 12: right_hip
    { -22,  70 },   // 13: left_knee
    {  22,  70 },   // 14: right_knee
    { -24, 120 },   // 15: left_ankle
    {  24, 120 },   // 16: right_ankle
};

// === Torso keypoints (affected by breathing) ===
static constexpr int TORSO_KP[] = {5, 6, 11, 12};
static constexpr int NUM_TORSO = 4;

// === Extremity keypoints (affected by walking) ===
static constexpr int EXTREMITY_KP[] = {9, 10, 15, 16};
static constexpr int NUM_EXTREMITY = 4;

// === Bone pairs ===
static constexpr int BONES[12][2] = {
    {5, 7}, {7, 9}, {6, 8}, {8, 10},
    {5, 11}, {6, 12},
    {11, 13}, {13, 15}, {12, 14}, {14, 16},
    {5, 6}, {11, 12}
};

// ============================================================
// Constructor
// ============================================================
CsiWorker::CsiWorker(unsigned int core_id, int pipe_fd_from_udp_in, int pipe_fd_to_render_in) {
    this->core_id = core_id;
    pipe_fd_from_udp = pipe_fd_from_udp_in;
    pipe_fd_to_render = pipe_fd_to_render_in;

    frame_buffer.resize(BUFFER_SIZE);
    head = 0;
    count = 0;

    memset(correction, 0, sizeof(correction));
    memset(phuong_sai, 0, sizeof(phuong_sai));
    memset(prev_raw_phase, 0, sizeof(prev_raw_phase));
    memset(prev_amp, 0, sizeof(prev_amp));
    memset(amp_history, 0, sizeof(amp_history));

    amp_history_idx = 0;
    amp_history_count = 0;

    // Feature defaults
    memset(&features, 0, sizeof(features));

    raw_motion_score = 0;
    smoothed_motion_score = 0;
    baseline_motion = 0;

    frame_counter = 0;
    debounce_counter = 0;
    current_motion_level = 0;  // absent
    debounce_candidate = 0;

    next_person_id = 1;
    person_count = 0;
    memset(persons, 0, sizeof(persons));

    tick = 0;
}

// ============================================================
// Utility: get frame from circular buffer
// ============================================================
CsiWorker::subcarrier_frame& CsiWorker::get_frame(int i) {
    int idx = (head - count + i + BUFFER_SIZE) % BUFFER_SIZE;
    return frame_buffer[idx];
}

// ============================================================
// Phase unwrapping
// ============================================================
void CsiWorker::unwrap_phase(subcarrier_frame &frame) {
    for (int i = 0; i < 64; i++) {
        double curr = frame.phase[i];
        double prev = (count > 0) ? prev_raw_phase[i] : curr;

        double diff = curr - prev;
        if (diff > M_PI)       correction[i] -= 2.0 * M_PI;
        else if (diff < -M_PI) correction[i] += 2.0 * M_PI;

        prev_raw_phase[i] = curr;
        frame.phase[i] = curr + correction[i];
    }
}

// ============================================================
// Temporal variance (phương sai phase theo thời gian)
// ============================================================
double CsiWorker::tinh_phuong_sai(int subcarrier_idx) {
    if (count < 2) return 0.0;

    int window_slide = std::min(count, 100);

    double trung_binh = 0.0;
    for (int i = count - window_slide; i < count; i++)
        trung_binh += get_frame(i).phase[subcarrier_idx];
    trung_binh /= window_slide;

    double ps = 0.0;
    for (int i = count - window_slide; i < count; i++) {
        double lech = get_frame(i).phase[subcarrier_idx] - trung_binh;
        ps += lech * lech;
    }
    return ps / (window_slide - 1);
}

// ============================================================
// Top-K subcarrier selection
// ============================================================
void CsiWorker::top_K() {
    bool selected[64] = {false};

    for (int k = 0; k < TOP_K; k++) {
        double max_var = -1.0;
        int max_idx = 0;

        for (int i = 0; i < 64; i++) {
            if (!selected[i] && phuong_sai[i] > max_var) {
                max_var = phuong_sai[i];
                max_idx = i;
            }
        }

        top_k[k] = max_idx;
        selected[max_idx] = true;
    }
}

// ============================================================
// FEATURE EXTRACTION
// ============================================================

// 1. Subcarrier Importance Weights
void CsiWorker::compute_subcarrier_weights() {
    const int n = 64;

    // Copy amplitudes to sorted array
    double sorted[64];
    for (int i = 0; i < n; i++)
        sorted[i] = features.mean_amp > 0 ? frame_buffer[head == 0 ? BUFFER_SIZE - 1 : head - 1].amplitude[i] : 0;

    // Sort
    std::sort(sorted, sorted + n);

    // Median
    double median;
    if (n % 2 == 1)
        median = sorted[n / 2];
    else
        median = (sorted[n / 2 - 1] + sorted[n / 2]) / 2.0;

    double max_sens = sorted[n - 1];
    if (max_sens < 1e-9) max_sens = 1e-9;

    // Lấy amplitude frame hiện tại
    const subcarrier_frame& cur = frame_buffer[head == 0 ? BUFFER_SIZE - 1 : head - 1];

    for (int k = 0; k < n; k++) {
        if (cur.amplitude[k] >= median)
            features.subcarrier_weights[k] = 1.0 + std::min(cur.amplitude[k] / max_sens, 1.0);
        else
            features.subcarrier_weights[k] = 0.5;
    }
}

// 2. Mean Amplitude (weighted)
double CsiWorker::compute_mean_amplitude() {
    const subcarrier_frame& cur = frame_buffer[head == 0 ? BUFFER_SIZE - 1 : head - 1];
    double sum_w = 0, sum_wa = 0;

    for (int i = 0; i < 64; i++) {
        sum_w += features.subcarrier_weights[i];
        sum_wa += cur.amplitude[i] * features.subcarrier_weights[i];
    }

    if (sum_w < 1e-12) {
        sum_w = 64;
        sum_wa = 0;
        for (int i = 0; i < 64; i++)
            sum_wa += cur.amplitude[i];
    }

    return sum_wa / sum_w;
}

// 3. Intra-frame Variance
double CsiWorker::compute_intra_variance(double mean_amp) {
    const subcarrier_frame& cur = frame_buffer[head == 0 ? BUFFER_SIZE - 1 : head - 1];
    double sum_w = 0, sum_wv = 0;

    for (int i = 0; i < 64; i++) {
        double diff = cur.amplitude[i] - mean_amp;
        sum_w += features.subcarrier_weights[i];
        sum_wv += features.subcarrier_weights[i] * diff * diff;
    }

    if (sum_w < 1e-12) {
        sum_w = 64;
        sum_wv = 0;
        for (int i = 0; i < 64; i++) {
            double diff = cur.amplitude[i] - mean_amp;
            sum_wv += diff * diff;
        }
    }

    return sum_wv / sum_w;
}

// 4. Temporal Variance (có sẵn từ tinh_phuong_sai)
double CsiWorker::compute_temporal_variance() {
    double sum_var = 0;
    for (int i = 0; i < 64; i++)
        sum_var += phuong_sai[i];
    return sum_var / 64.0;
}

// 5. Spectral Power
double CsiWorker::compute_spectral_power() {
    const subcarrier_frame& cur = frame_buffer[head == 0 ? BUFFER_SIZE - 1 : head - 1];
    double sum = 0;
    for (int i = 0; i < 64; i++)
        sum += cur.amplitude[i] * cur.amplitude[i];
    return sum / 64.0;
}

// 6. Motion Band Power
double CsiWorker::compute_motion_band_power(double mean_amp) {
    const subcarrier_frame& cur = frame_buffer[head == 0 ? BUFFER_SIZE - 1 : head - 1];
    int half = 64 / 2;
    double sum = 0;
    double count = 64 - half;

    for (int k = half; k < 64; k++) {
        double diff = cur.amplitude[k] - mean_amp;
        sum += diff * diff;
    }

    return sum / count;
}

// 7. Breathing Band Power
double CsiWorker::compute_breathing_band_power(double mean_amp) {
    const subcarrier_frame& cur = frame_buffer[head == 0 ? BUFFER_SIZE - 1 : head - 1];
    int half = 64 / 2;
    double sum = 0;

    for (int k = 0; k < half; k++) {
        double diff = cur.amplitude[k] - mean_amp;
        sum += diff * diff;
    }

    return sum / half;
}

// 8. Dominant Frequency
double CsiWorker::compute_dominant_freq() {
    const subcarrier_frame& cur = frame_buffer[head == 0 ? BUFFER_SIZE - 1 : head - 1];
    int peak_idx = 0;
    double max_amp = cur.amplitude[0];

    for (int i = 1; i < 64; i++) {
        if (cur.amplitude[i] > max_amp) {
            max_amp = cur.amplitude[i];
            peak_idx = i;
        }
    }

    return peak_idx * 0.05; // Hz
}

// 9. Change Points
int CsiWorker::compute_change_points(double mean_amp) {
    const subcarrier_frame& cur = frame_buffer[head == 0 ? BUFFER_SIZE - 1 : head - 1];
    double threshold = mean_amp * 1.2;
    int count = 0;

    for (int k = 0; k < 63; k++) {
        bool curr_below = cur.amplitude[k] < threshold;
        bool next_below = cur.amplitude[k+1] < threshold;
        if (curr_below != next_below)
            count++;
    }

    return count;
}

// 10. Temporal Motion Score
double CsiWorker::compute_temporal_motion_score() {
    const subcarrier_frame& cur = frame_buffer[head == 0 ? BUFFER_SIZE - 1 : head - 1];

    // Kiểm tra nếu có frame trước
    if (count < 2) {
        double ref = features.mean_amp * features.mean_amp + 1e-9;
        return std::min(std::sqrt(features.intra_variance / ref), 1.0);
    }

    // So sánh với frame trước
    int prev_idx = (head - 2 + BUFFER_SIZE) % BUFFER_SIZE;
    const subcarrier_frame& prev = frame_buffer[prev_idx];

    int n_cmp = std::min(64, 64);
    double diff_energy = 0;

    for (int k = 0; k < n_cmp; k++) {
        double d = cur.amplitude[k] - prev.amplitude[k];
        diff_energy += d * d;
    }
    diff_energy /= n_cmp;

    double ref_energy = features.mean_amp * features.mean_amp + 1e-9;
    return std::min(std::sqrt(diff_energy / ref_energy), 1.0);
}

// 11. Signal Quality
double CsiWorker::compute_signal_quality() {
    // Vì không có RSSI thực từ gói tin hiện tại, dùng fake RSSI = -62 (giả định)
    double rssi = -62.0;
    double noise_floor = -90.0;

    double snr_db = std::max(rssi - noise_floor, 0.0);
    double snr_quality = std::min(snr_db / 40.0, 1.0);

    double stability = std::max(1.0 - std::min(features.temporal_variance / (features.mean_amp * features.mean_amp + 1e-9), 1.0), 0.0);

    return std::clamp(snr_quality * 0.6 + stability * 0.4, 0.0, 1.0);
}

// ============================================================
// Extract all features
// ============================================================
void CsiWorker::extract_features() {
    compute_subcarrier_weights();

    features.mean_amp = compute_mean_amplitude();
    features.intra_variance = compute_intra_variance(features.mean_amp);
    features.temporal_variance = compute_temporal_variance();
    features.spectral_power = compute_spectral_power();
    features.motion_band_power = compute_motion_band_power(features.mean_amp);
    features.breathing_band_power = compute_breathing_band_power(features.mean_amp);
    features.dominant_freq_hz = compute_dominant_freq();
    features.change_points = compute_change_points(features.mean_amp);
    features.temporal_motion_score = compute_temporal_motion_score();
    features.signal_quality = compute_signal_quality();
}

// ============================================================
// MOTION SCORE
// ============================================================
double CsiWorker::compute_raw_motion_score() {
    // 1. Temporal Motion Score (trực tiếp từ features)
    double temporal = features.temporal_motion_score;

    // 2. Variance Motion
    double variance = std::min(features.temporal_variance / 10.0, 1.0);

    // 3. MBP Motion
    double mbp = std::min(features.motion_band_power / 25.0, 1.0);

    // 4. Change Points Motion
    double cp = std::min((double)features.change_points / 15.0, 1.0);

    // Blend
    double score = temporal * 0.4 + variance * 0.2 + mbp * 0.25 + cp * 0.15;
    return std::clamp(score, 0.0, 1.0);
}

// ============================================================
// SMOOTHING & CLASSIFY
// ============================================================
void CsiWorker::smooth_and_classify() {
    frame_counter++;

    // Adaptive baseline
    if (frame_counter <= BASELINE_WARMUP) {
        // Warm-up: học nhanh
        baseline_motion = baseline_motion * 0.9 + raw_motion_score * 0.1;
    } else {
        // Học chậm khi phòng yên tĩnh
        if (raw_motion_score < smoothed_motion_score + 0.05) {
            baseline_motion += (raw_motion_score - baseline_motion) * BASELINE_EMA_ALPHA;
        }
    }

    // EMA smoothing
    double adjusted = std::max(raw_motion_score - baseline_motion * BASELINE_FACTOR, 0.0);
    smoothed_motion_score = smoothed_motion_score * (1 - MOTION_EMA_ALPHA) + adjusted * MOTION_EMA_ALPHA;

    // Raw classification
    int candidate;
    if (smoothed_motion_score > 0.25)       candidate = 3; // active
    else if (smoothed_motion_score > 0.12)  candidate = 2; // present_moving
    else if (smoothed_motion_score > 0.04)  candidate = 1; // present_still
    else                                     candidate = 0; // absent

    // Debounce
    if (candidate == current_motion_level) {
        debounce_counter = 0;
    } else if (candidate == debounce_candidate) {
        debounce_counter++;
        if (debounce_counter >= DEBOUNCE_FRAMES) {
            current_motion_level = candidate;
            debounce_counter = 0;
        }
    } else {
        debounce_candidate = candidate;
        debounce_counter = 1;
    }
}

// ============================================================
// SIGNAL FIELD GENERATION
// ============================================================
void CsiWorker::add_gaussian_blob(double hx, double hz, double weight, double spread) {
    for (int z = 0; z < GRID_SIZE; z++) {
        for (int x = 0; x < GRID_SIZE; x++) {
            double dx = x - hx;
            double dz = z - hz;
            double dist2 = dx * dx + dz * dz;
            signal_field.values[z][x] += weight * std::exp(-dist2 / (2.0 * spread * spread));
        }
    }
}

void CsiWorker::add_background_radial() {
    for (int z = 0; z < GRID_SIZE; z++) {
        for (int x = 0; x < GRID_SIZE; x++) {
            double dx = x - CENTER;
            double dz = z - CENTER;
            double dist = std::sqrt(dx * dx + dz * dz);
            double base = features.signal_quality * std::exp(-dist * 0.12);
            signal_field.values[z][x] += base * 0.3;
        }
    }
}

void CsiWorker::add_breathing_ring(double breathing_rate) {
    if (breathing_rate <= 0.05) return;

    double ring_r = CENTER * 0.55; // 5.225
    double ring_width = 1.8;

    for (int z = 0; z < GRID_SIZE; z++) {
        for (int x = 0; x < GRID_SIZE; x++) {
            double dx = x - CENTER;
            double dz = z - CENTER;
            double dist = std::sqrt(dx * dx + dz * dz);
            double ring_val = 0.08 * std::exp(-(dist - ring_r) * (dist - ring_r) / (2.0 * ring_width * ring_width));
            signal_field.values[z][x] += ring_val;
        }
    }
}

void CsiWorker::generate_signal_field() {
    signal_field.reset();

    const int n = 64;
    // Tìm max variance cho chuẩn hóa
    double max_var = 0;
    double temp_var[64];
    for (int k = 0; k < n; k++) {
        temp_var[k] = phuong_sai[k];
        if (temp_var[k] > max_var) max_var = temp_var[k];
    }
    double norm_factor = std::max(max_var, 1e-9);

    // Bước 2: Mỗi subcarrier → 1 đốm sáng Gaussian
    for (int k = 0; k < n; k++) {
        double weight = (temp_var[k] / norm_factor) * raw_motion_score;
        if (weight < 0.000001) continue;

        double angle = (double)k / (double)n * 2.0 * M_PI;
        double radius = CENTER * 0.8 * std::sqrt(weight);
        double hx = CENTER + radius * std::cos(angle);
        double hz = CENTER + radius * std::sin(angle);
        double spread = std::max(0.5, 0.5 + weight * 2.0);

        add_gaussian_blob(hx, hz, weight, spread);
    }

    // Bước 3: Background radial
    add_background_radial();

    // Bước 4: Breathing ring
    add_breathing_ring(features.breathing_band_power);

    // Bước 5: Chuẩn hóa [0, 1]
    double max_val = 0;
    for (int z = 0; z < GRID_SIZE; z++)
        for (int x = 0; x < GRID_SIZE; x++)
            if (signal_field.values[z][x] > max_val)
                max_val = signal_field.values[z][x];

    double scale = (max_val > 1e-9) ? (1.0 / max_val) : 1.0;
    for (int z = 0; z < GRID_SIZE; z++)
        for (int x = 0; x < GRID_SIZE; x++)
            signal_field.values[z][x] = std::clamp(signal_field.values[z][x] * scale, 0.0, 1.0);
}

// ============================================================
// CELL TO WORLD COORDINATES
// ============================================================
double CsiWorker::cell_to_world_x(int ix) {
    return (ix - CENTER) * X_SCALE;
}

double CsiWorker::cell_to_world_z(int iz) {
    return (iz - CENTER) * Z_SCALE;
}

// ============================================================
// PEAK EXTRACTION
// ============================================================
void CsiWorker::extract_peaks(std::vector<Peak>& peaks, int max_peaks) {
    peaks.clear();

    // Bước 1: Tìm tất cả ô >= 0.35
    struct Candidate {
        int x, z;
        double value;
    };
    std::vector<Candidate> candidates;

    for (int z = 0; z < GRID_SIZE; z++) {
        for (int x = 0; x < GRID_SIZE; x++) {
            if (signal_field.values[z][x] >= PEAK_THRESHOLD) {
                candidates.push_back({x, z, signal_field.values[z][x]});
            }
        }
    }

    // Sắp xếp giảm dần theo value
    std::sort(candidates.begin(), candidates.end(),
              [](const Candidate& a, const Candidate& b) { return a.value > b.value; });

    // Bước 2: Chọn peaks với khoảng cách tối thiểu
    for (const auto& c : candidates) {
        if ((int)peaks.size() >= max_peaks) break;

        bool too_close = false;
        for (const auto& p : peaks) {
            double dx = p.x - c.x;
            double dz = p.z - c.z;
            double dist = std::sqrt(dx * dx + dz * dz);
            if (dist < MIN_SEPARATION) {
                too_close = true;
                break;
            }
        }

        if (!too_close) {
            Peak peak;
            peak.x = c.x;
            peak.z = c.z;
            peak.intensity = c.value;
            peak.world_x = cell_to_world_x(c.x);
            peak.world_z = cell_to_world_z(c.z);
            peaks.push_back(peak);
        }
    }
}

// ============================================================
// PERSON COUNTING (Score heuristic)
// ============================================================
int CsiWorker::compute_person_count() {
    // compute_person_score từ features
    double var_norm = std::min(features.temporal_variance / 300.0, 1.0);
    double cp_norm = std::min((double)features.change_points / 30.0, 1.0);
    double motion_norm = std::min(features.motion_band_power / 250.0, 1.0);
    double sp_norm = std::min(features.spectral_power / 500.0, 1.0);

    double score = var_norm * 0.40 + cp_norm * 0.20 + motion_norm * 0.25 + sp_norm * 0.15;

    // Hysteresis based on prev count
    int prev_count = person_count;
    int new_count;

    if (prev_count == 0 || prev_count == 1) {
        if (score > 0.85)      new_count = 3;
        else if (score > 0.70) new_count = 2;
        else                    new_count = 1;
    } else if (prev_count == 2) {
        if (score > 0.92)      new_count = 3;
        else if (score < 0.55) new_count = 1;
        else                    new_count = 2;
    } else { // >= 3
        if (score < 0.55)      new_count = 1;
        else if (score < 0.78) new_count = 2;
        else                    new_count = 3;
    }

    return std::min(new_count, 3);
}

// ============================================================
// KALMAN TRACKER
// ============================================================
void CsiWorker::tracker_predict_all(double dt) {
    for (auto& track : tracks) {
        if (track.state != Track::TERMINATED) {
            track.kf_x.predict(dt);
            track.kf_z.predict(dt);
            track.kf_vx.predict(dt);
            track.kf_vz.predict(dt);
        }
    }
}

int CsiWorker::tracker_match(double px, double pz) {
    double best_cost = 9.0; // Mahalanobis gate
    int best_track = -1;

    for (int i = 0; i < (int)tracks.size(); i++) {
        if (tracks[i].state == Track::TERMINATED || tracks[i].state == Track::LOST) continue;

        double dx = px - tracks[i].kf_x.x;
        double dz = pz - tracks[i].kf_z.x;
        double cost = std::sqrt(dx * dx + dz * dz) / std::max(tracks[i].kf_x.P, 0.1);

        if (cost < best_cost) {
            best_cost = cost;
            best_track = i;
        }
    }

    return best_track;
}

void CsiWorker::tracker_create_track(double px, double pz) {
    Track track;
    track.id = next_person_id++;
    track.kf_x.x = px;
    track.kf_z.x = pz;
    track.state = Track::TENTATIVE;
    track.missed_count = 0;
    track.matched_count = 0;
    track.lifetime = 0;
    track.confidence = 0.5;
    tracks.push_back(track);
}

void CsiWorker::tracker_prune_terminated() {
    tracks.erase(
        std::remove_if(tracks.begin(), tracks.end(),
                       [](const Track& t) { return t.state == Track::TERMINATED; }),
        tracks.end()
    );
}

void CsiWorker::tracker_update() {
    const double DT = 0.1;

    // 1. PREDICT
    tracker_predict_all(DT);

    // 2. Extract peaks
    std::vector<Peak> peaks;
    int max_peaks = std::max(person_count, 1);
    extract_peaks(peaks, max_peaks);

    // Nếu không có peak nào
    if (peaks.empty()) {
        // Tăng missed_count cho tất cả track
        for (auto& track : tracks) {
            if (track.state == Track::ACTIVE || track.state == Track::TENTATIVE) {
                track.missed_count++;
                track.lifetime++;
                if (track.missed_count >= 3) {
                    track.state = Track::LOST;
                }
            }
        }
        tracker_prune_terminated();
        return;
    }

    // 3. MATCH: gán peak → track
    bool track_matched[32] = {false};
    bool peak_matched[3] = {false};

    for (int pi = 0; pi < (int)peaks.size(); pi++) {
        int tid = tracker_match(peaks[pi].world_x, peaks[pi].world_z);
        if (tid >= 0 && !track_matched[tid]) {
            track_matched[tid] = true;
            peak_matched[pi] = true;

            // UPDATE
            tracks[tid].kf_x.update(peaks[pi].world_x);
            tracks[tid].kf_z.update(peaks[pi].world_z);

            // Update velocity
            tracks[tid].kf_vx.update(peaks[pi].world_x - tracks[tid].kf_x.x);
            tracks[tid].kf_vz.update(peaks[pi].world_z - tracks[tid].kf_z.x);

            tracks[tid].matched_count++;
            tracks[tid].missed_count = 0;
            tracks[tid].lifetime++;
            tracks[tid].motion_score = raw_motion_score;

            // State transition
            if (tracks[tid].state == Track::TENTATIVE && tracks[tid].matched_count >= 2) {
                tracks[tid].state = Track::ACTIVE;
                tracks[tid].confidence = 0.9;
            } else if (tracks[tid].state == Track::LOST) {
                tracks[tid].state = Track::ACTIVE;
                tracks[tid].confidence = 0.7;
            }
        }
    }

    // 4. Tạo track mới cho peak không match
    for (int pi = 0; pi < (int)peaks.size(); pi++) {
        if (!peak_matched[pi]) {
            tracker_create_track(peaks[pi].world_x, peaks[pi].world_z);
        }
    }

    // 5. Tăng missed cho track không match
    for (auto& track : tracks) {
        if (track.state != Track::TERMINATED) {
            // Tìm xem track này có được match không
            bool matched = false;
            for (int t = 0; t < (int)tracks.size(); t++) {
                if (track_matched[t] && &tracks[t] == &track) {
                    matched = true;
                    break;
                }
            }
            if (!matched) {
                track.missed_count++;
                track.lifetime++;
                if (track.missed_count >= 3) {
                    track.state = Track::LOST;
                }
                if (track.lifetime > 300) { // 30 giây
                    track.state = Track::TERMINATED;
                }
            }
        }
    }

    // 6. Prune
    tracker_prune_terminated();
}

// ============================================================
// DERIVE KEYPOINTS (COCO-17)
// ============================================================
void CsiWorker::derive_keypoints(Person& person) {
    // Vị trí cơ bản (pixel)
    double base_x = 320.0;
    double base_y = 240.0 - smoothed_motion_score * 8.0;

    // Lean
    double lean_x = std::clamp(features.dominant_freq_hz / 5.0 - 1.0, -1.0, 1.0) * 18.0;

    // Stride (walking effect)
    double stride_x = 0;
    if (current_motion_level >= 2) { // moving or active
        double stride_phase = sin(features.motion_band_power * 0.7 + tick * 0.06);
        stride_x = stride_phase * 20.0 * smoothed_motion_score;
    }

    base_x += stride_x + lean_x * 0.5;

    // Breathing effect
    double breath_amp = std::clamp(features.breathing_band_power * 4.0, 0.0, 12.0);
    double breath_phase = sin(tick * features.dominant_freq_hz * 0.02 * 2.0 * M_PI);

    // Walking swing effect
    double burst = (current_motion_level >= 2) ? 1.0 : 0.3;

    for (int i = 0; i < 17; i++) {
        double dx = KP_OFFSET[i][0];
        double dy = KP_OFFSET[i][1];

        // Breathing effect on torso
        bool is_torso = false;
        for (int t = 0; t < NUM_TORSO; t++) {
            if (TORSO_KP[t] == i) {
                is_torso = true;
                break;
            }
        }
        if (is_torso) {
            double sign_x = (dx > 0) ? 1.0 : (dx < 0) ? -1.0 : 0.0;
            double sign_y = (dy > 0) ? 1.0 : (dy < 0) ? -1.0 : 0.0;
            dx += sign_x * breath_amp * breath_phase * 0.5;
            dy += sign_y * breath_amp * breath_phase * 0.3;
        }

        // Walking effect on extremities
        bool is_extremity = false;
        for (int e = 0; e < NUM_EXTREMITY; e++) {
            if (EXTREMITY_KP[e] == i) {
                is_extremity = true;
                break;
            }
        }
        if (is_extremity && current_motion_level >= 2) {
            double seed = (double)i * 2.399;
            double jx = sin(seed + tick * 0.06) * burst * smoothed_motion_score * 4.0;
            double jy = cos(seed * 1.31) * burst * smoothed_motion_score * 3.0;
            dx += jx;
            dy += jy;
        }

        // Swing effect for elbows, wrists, knees, ankles
        if (i == 7 || i == 9 || i == 13 || i == 15) {
            double swing = -sin(features.motion_band_power * 0.7 + tick * 0.06) * 20.0 * smoothed_motion_score;
            if (i == 13 || i == 15) swing *= 1.25; // chân mạnh hơn
            dy += swing;
        }
        if (i == 8 || i == 10 || i == 14 || i == 16) {
            double swing = sin(features.motion_band_power * 0.7 + tick * 0.06) * 20.0 * smoothed_motion_score;
            if (i == 14 || i == 16) swing *= 1.25;
            dy += swing;
        }

        // Noise jitter
        double noise_seed = (double)(person.id * 97 + i * 31);
        double noise_val = std::fmod(std::sin(noise_seed) * 43758.545, 1.0);
        if (noise_val < 0) noise_val = -noise_val;
        double noise_amp = std::sqrt(features.temporal_variance) * smoothed_motion_score;
        double kp_noise_x = noise_val * noise_amp;
        double kp_noise_y = noise_val * noise_amp * 0.6;

        double final_x = base_x + dx + kp_noise_x;
        double final_y = base_y + dy + kp_noise_y;

        // Confidence
        double conf;
        if (i == 9 || i == 10 || i == 15 || i == 16) {
            conf = 0.85 * (0.7 + 0.3 * features.signal_quality) * (0.85 + 0.15 * noise_val);
        } else {
            conf = 0.85 * (0.88 + 0.12 * std::cos(i * 0.7 + noise_seed));
        }

        person.keypoints[i].x = final_x;
        person.keypoints[i].y = final_y;
        person.keypoints[i].z = lean_x * 0.02;
        person.keypoints[i].confidence = std::clamp(conf, 0.0, 1.0);
    }

    // Bounding box
    double min_x = 1e9, min_y = 1e9, max_x = -1e9, max_y = -1e9;
    for (int i = 0; i < 17; i++) {
        if (person.keypoints[i].confidence > 0) {
            if (person.keypoints[i].x < min_x) min_x = person.keypoints[i].x;
            if (person.keypoints[i].y < min_y) min_y = person.keypoints[i].y;
            if (person.keypoints[i].x > max_x) max_x = person.keypoints[i].x;
            if (person.keypoints[i].y > max_y) max_y = person.keypoints[i].y;
        }
    }

    person.bbox_x = min_x - 10;
    person.bbox_y = min_y - 10;
    person.bbox_w = std::max(max_x - min_x + 20, 80.0);
    person.bbox_h = std::max(max_y - min_y + 20, 160.0);
}

// ============================================================
// WRITE TO RENDER PIPE — gửi khoảng cách từ person đến node này
// ============================================================
void CsiWorker::write_to_render() {
    // Format: [num_persons] (1 byte) + [person data...]
    // Mỗi person: [distance(8) + motion_score(8) + confidence(8)]
    //             + [keypoints: 17*3*8 = 408 bytes]
    //             + [bbox: 4*8 = 32 bytes]

    uint8_t buffer[2048];
    int offset = 0;

    // Xác định tọa độ node hiện tại dựa vào core_id (1, 2, 3)
    double node_x, node_z;
    if (core_id == 1)      { node_x = NODE_1_X; node_z = NODE_1_Z; }
    else if (core_id == 2) { node_x = NODE_2_X; node_z = NODE_2_Z; }
    else                   { node_x = NODE_3_X; node_z = NODE_3_Z; }

    buffer[offset++] = (uint8_t)person_count;

    for (int p = 0; p < person_count && p < 3; p++) {
        // Khoảng cách từ person đến node cụ thể này
        double dx = persons[p].position_x - node_x;
        double dz = persons[p].position_z - node_z;
        double dist = std::sqrt(dx * dx + dz * dz);

        double ms   = persons[p].motion_score;
        double conf = persons[p].confidence;

        memcpy(buffer + offset, &dist, 8); offset += 8;
        memcpy(buffer + offset, &ms,   8); offset += 8;
        memcpy(buffer + offset, &conf, 8); offset += 8;

        // Keypoints: 17 kp × (x, y, confidence)
        for (int k = 0; k < 17; k++) {
            double kx = persons[p].keypoints[k].x;
            double ky = persons[p].keypoints[k].y;
            double kc = persons[p].keypoints[k].confidence;
            memcpy(buffer + offset, &kx, 8); offset += 8;
            memcpy(buffer + offset, &ky, 8); offset += 8;
            memcpy(buffer + offset, &kc, 8); offset += 8;
        }

        // Bounding box
        double bbox[4] = { persons[p].bbox_x, persons[p].bbox_y,
                           persons[p].bbox_w, persons[p].bbox_h };
        memcpy(buffer + offset, bbox, 32); offset += 32;
    }

    if (pipe_fd_to_render >= 0) {
        uint32_t msg_len = (uint32_t)offset;
        write(pipe_fd_to_render, &msg_len, 4);
        write(pipe_fd_to_render, buffer, offset);
    }
}

// ============================================================
// WORKING LOOP
// ============================================================
void CsiWorker::working() {
    csi_packet csi_pkt;
    csi_pkt.node_id = core_id;

    while (true) {
        memset(csi_pkt.beams, 0, sizeof(csi_pkt.beams));
        ssize_t n = read(pipe_fd_from_udp, csi_pkt.beams, sizeof(csi_pkt.beams));

        if (n <= 0) {
            break;
        }
        if (n != sizeof(csi_pkt.beams)) {
            std::cerr << "Error reading from pipe" << std::endl;
            continue;
        }

        tick++;

        // Lưu vào frame buffer
        subcarrier_frame &frame = frame_buffer[head];

        // Tính amplitude và phase
        for (int i = 0; i < 64; i++) {
            frame.subcarriers[i].amp = std::hypot(csi_pkt.beams[i][0], csi_pkt.beams[i][1]);
            frame.subcarriers[i].phase = std::atan2(csi_pkt.beams[i][1], csi_pkt.beams[i][0]);
            frame.amplitude[i] = frame.subcarriers[i].amp;
            frame.phase[i] = frame.subcarriers[i].phase;
        }

        // Unwrap phase
        unwrap_phase(frame);

        head = (head + 1) % BUFFER_SIZE;
        if (count < BUFFER_SIZE) count++;

        // Variance phase
        for (int i = 0; i < 64; i++) {
            phuong_sai[i] = tinh_phuong_sai(i);
        }
        top_K();

        // === FEATURE EXTRACTION ===
        extract_features();

        // === MOTION SCORE ===
        raw_motion_score = compute_raw_motion_score();
        smooth_and_classify();

        // === SIGNAL FIELD ===
        if (current_motion_level > 0) { // Chỉ tạo signal field khi có người
            generate_signal_field();
        } else {
            signal_field.reset();
        }

        // === PERSON COUNTING ===
        person_count = compute_person_count();

        // === TRACKER ===
        tracker_update();

        // === GÁN KẾT QUẢ VÀO PERSONS ===
        // Lưu lại estimate từ heuristic (compute_person_count) để dùng cho fallback
        int estimated_count = person_count;

        // Lấy active tracks và gán vào persons
        int active_count = 0;
        for (const auto& track : tracks) {
            if (track.state == Track::ACTIVE && active_count < 3) {
                persons[active_count].id = track.id;
                persons[active_count].position_x = track.kf_x.x;
                persons[active_count].position_z = track.kf_z.x;
                persons[active_count].motion_score = track.motion_score * 100.0; // scale 0-100 cho UI
                persons[active_count].confidence = track.confidence;

                // Copy keypoints từ track
                for (int k = 0; k < 17; k++) {
                    persons[active_count].keypoints[k] = track.keypoints[k];
                }

                derive_keypoints(persons[active_count]);
                active_count++;
            }
        }
        person_count = active_count;

        // Nếu không có active track nhưng estimated_count > 0 (fallback dùng peak)
        if (active_count == 0 && estimated_count > 0) {
            // Lấy peak đầu tiên làm vị trí
            std::vector<Peak> peaks;
            extract_peaks(peaks, estimated_count);

            for (int p = 0; p < std::min((int)peaks.size(), 3); p++) {
                persons[p].id = p + 1;
                persons[p].position_x = peaks[p].world_x;
                persons[p].position_z = peaks[p].world_z;
                persons[p].motion_score = raw_motion_score * 100.0;
                persons[p].confidence = peaks[p].intensity;
                derive_keypoints(persons[p]);
            }
            person_count = std::min((int)peaks.size(), 3);
        }

        // === GHI VÀO RENDER PIPE ===
        write_to_render();
    }
}