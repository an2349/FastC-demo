#ifndef FAST_C_CSIWORKER_H
#define FAST_C_CSIWORKER_H

#include <vector>
#include <cstdint>

#include "Protocol.h"
#include "ws_config.h"

// === Cấu trúc Kalman filter đơn giản cho 1 chiều ===
struct Kalman1D {
    double x;       // state: position
    double v;       // state: velocity
    double P;       // covariance
    double Q;       // process noise
    double R;       // measurement noise

    Kalman1D() : x(0), v(0), P(1), Q(0.1), R(0.5) {}

    void predict(double dt = 0.1) {
        x = x + v * dt;
        P = P + Q;
    }

    void update(double z) {
        double K = P / (P + R);
        x = x + K * (z - x);
        P = (1 - K) * P;
    }
};

// === Cấu trúc Signal Field (grid 20×20) ===
struct SignalField {
    static constexpr int GRID = 20;
    double values[GRID][GRID]{};

    void reset() {
        for (int z = 0; z < GRID; z++)
            for (int x = 0; x < GRID; x++)
                values[z][x] = 0.0;
    }
};

// === Cấu trúc Peak ===
struct Peak {
    int x, z;
    double intensity;
    double world_x, world_z; // tọa độ thế giới [m]
};

// === Cấu trúc Keypoint COCO-17 ===
struct Keypoint {
    double x, y, z;
    double confidence;
};

// === Cấu trúc Person ===
struct Person {
    int id;
    double position_x, position_z; // tọa độ thế giới [m]
    double motion_score;
    double confidence;
    Keypoint keypoints[17];

    // bounding box
    double bbox_x, bbox_y, bbox_w, bbox_h;
};

// === Track cho Kalman ===
struct Track {
    int id;
    Kalman1D kf_x, kf_z;   // Kalman cho X và Z
    Kalman1D kf_vx, kf_vz; // Kalman cho vận tốc
    int missed_count;
    int matched_count;
    int lifetime;           // số frame tồn tại
    double confidence;
    Keypoint keypoints[17];
    double motion_score;

    enum State { TENTATIVE, ACTIVE, LOST, TERMINATED };
    State state;

    Track() : id(0), missed_count(0), matched_count(0), lifetime(0),
              confidence(0.5), motion_score(0), state(TENTATIVE) {}
};

class CsiWorker {
    unsigned int core_id;
    int pipe_fd_from_udp;
    int pipe_fd_to_render;

    // === Frame buffer ===
    struct subcarrier_frame {
        csi_subcarrier subcarriers[64];
        double amplitude[64];
        double phase[64];
    };

    std::vector<subcarrier_frame> frame_buffer;
    int head;
    int count;

    // === Feature extraction state ===
    double prev_raw_phase[64];
    double correction[64];
    double phuong_sai[64];
    int top_k[TOP_K];

    // === Amplitude history cho temporal features (100 frame) ===
    double amp_history[100][64];
    int amp_history_idx;
    int amp_history_count;

    // === Features ===
    struct Features {
        double mean_amp;
        double intra_variance;
        double temporal_variance;
        double spectral_power;
        double motion_band_power;
        double breathing_band_power;
        double dominant_freq_hz;
        int change_points;
        double temporal_motion_score;
        double signal_quality;
        double subcarrier_weights[64];
    };
    Features features;

    // === Motion score ===
    double raw_motion_score;
    double smoothed_motion_score;
    double baseline_motion;

    // === Smoothing state ===
    int frame_counter;
    int debounce_counter;
    int current_motion_level;   // 0=absent, 1=still, 2=moving, 3=active
    int debounce_candidate;
    double prev_amp[64];        // frame trước cho temporal motion

    // === Signal Field ===
    SignalField signal_field;

    // === Person tracking ===
    int next_person_id;
    std::vector<Track> tracks;
    Person persons[3];          // max 3 người
    int person_count;

    // === Tick counter ===
    int tick;

    // === Private methods ===

    // Feature extraction
    void compute_subcarrier_weights();
    double compute_mean_amplitude();
    double compute_intra_variance(double mean_amp);
    double compute_temporal_variance();
    double compute_spectral_power();
    double compute_motion_band_power(double mean_amp);
    double compute_breathing_band_power(double mean_amp);
    double compute_dominant_freq();
    int compute_change_points(double mean_amp);
    double compute_temporal_motion_score();
    double compute_signal_quality();
    void extract_features();

    // Motion score
    double compute_raw_motion_score();
    void smooth_and_classify();

    // Signal field
    void generate_signal_field();
    void add_gaussian_blob(double hx, double hz, double weight, double spread);
    void add_background_radial();
    void add_breathing_ring(double breathing_rate);

    // Peak extraction
    void extract_peaks(std::vector<Peak>& peaks, int max_peaks);

    // Person counting
    int compute_person_count();

    // Kalman tracker
    void tracker_update();
    void tracker_predict_all(double dt);
    int tracker_match(double px, double pz);
    void tracker_create_track(double px, double pz);
    void tracker_prune_terminated();

    // Keypoints
    void derive_keypoints(Person& person);

    // Write to render pipe
    void write_to_render();

    // Utilities
    double cell_to_world_x(int ix);
    double cell_to_world_z(int iz);
    subcarrier_frame &get_frame(int i);

    // Phase processing
    void unwrap_phase(subcarrier_frame &frame);
    double tinh_phuong_sai(int subcarrier_idx);
    void top_K();

public:
    CsiWorker(unsigned int core_id, int pipe_fd_from_udp, int pipe_fd_to_render);
    void working();
};

#endif //FAST_C_CSIWORKER_H