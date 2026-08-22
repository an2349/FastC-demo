#include "fastc/fusion.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>
#include <vector>

namespace fastc {
namespace {

constexpr double kInfCost = 1e9;
constexpr double kNsToSec = 1e-9;

bool finite_position(const FusedPerson& p) {
    return p.position.has_value() &&
           std::isfinite(p.position->x) &&
           std::isfinite(p.position->y) &&
           std::isfinite(p.position->z);
}

bool older_than(uint64_t then_ns, uint64_t now_ns, double seconds) {
    if (!(seconds >= 0.0) || !std::isfinite(seconds) || now_ns <= then_ns)
        return false;
    return static_cast<double>(now_ns - then_ns) * kNsToSec > seconds;
}

// Hungarian cho ma trận vuông. assignment[row] = column.
std::vector<size_t> hungarian(
    const std::vector<std::vector<double>>& cost) {
    const size_t n = cost.size();
    if (n == 0) return {};
    std::vector<double> u(n + 1, 0.0), v(n + 1, 0.0);
    std::vector<size_t> p(n + 1, 0), way(n + 1, 0);

    for (size_t i = 1; i <= n; ++i) {
        p[0] = i;
        size_t j0 = 0;
        std::vector<double> minv(n + 1,
                                 std::numeric_limits<double>::infinity());
        std::vector<uint8_t> used(n + 1, 0u);
        do {
            used[j0] = 1u;
            const size_t i0 = p[j0];
            double delta = std::numeric_limits<double>::infinity();
            size_t j1 = 0;
            for (size_t j = 1; j <= n; ++j) {
                if (used[j] != 0) continue;
                const double cur = cost[i0 - 1][j - 1] - u[i0] - v[j];
                if (cur < minv[j]) {
                    minv[j] = cur;
                    way[j] = j0;
                }
                if (minv[j] < delta) {
                    delta = minv[j];
                    j1 = j;
                }
            }
            for (size_t j = 0; j <= n; ++j) {
                if (used[j] != 0) {
                    u[p[j]] += delta;
                    v[j] -= delta;
                } else {
                    minv[j] -= delta;
                }
            }
            j0 = j1;
        } while (p[j0] != 0);

        do {
            const size_t j1 = way[j0];
            p[j0] = p[j1];
            j0 = j1;
        } while (j0 != 0);
    }

    std::vector<size_t> assignment(n, n);
    for (size_t j = 1; j <= n; ++j) {
        if (p[j] != 0) assignment[p[j] - 1] = j - 1;
    }
    return assignment;
}

}  // namespace

struct MultiTargetTracker::Impl {
    struct Track {
        int id = 0;
        bool initialized = false;
        std::array<double, 4> state{};   // x,z,vx,vz
        std::array<double, 16> p{};      // row-major 4x4
        uint64_t state_t_ns = 0;
        uint64_t last_observation_ns = 0;
        double breathing_hz = 0.0;
        FusedPerson last_detection;
    };

    explicit Impl(const TrackerConfig& input) : cfg(input) {
        if (!(cfg.acceleration_sigma_mps2 > 0.0))
            cfg.acceleration_sigma_mps2 = 1.5;
        if (!(cfg.measurement_sigma_floor_m > 0.0))
            cfg.measurement_sigma_floor_m = 0.20;
        if (!(cfg.mahalanobis_gate_sq > 0.0))
            cfg.mahalanobis_gate_sq = 9.21;
        if (!(cfg.breathing_gate_hz > 0.0))
            cfg.breathing_gate_hz = 0.04;
        if (!(cfg.coast_sec >= 0.0)) cfg.coast_sec = 2.0;
        if (!(cfg.stale_sec > cfg.coast_sec))
            cfg.stale_sec = std::max(10.0, cfg.coast_sec + 1.0);
    }

    void predict(Track& track, uint64_t now_ns) const {
        if (!track.initialized) {
            track.state_t_ns = now_ns;
            return;
        }
        if (track.state_t_ns == 0 || now_ns <= track.state_t_ns) {
            track.state_t_ns = std::max(track.state_t_ns, now_ns);
            return;
        }
        const double dt =
            static_cast<double>(now_ns - track.state_t_ns) * kNsToSec;
        track.state[0] += dt * track.state[2];
        track.state[1] += dt * track.state[3];

        const double f[4][4] = {
            {1.0, 0.0, dt, 0.0},
            {0.0, 1.0, 0.0, dt},
            {0.0, 0.0, 1.0, 0.0},
            {0.0, 0.0, 0.0, 1.0},
        };
        std::array<double, 16> fp{};
        std::array<double, 16> next{};
        for (size_t i = 0; i < 4; ++i) {
            for (size_t j = 0; j < 4; ++j) {
                for (size_t k = 0; k < 4; ++k)
                    fp[i * 4 + j] += f[i][k] * track.p[k * 4 + j];
            }
        }
        for (size_t i = 0; i < 4; ++i) {
            for (size_t j = 0; j < 4; ++j) {
                for (size_t k = 0; k < 4; ++k)
                    next[i * 4 + j] += fp[i * 4 + k] * f[j][k];
            }
        }

        const double q = cfg.acceleration_sigma_mps2 *
                         cfg.acceleration_sigma_mps2;
        const double dt2 = dt * dt;
        const double dt3 = dt2 * dt;
        const double dt4 = dt2 * dt2;
        const double q00 = 0.25 * dt4 * q;
        const double q02 = 0.5 * dt3 * q;
        const double q22 = dt2 * q;
        next[0] += q00;
        next[5] += q00;
        next[2] += q02;
        next[8] += q02;
        next[7] += q02;
        next[13] += q02;
        next[10] += q22;
        next[15] += q22;
        track.p = next;
        track.state_t_ns = now_ns;
    }

    double measurement_variance(const FusedPerson& detection) const {
        const double reported =
            std::isfinite(detection.position_rms) &&
                    detection.position_rms > 0.0
                ? detection.position_rms
                : 0.0;
        const double sigma =
            std::max(cfg.measurement_sigma_floor_m, reported);
        return sigma * sigma;
    }

    double mahalanobis(const Track& track,
                       const FusedPerson& detection) const {
        if (!track.initialized || !finite_position(detection))
            return 0.0;
        const double r = measurement_variance(detection);
        const double s00 = track.p[0] + r;
        const double s01 = track.p[1];
        const double s10 = track.p[4];
        const double s11 = track.p[5] + r;
        const double det = s00 * s11 - s01 * s10;
        if (!(det > 1e-12) || !std::isfinite(det)) return kInfCost;
        const double dx = detection.position->x - track.state[0];
        const double dz = detection.position->z - track.state[1];
        const double i00 = s11 / det;
        const double i01 = -s01 / det;
        const double i10 = -s10 / det;
        const double i11 = s00 / det;
        const double d2 =
            dx * (i00 * dx + i01 * dz) +
            dz * (i10 * dx + i11 * dz);
        return std::isfinite(d2) && d2 >= 0.0 ? d2 : kInfCost;
    }

    double association_cost(const Track& track,
                            const FusedPerson& detection) const {
        const bool have_track_hz =
            std::isfinite(track.breathing_hz) && track.breathing_hz > 0.0;
        const bool have_detection_hz =
            std::isfinite(detection.breathing_hz) &&
            detection.breathing_hz > 0.0;
        double breathing_cost = 0.0;
        if (have_track_hz && have_detection_hz) {
            const double delta =
                std::fabs(track.breathing_hz - detection.breathing_hz);
            if (delta > cfg.breathing_gate_hz) return kInfCost;
            const double normalized = delta / cfg.breathing_gate_hz;
            breathing_cost = normalized * normalized;
        } else if (!track.initialized || !finite_position(detection)) {
            return kInfCost;
        }

        const double d2 = mahalanobis(track, detection);
        if (d2 >= kInfCost || d2 > cfg.mahalanobis_gate_sq)
            return kInfCost;
        return d2 + breathing_cost;
    }

    void initialize_position(Track& track,
                             const FusedPerson& detection,
                             uint64_t now_ns) const {
        if (!finite_position(detection)) return;
        track.initialized = true;
        track.state = {detection.position->x, detection.position->z, 0.0, 0.0};
        track.p.fill(0.0);
        const double r = measurement_variance(detection);
        track.p[0] = r;
        track.p[5] = r;
        track.p[10] = 4.0;
        track.p[15] = 4.0;
        track.state_t_ns = now_ns;
    }

    void correct(Track& track, const FusedPerson& detection) const {
        if (!track.initialized || !finite_position(detection)) return;
        const double r = measurement_variance(detection);
        const double s00 = track.p[0] + r;
        const double s01 = track.p[1];
        const double s10 = track.p[4];
        const double s11 = track.p[5] + r;
        const double det = s00 * s11 - s01 * s10;
        if (!(det > 1e-12) || !std::isfinite(det)) return;
        const double inv[2][2] = {
            {s11 / det, -s01 / det},
            {-s10 / det, s00 / det},
        };
        double k[4][2]{};
        for (size_t i = 0; i < 4; ++i) {
            k[i][0] = track.p[i * 4] * inv[0][0] +
                      track.p[i * 4 + 1] * inv[1][0];
            k[i][1] = track.p[i * 4] * inv[0][1] +
                      track.p[i * 4 + 1] * inv[1][1];
        }
        const double innovation[2] = {
            detection.position->x - track.state[0],
            detection.position->z - track.state[1],
        };
        for (size_t i = 0; i < 4; ++i)
            track.state[i] +=
                k[i][0] * innovation[0] + k[i][1] * innovation[1];

        // Joseph form: (I-KH)P(I-KH)' + KRK' giữ P đối xứng/PSD.
        double m[4][4]{};
        for (size_t i = 0; i < 4; ++i) {
            m[i][i] = 1.0;
            m[i][0] -= k[i][0];
            m[i][1] -= k[i][1];
        }
        double mp[4][4]{};
        double next[4][4]{};
        for (size_t i = 0; i < 4; ++i)
            for (size_t j = 0; j < 4; ++j)
                for (size_t q = 0; q < 4; ++q)
                    mp[i][j] += m[i][q] * track.p[q * 4 + j];
        for (size_t i = 0; i < 4; ++i) {
            for (size_t j = 0; j < 4; ++j) {
                for (size_t q = 0; q < 4; ++q)
                    next[i][j] += mp[i][q] * m[j][q];
                next[i][j] +=
                    r * (k[i][0] * k[j][0] + k[i][1] * k[j][1]);
            }
        }
        for (size_t i = 0; i < 4; ++i) {
            for (size_t j = 0; j < 4; ++j) {
                const double symmetric =
                    0.5 * (next[i][j] + next[j][i]);
                track.p[i * 4 + j] = symmetric;
            }
        }
    }

    FusedPerson materialize(const Track& track,
                            FusedPerson detection) const {
        detection.id = track.id;
        if (track.initialized && finite_position(detection)) {
            detection.position->x = track.state[0];
            detection.position->z = track.state[1];
            detection.position_rms =
                std::sqrt(std::max(0.0, 0.5 * (track.p[0] + track.p[5])));
        }
        return detection;
    }

    TrackerConfig cfg;
    std::vector<Track> tracks;
    int next_id = 1;
};

MultiTargetTracker::MultiTargetTracker(const TrackerConfig& cfg)
    : impl_(std::make_unique<Impl>(cfg)) {}
MultiTargetTracker::~MultiTargetTracker() = default;
MultiTargetTracker::MultiTargetTracker(MultiTargetTracker&&) noexcept = default;
MultiTargetTracker& MultiTargetTracker::operator=(
    MultiTargetTracker&&) noexcept = default;

void MultiTargetTracker::reset() {
    impl_->tracks.clear();
    impl_->next_id = 1;
}

std::vector<FusedPerson> MultiTargetTracker::update(
    const std::vector<FusedPerson>& detections, uint64_t now_ns) {
    auto& tracks = impl_->tracks;
    tracks.erase(
        std::remove_if(tracks.begin(), tracks.end(),
                       [&](const Impl::Track& track) {
                           return older_than(track.last_observation_ns, now_ns,
                                             impl_->cfg.stale_sec);
                       }),
        tracks.end());
    for (Impl::Track& track : tracks) impl_->predict(track, now_ns);

    const size_t nt = tracks.size();
    const size_t nd = detections.size();
    const size_t n = nt + nd;
    const double unassigned = impl_->cfg.mahalanobis_gate_sq + 2.0;
    std::vector<std::vector<double>> cost(
        n, std::vector<double>(n, kInfCost));

    for (size_t i = 0; i < nt; ++i) {
        for (size_t j = 0; j < nd; ++j)
            cost[i][j] = impl_->association_cost(tracks[i], detections[j]);
        cost[i][nd + i] = unassigned;
    }
    for (size_t j = 0; j < nd; ++j) {
        cost[nt + j][j] = unassigned;
        for (size_t i = 0; i < nt; ++i) cost[nt + j][nd + i] = 0.0;
    }

    const std::vector<size_t> assignment = hungarian(cost);
    std::vector<int> detection_track(nd, -1);
    std::vector<uint8_t> matched_track(nt, 0u);
    for (size_t i = 0; i < nt; ++i) {
        if (i >= assignment.size()) continue;
        const size_t j = assignment[i];
        if (j < nd && cost[i][j] < kInfCost * 0.5) {
            detection_track[j] = static_cast<int>(i);
            matched_track[i] = 1u;
        }
    }

    std::vector<FusedPerson> out;
    out.reserve(nd + nt);
    for (size_t j = 0; j < nd; ++j) {
        FusedPerson detection = detections[j];
        const uint64_t observation_ns =
            detection.observation_t_ns != 0
                ? detection.observation_t_ns
                : now_ns;
        if (detection_track[j] >= 0) {
            Impl::Track& track =
                tracks[static_cast<size_t>(detection_track[j])];
            if (observation_ns > track.last_observation_ns) {
                if (!track.initialized)
                    impl_->initialize_position(track, detection, now_ns);
                else
                    impl_->correct(track, detection);
                track.last_observation_ns = observation_ns;
                if (std::isfinite(detection.breathing_hz) &&
                    detection.breathing_hz > 0.0) {
                    track.breathing_hz =
                        track.breathing_hz > 0.0
                            ? 0.8 * track.breathing_hz +
                                  0.2 * detection.breathing_hz
                            : detection.breathing_hz;
                }
                track.last_detection = detection;
            }
            out.push_back(impl_->materialize(track, std::move(detection)));
            continue;
        }

        Impl::Track track;
        track.id = impl_->next_id++;
        track.last_observation_ns = observation_ns;
        track.state_t_ns = now_ns;
        track.breathing_hz = detection.breathing_hz;
        track.last_detection = detection;
        impl_->initialize_position(track, detection, now_ns);
        out.push_back(impl_->materialize(track, std::move(detection)));
        tracks.push_back(std::move(track));
    }

    for (size_t i = 0; i < nt; ++i) {
        if (matched_track[i] != 0 || !tracks[i].initialized ||
            older_than(tracks[i].last_observation_ns, now_ns,
                       impl_->cfg.coast_sec)) {
            continue;
        }
        FusedPerson coast = tracks[i].last_detection;
        coast.id = tracks[i].id;
        if (!coast.position) coast.position = Vec3{};
        coast.position->x = tracks[i].state[0];
        coast.position->z = tracks[i].state[1];
        coast.position_rms =
            std::sqrt(std::max(0.0, 0.5 * (tracks[i].p[0] + tracks[i].p[5])));
        const double age =
            now_ns > tracks[i].last_observation_ns
                ? static_cast<double>(now_ns - tracks[i].last_observation_ns) *
                      kNsToSec
                : 0.0;
        const double decay =
            impl_->cfg.coast_sec > 0.0
                ? std::clamp(1.0 - age / impl_->cfg.coast_sec, 0.0, 1.0)
                : 0.0;
        coast.confidence *= decay;
        coast.contributing_nodes.clear();
        out.push_back(std::move(coast));
    }

    std::stable_sort(out.begin(), out.end(),
                     [](const FusedPerson& a, const FusedPerson& b) {
                         return a.confidence > b.confidence;
                     });
    return out;
}

}  // namespace fastc
