// Dựng liên kết hình học theo topology + ghép mục tiêu giữa các node.
//
// Khoá ghép là TẦN SỐ NHỊP THỞ vì đó là đại lượng bất biến duy nhất mà mọi node
// cùng quan sát được trên cùng một lồng ngực. Dự án cũ ghép theo chỉ số mảng
// (persons[0] của node A với persons[0] của node B) trong khi mỗi node tự đánh
// số người theo thứ tự riêng của nó -- tức là ghép nhầm một cách hệ thống.
//
// Toạ độ CHỈ được sinh ở đây, và chỉ khi số liên kết đủ ràng buộc bài toán.
#include "fastc/fusion.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numeric>
#include <optional>
#include <utility>
#include <vector>

namespace fastc {

namespace {

// Phần dư tối đa chấp nhận được của nghiệm. Vượt ngưỡng này nghĩa là bộ ba cự
// ly không tương thích về mặt vật lý (đa đường, ghép nhầm người, node lệch vị
// trí hiệu chuẩn) -- thà không có toạ độ còn hơn một điểm sai đầy tự tin, đó
// đúng là thứ dự án cũ trả về vì nó không hề kiểm tra phần dư.
constexpr double kMaxResidualM = 3.0;

// So sánh tuổi an toàn với đồng hồ có thể nhảy lùi.
bool older_than(uint64_t t_ns, uint64_t now_ns, uint64_t limit_ns) {
    return now_ns > t_ns && (now_ns - t_ns) > limit_ns;
}

}  // namespace

// ---------------------------------------------------------------------------
// SiteConfig::build_links
// ---------------------------------------------------------------------------

std::vector<Link> SiteConfig::build_links(
    const std::vector<const TargetObservation*>& obs,
    const std::vector<uint8_t>& node_ids,
    const std::vector<MacAddress>& tx_macs) const {
    std::vector<Link> links;

    const size_t n = std::min({obs.size(), node_ids.size(), tx_macs.size()});
    links.reserve(n);
    if (n == 0) return links;

    const auto find_site = [this](uint8_t want) -> const NodeSite* {
        for (const NodeSite& s : nodes) {
            if (s.id == want) return &s;
        }
        return nullptr;
    };
    const auto find_tx = [this](const MacAddress& want) -> const NodeSite* {
        for (const NodeSite& s : nodes) {
            MacAddress configured{};
            if (!s.mac.empty() && parse_mac(s.mac, &configured) && configured == want)
                return &s;
        }
        return nullptr;
    };

    for (size_t i = 0; i < n; ++i) {
        const TargetObservation* o = obs[i];
        if (o == nullptr) continue;

        // sigma không hữu hạn = kRangeUnavailable: băng thông không cho phép đo
        // cự ly. Liên kết như vậy KHÔNG mang thông tin khoảng cách; bỏ nó đi,
        // tuyệt đối không thay bằng một con số bịa ra.
        if (!std::isfinite(o->path_sigma_m)) continue;
        if (!std::isfinite(o->path_len_m)) continue;

        const NodeSite* rx_site = find_site(node_ids[i]);
        if (rx_site == nullptr) continue;  // node lạ: không biết đặt ở đâu

        Link ln;
        ln.rx = rx_site->pos;

        switch (topology) {
            case Topology::kSharedAp:
                // Một máy phát dùng chung -> ellipsoid tiêu điểm (AP, node).
                if (!ap_mac.empty()) {
                    MacAddress configured{};
                    if (!parse_mac(ap_mac, &configured) || configured != tx_macs[i])
                        continue;
                }
                ln.tx = ap_pos;
                break;

            case Topology::kColocatedTx:
                // TX gắn sát node -> phương trình suy biến gần về mặt cầu.
                if (!rx_site->tx_mac.empty()) {
                    MacAddress configured{};
                    if (!parse_mac(rx_site->tx_mac, &configured) ||
                        configured != tx_macs[i]) continue;
                }
                ln.tx = rx_site->tx_pos;
                break;

            case Topology::kMesh: {
                // TX lấy từ metadata của chính gói CSI. Không được suy theo
                // thứ tự mảng/node: lịch phát mesh có thể đảo tùy chu kỳ.
                const NodeSite* tx_site = find_tx(tx_macs[i]);
                if (tx_site == nullptr) continue;
                ln.tx = tx_site->pos;
                break;
            }
        }

        ln.path_len = static_cast<double>(o->path_len_m);
        // sigma <= 0 sẽ làm trọng số 1/sigma^2 nổ tung trong bộ giải.
        ln.sigma = o->path_sigma_m > 0.0f ? static_cast<double>(o->path_sigma_m) : 1.0;
        links.push_back(ln);
    }

    return links;
}

// ---------------------------------------------------------------------------
// Associator
// ---------------------------------------------------------------------------

Associator::Associator(const SiteConfig& site)
    : site_(site), tracker_(std::make_unique<MultiTargetTracker>()) {}

Associator::~Associator() = default;

void Associator::update(const NodeReport& report, uint64_t now_ns) {
    const MacAddress tx = mac_from_bytes(report.tx_mac);
    for (Slot& s : slots_) {
        if (s.report.node_id == report.node_id &&
            mac_from_bytes(s.report.tx_mac) == tx) {
            s.report = report;
            s.t_ns = now_ns;
            s.valid = true;
            return;
        }
    }
    Slot s;
    s.report = report;
    s.t_ns = now_ns;
    s.valid = true;
    slots_.push_back(s);
}

std::vector<FusedPerson> Associator::fuse(uint64_t now_ns) {
    // 1. Bỏ các slot quá hạn. Node chết phải biến mất khỏi lời giải, chứ không
    // được đóng băng ở giá trị cuối cùng.
    for (Slot& s : slots_) {
        if (s.valid && older_than(s.t_ns, now_ns, stale_ns)) s.valid = false;
    }

    // 2. Gom mọi mục tiêu còn hiệu lực thành ứng viên phẳng.
    struct Cand {
        uint8_t node_id = 0;
        MacAddress tx_mac{};
        const TargetObservation* obs = nullptr;
        double hz = 0.0;
        double conf = 0.0;
        double snr = 0.0;
        uint64_t t_ns = 0;
        bool taken = false;
    };

    std::vector<Cand> cands;
    for (const Slot& s : slots_) {
        if (!s.valid) continue;
        const int nt = std::min<int>(static_cast<int>(s.report.n_targets), kMaxTargets);
        for (int k = 0; k < nt; ++k) {
            const TargetObservation& t = s.report.targets[k];
            // Không có tần số thì không có khoá ghép (ví dụ node đang ở chế độ
            // kMotion): không thể coi là một người.
            if (!std::isfinite(t.breathing_hz) || t.breathing_hz <= 0.0f) continue;

            Cand c;
            c.node_id = s.report.node_id;
            c.tx_mac = mac_from_bytes(s.report.tx_mac);
            c.obs = &t;  // slots_ không đổi kích thước trong hàm này
            c.hz = static_cast<double>(t.breathing_hz);
            c.conf = std::isfinite(t.confidence)
                         ? std::clamp(static_cast<double>(t.confidence), 0.0, 1.0)
                         : 0.0;
            c.snr = std::isfinite(t.snr_db) ? static_cast<double>(t.snr_db) : 0.0;
            c.t_ns = s.t_ns;
            cands.push_back(c);
        }
    }

    // Duyệt tham lam theo độ tin cậy giảm dần: đỉnh chắc chắn nhất được quyền
    // chọn bạn cùng cụm trước.
    std::vector<size_t> order(cands.size());
    std::iota(order.begin(), order.end(), size_t{0});
    std::stable_sort(order.begin(), order.end(), [&cands](size_t a, size_t b) {
        if (cands[a].conf != cands[b].conf) return cands[a].conf > cands[b].conf;
        return cands[a].snr > cands[b].snr;
    });

    std::vector<FusedPerson> out;

    for (size_t seed_i : order) {
        if (cands[seed_i].taken) continue;
        cands[seed_i].taken = true;

        const double seed_hz = cands[seed_i].hz;
        const uint8_t seed_node = cands[seed_i].node_id;
        const MacAddress seed_tx = cands[seed_i].tx_mac;

        // Mỗi LIÊN KẾT (RX,TX) góp nhiều nhất một mục tiêu. Mesh cho phép cùng
        // RX góp nhiều liên kết từ các TX khác nhau.
        struct Pick { uint8_t node_id; MacAddress tx_mac; size_t index; };
        std::vector<Pick> picked;
        for (size_t j = 0; j < cands.size(); ++j) {
            const Cand& c = cands[j];
            if (c.taken || (c.node_id == seed_node && c.tx_mac == seed_tx)) continue;
            const double d = std::fabs(c.hz - seed_hz);
            if (d > match_tolerance_hz) continue;

            auto it = std::find_if(picked.begin(), picked.end(),
                                   [&c](const Pick& p) {
                                       return p.node_id == c.node_id &&
                                              p.tx_mac == c.tx_mac;
                                   });
            if (it == picked.end()) {
                picked.push_back(Pick{c.node_id, c.tx_mac, j});
            } else {
                const Cand& cur = cands[it->index];
                const double d_cur = std::fabs(cur.hz - seed_hz);
                if (d < d_cur || (d == d_cur && c.conf > cur.conf)) it->index = j;
            }
        }

        std::vector<size_t> members;
        members.reserve(picked.size() + 1);
        members.push_back(seed_i);
        for (const Pick& p : picked) {
            cands[p.index].taken = true;
            members.push_back(p.index);
        }

        // Sắp theo node_id để danh sách đóng góp và danh sách liên kết luôn có
        // thứ tự xác định (quan trọng với topology mesh: nó định nghĩa vòng).
        std::sort(members.begin(), members.end(), [&cands](size_t a, size_t b) {
            if (cands[a].node_id != cands[b].node_id)
                return cands[a].node_id < cands[b].node_id;
            return cands[a].tx_mac < cands[b].tx_mac;
        });

        FusedPerson fp;
        double w_sum = 0.0;
        double hz_w_sum = 0.0;
        double hz_sum = 0.0;
        double conf_sum = 0.0;
        double best_snr = -std::numeric_limits<double>::infinity();

        std::vector<const TargetObservation*> obs;
        std::vector<uint8_t> ids;
        std::vector<MacAddress> txs;
        obs.reserve(members.size());
        ids.reserve(members.size());
        txs.reserve(members.size());

        for (size_t m : members) {
            const Cand& c = cands[m];
            w_sum += c.conf;
            hz_w_sum += c.conf * c.hz;
            hz_sum += c.hz;
            conf_sum += c.conf;
            fp.observation_t_ns =
                std::max(fp.observation_t_ns, c.t_ns);
            if (c.snr > best_snr) {
                best_snr = c.snr;
                fp.strongest_node = c.node_id;
            }
            obs.push_back(c.obs);
            ids.push_back(c.node_id);
            txs.push_back(c.tx_mac);
        }

        const double n_mem = static_cast<double>(members.size());
        // Trung bình có trọng số theo độ tin cậy; nếu mọi trọng số bằng 0 thì
        // lùi về trung bình cộng thay vì chia cho 0.
        fp.breathing_hz = w_sum > 0.0 ? hz_w_sum / w_sum : hz_sum / n_mem;
        fp.breathing_bpm = fp.breathing_hz * 60.0;
        fp.contributing_nodes = ids;
        fp.contributing_nodes.erase(
            std::unique(fp.contributing_nodes.begin(), fp.contributing_nodes.end()),
            fp.contributing_nodes.end());
        // Một node đơn độc chỉ là một quan sát chưa được xác nhận chéo, nên bị
        // hạ độ tin cậy đúng một nửa.
        fp.confidence = (conf_sum / n_mem) * std::min(1.0, n_mem / 2.0);

        // 3. Vị trí. Chỉ giải khi số liên kết đủ ràng buộc; dưới ngưỡng đó vẫn
        // để trống và API sẽ báo theo vùng của strongest_node.
        const std::vector<Link> links = site_.build_links(obs, ids, txs);
        std::optional<SolveResult> sol;
        if (links.size() >= 3) {
            sol = solve_position(links, site_.room, site_.room.center());
        } else if (links.size() == 2) {
            Vec3 guess = site_.room.center();
            guess.y = site_.default_chest_height;  // trục y là chiều cao
            sol = solve_position_2d(links, site_.room, site_.default_chest_height, guess);
        }

        if (sol.has_value() && std::isfinite(sol->residual_rms) &&
            sol->residual_rms <= kMaxResidualM && std::isfinite(sol->position.x) &&
            std::isfinite(sol->position.y) && std::isfinite(sol->position.z)) {
            fp.position = sol->position;
            fp.position_rms = sol->residual_rms;
        }

        out.push_back(std::move(fp));
    }

    // 4. Kalman + Hungarian giữ ID/vận tốc qua giao cắt và làm mượt vị trí.
    return tracker_->update(out, now_ns);
}

}  // namespace fastc
