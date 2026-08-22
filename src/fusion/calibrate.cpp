// Tự khảo sát hình học node từ khoảng cách LoS đo được (ToF / FTM).
//
// Mục đích: bớt việc đo tay. Người lắp chỉ cần đo chiều cao mỗi node bằng thước
// (dễ và chính xác), còn hình dạng mặt bằng thì để các node tự đo lẫn nhau.
//
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "fastc/fusion.h"

namespace fastc {
namespace {

// Dung sai khi kiểm tra bất đẳng thức tam giác. ToF trên WiFi sai số cỡ vài
// chục cm, nên không được xét quá chặt: chỉ chặn trường hợp vô lý thật sự.
constexpr double kTriangleTolM = 0.05;

bool bad(double v) { return !std::isfinite(v); }

void set_err(std::string* err, const std::string& msg) {
    if (err) *err = msg;
}

}  // namespace

// Suy ra hình học node từ các khoảng cách LoS đo được giữa chúng.
// Ba cạnh xác định hoàn toàn hình dạng tam giác; ToF cho khoảng cách tuyệt
// đối nên tỉ lệ có sẵn. Chỉ còn phải chốt hệ quy chiếu bằng quy ước:
// N1 là gốc, N2 trên trục +X, N3 ở phía +Z.
std::vector<Vec3> self_survey_from_los(const std::vector<double>& d12_d13_d23,
                                       const std::vector<double>& heights,
                                       std::string* err) {
    if (d12_d13_d23.size() != 3) {
        set_err(err, "cần đúng ba khoảng cách LoS: d12, d13, d23");
        return {};
    }
    if (!heights.empty() && heights.size() != 3) {
        set_err(err, "cần đúng ba chiều cao node (hoặc để trống)");
        return {};
    }

    const double d12 = d12_d13_d23[0];
    const double d13 = d12_d13_d23[1];
    const double d23 = d12_d13_d23[2];
    if (bad(d12) || bad(d13) || bad(d23) || d12 <= 0.0 || d13 <= 0.0 || d23 <= 0.0) {
        set_err(err, "khoảng cách LoS phải là số dương hữu hạn");
        return {};
    }

    const double y1 = heights.empty() ? 0.0 : heights[0];
    const double y2 = heights.empty() ? 0.0 : heights[1];
    const double y3 = heights.empty() ? 0.0 : heights[2];
    if (bad(y1) || bad(y2) || bad(y3)) {
        set_err(err, "chiều cao node không hợp lệ");
        return {};
    }

    // ToF đo cự ly nghiêng trong 3D, còn phép dựng tam giác diễn ra trên mặt
    // bằng. Hạ mỗi cạnh về hình chiếu ngang bằng chênh lệch chiều cao đã biết.
    const double dy12 = y1 - y2;
    const double dy13 = y1 - y3;
    const double dy23 = y2 - y3;
    const double h12sq = d12 * d12 - dy12 * dy12;
    const double h13sq = d13 * d13 - dy13 * dy13;
    const double h23sq = d23 * d23 - dy23 * dy23;
    if (h12sq <= 0.0 || h13sq <= 0.0 || h23sq <= 0.0) {
        set_err(err, "khoảng cách LoS nhỏ hơn chênh lệch chiều cao: "
                     "chiều cao hoặc phép đo cự ly sai");
        return {};
    }
    const double h12 = std::sqrt(h12sq);
    const double h13 = std::sqrt(h13sq);
    const double h23 = std::sqrt(h23sq);

    if (h12 + h13 < h23 - kTriangleTolM || h12 + h23 < h13 - kTriangleTolM ||
        h13 + h23 < h12 - kTriangleTolM) {
        set_err(err, "ba cạnh không tạo thành tam giác (vi phạm bất đẳng thức "
                     "tam giác): kiểm tra lại phép đo");
        return {};
    }
    if (h12 < 1e-3) {
        set_err(err, "node 1 và node 2 gần như trùng nhau trên mặt bằng");
        return {};
    }

    // Quy ước hệ quy chiếu: N1 tại gốc, N2 trên trục +X, N3 ở nửa mặt phẳng +Z.
    // Ba cạnh chỉ xác định được hình dạng; phép quay/tịnh tiến/lật là tự do,
    // nên phải chốt bằng quy ước -- tầng trên chỉ cần hình dạng nhất quán.
    const double x3 = (h12sq + h13sq - h23sq) / (2.0 * h12);
    double z3sq = h13sq - x3 * x3;
    if (z3sq < 0.0) {
        // Tam giác suy biến trong sai số đo: ép ba node thẳng hàng.
        if (z3sq < -kTriangleTolM * (2.0 * h13 + kTriangleTolM)) {
            set_err(err, "hình học không nhất quán: không dựng được node 3");
            return {};
        }
        z3sq = 0.0;
    }

    std::vector<Vec3> out;
    out.reserve(3);
    out.emplace_back(0.0, y1, 0.0);
    out.emplace_back(h12, y2, 0.0);
    out.emplace_back(x3, y3, std::sqrt(z3sq));
    return out;
}

// Kiểm tra hình học đã khai báo có khớp với khoảng cách LoS đo được không.
// Trả về sai lệch lớn nhất, mét.
double verify_geometry(const std::vector<Vec3>& declared,
                       const std::vector<double>& measured_d12_d13_d23) {
    if (declared.size() < 3 || measured_d12_d13_d23.size() < 3) {
        return std::numeric_limits<double>::infinity();
    }
    const double pred[3] = {distance(declared[0], declared[1]),
                            distance(declared[0], declared[2]),
                            distance(declared[1], declared[2])};
    double worst = 0.0;
    for (int k = 0; k < 3; ++k) {
        const double m = measured_d12_d13_d23[static_cast<size_t>(k)];
        if (!std::isfinite(m) || !std::isfinite(pred[k])) {
            return std::numeric_limits<double>::infinity();
        }
        worst = std::fmax(worst, std::fabs(pred[k] - m));
    }
    return worst;
}

bool apply_self_survey(SiteConfig* site,
                       const SelfSurveyMeasurements& measurements,
                       std::string* err) {
    if (site == nullptr) {
        set_err(err, "SiteConfig là null");
        return false;
    }
    if (!site->self_survey) return true;
    if (site->nodes.size() != 3) {
        set_err(err, "tự khảo sát cần đúng ba node");
        return false;
    }
    if (measurements.node_los_m.size() != 3) {
        set_err(err, "self_survey=true cần node_los_m=[d12,d13,d23]");
        return false;
    }
    if (!(site->self_survey_threshold_m >= 0.0) ||
        !std::isfinite(site->self_survey_threshold_m)) {
        set_err(err, "ngưỡng tự khảo sát phải là số không âm hữu hạn");
        return false;
    }

    // Hợp đồng phép đo dùng ID 1,2,3, không phụ thuộc thứ tự [[nodes]] trong
    // tệp cấu hình.
    std::array<size_t, 3> order{};
    std::array<bool, 3> found{false, false, false};
    for (size_t i = 0; i < site->nodes.size(); ++i) {
        const uint8_t id = site->nodes[i].id;
        if (id < 1 || id > 3 || found[static_cast<size_t>(id - 1)]) {
            set_err(err, "tự khảo sát cần đúng các node id 1,2,3");
            return false;
        }
        order[static_cast<size_t>(id - 1)] = i;
        found[static_cast<size_t>(id - 1)] = true;
    }
    if (!found[0] || !found[1] || !found[2]) {
        set_err(err, "tự khảo sát cần đúng các node id 1,2,3");
        return false;
    }

    std::vector<double> heights;
    std::vector<Vec3> declared;
    std::vector<Vec3> tx_offsets;
    heights.reserve(3);
    declared.reserve(3);
    tx_offsets.reserve(3);
    for (size_t idx : order) {
        const NodeSite& node = site->nodes[idx];
        heights.push_back(node.pos.y);
        declared.push_back(node.pos);
        tx_offsets.push_back(node.tx_pos - node.pos);
    }

    const std::vector<Vec3> surveyed =
        self_survey_from_los(measurements.node_los_m, heights, err);
    if (surveyed.size() != 3) return false;

    const double mismatch =
        verify_geometry(declared, measurements.node_los_m);
    if (!std::isfinite(mismatch)) {
        set_err(err, "không kiểm tra được hình học node");
        return false;
    }

    if (mismatch > site->self_survey_threshold_m) {
        const Vec3 anchor = declared[0];
        const double dx = declared[1].x - anchor.x;
        const double dz = declared[1].z - anchor.z;
        if (std::hypot(dx, dz) < 1e-6) {
            set_err(err, "node 1 và 2 khai báo trùng nhau trên mặt bằng");
            return false;
        }
        const double angle = std::atan2(dz, dx);
        const double ca = std::cos(angle);
        const double sa = std::sin(angle);
        const double cross = dx * (declared[2].z - anchor.z) -
                             dz * (declared[2].x - anchor.x);
        const double side = cross < 0.0 ? -1.0 : 1.0;

        std::array<Vec3, 3> aligned{};
        for (size_t i = 0; i < 3; ++i) {
            const double sx = surveyed[i].x;
            const double sz = surveyed[i].z * side;
            aligned[i] =
                Vec3(anchor.x + ca * sx - sa * sz, heights[i],
                     anchor.z + sa * sx + ca * sz);
            if (!site->room.contains(aligned[i])) {
                set_err(err, "hình học tự khảo sát đặt node ra ngoài biên phòng");
                return false;
            }
        }
        for (size_t i = 0; i < 3; ++i) {
            NodeSite& node = site->nodes[order[i]];
            node.pos = aligned[i];
            node.tx_pos = node.pos + tx_offsets[i];
        }
    }

    if (!measurements.ap_los_m.empty()) {
        if (measurements.ap_los_m.size() != 3) {
            set_err(err, "ap_los_m phải có đúng ba khoảng cách");
            return false;
        }
        std::vector<Link> links;
        links.reserve(3);
        for (size_t i = 0; i < 3; ++i) {
            const double d = measurements.ap_los_m[i];
            if (!std::isfinite(d) || !(d > 0.0)) {
                set_err(err, "khoảng cách AP-node phải là số dương hữu hạn");
                return false;
            }
            const Vec3& node = site->nodes[order[i]].pos;
            links.push_back(Link{node, node, 2.0 * d, 0.25});
        }

        RoomBounds ap_room = site->room;
        double highest = ap_room.lo.y;
        for (const NodeSite& node : site->nodes)
            highest = std::max(highest, node.pos.y);
        ap_room.lo.y = highest;
        if (!(ap_room.hi.y > ap_room.lo.y)) {
            set_err(err, "không còn miền phía trên node để đặt AP");
            return false;
        }

        Vec3 init = site->ap_known ? site->ap_pos : ap_room.center();
        init.y = std::clamp(init.y, ap_room.lo.y, ap_room.hi.y);
        const std::optional<SolveResult> solved =
            solve_position(links, ap_room, init);
        const double max_residual =
            std::max(0.5, 2.0 * site->self_survey_threshold_m);
        if (!solved || !solved->converged ||
            !std::isfinite(solved->residual_rms) ||
            solved->residual_rms > max_residual) {
            set_err(err, "không giải được vị trí AP nhất quán từ ap_los_m");
            return false;
        }
        site->ap_pos = solved->position;
        site->ap_known = true;
    }

    return true;
}

}  // namespace fastc
