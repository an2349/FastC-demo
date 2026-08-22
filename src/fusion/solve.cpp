// Bộ giải vị trí bằng Levenberg-Marquardt.
//
// Chỉ có MỘT bộ giải cho cả ba topology vì mọi phép đo đều quy về cùng một
// phương trình  L = |TX-P| + |P-RX|; mặt cầu chỉ là trường hợp suy biến khi
// tx == rx. Dự án cũ có trilaterate()/bilaterate() riêng và cả hai đều nhận vào
// những con số do chính node bịa ra.
//
// Toàn bộ dữ liệu vào đây đều dẫn xuất từ gói tin mạng, nên mọi giá trị đều
// được kiểm tra hữu hạn trước khi dùng: một NaN lọt vào ma trận chuẩn tắc sẽ
// lan ra toàn bộ nghiệm mà không hề báo lỗi.
#include "fastc/fusion.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace fastc {
namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();

constexpr double kStepTol = 1e-4;      // |dP| dừng lặp, mét
constexpr double kGradTol = 1e-6;      // chuẩn gradient coi như điểm dừng
constexpr double kFocusEps = 1e-9;     // P trùng tiêu điểm -> đạo hàm vô định
constexpr double kLambdaInit = 1e-3;
constexpr double kLambdaMax = 1e12;
constexpr double kLambdaMin = 1e-12;
constexpr int kMaxDamping = 16;        // số lần tăng giảm chấn trong một vòng
constexpr double kSameSolutionTol = 1e-3;  // hai nghiệm gương coi là một
constexpr double kMaxCoord = 1e6;      // vượt ngưỡng này coi như phân kỳ
constexpr double kMinSigma = 1e-6;     // chặn dưới để trọng số không nổ
constexpr double kInsideSlack = 1e-6;  // nới biên phòng khi xét trong/ngoài
constexpr std::size_t kMaxPlanePoints = 64;

// --------------------------------------------------------------------------
// Tiện ích vector
// --------------------------------------------------------------------------

bool finite3(const Vec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

double dot3(const Vec3& a, const Vec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

// Vector đơn vị của d. Khi P trùng tiêu điểm thì gradient thật sự vô định
// (hàm |P-F| không khả vi tại F); trả về một hướng cố định để LM tự đẩy P ra
// khỏi điểm kỳ dị thay vì sinh NaN.
Vec3 unit_or_nudge(const Vec3& d) {
    const double n = d.norm();
    if (!(n > kFocusEps)) return Vec3(1.0, 0.0, 0.0);
    return d * (1.0 / n);
}

// --------------------------------------------------------------------------
// Phép đo đã làm sạch
// --------------------------------------------------------------------------

struct Meas {
    Vec3 tx;
    Vec3 rx;
    double path_len = 0.0;
    double inv_sigma = 1.0;
};

bool in_scale(const Vec3& v) {
    return std::fabs(v.x) <= kMaxCoord && std::fabs(v.y) <= kMaxCoord &&
           std::fabs(v.z) <= kMaxCoord;
}

// Loại bỏ liên kết dị dạng. path_len == 0 nghĩa là "chưa đo được cự ly" theo
// observation.h, đưa vào bộ giải sẽ kéo nghiệm về giữa hai tiêu điểm.
// Toạ độ khổng lồ (kiểu 1e300 do gói tin hỏng) phải loại ở đây: bình phương
// chúng tràn số, làm hàm mục tiêu thành vô cực và kéo cả nghiệm tốt chết chung.
std::vector<Meas> sanitize(const std::vector<Link>& links) {
    std::vector<Meas> out;
    out.reserve(links.size());
    for (const Link& l : links) {
        if (!finite3(l.tx) || !finite3(l.rx)) continue;
        if (!in_scale(l.tx) || !in_scale(l.rx)) continue;
        if (!std::isfinite(l.path_len) || !(l.path_len > 0.0)) continue;
        if (l.path_len > kMaxCoord) continue;
        double sigma = l.sigma;
        if (!std::isfinite(sigma) || !(sigma > 0.0)) sigma = 1.0;
        sigma = std::fmax(sigma, kMinSigma);
        out.push_back(Meas{l.tx, l.rx, l.path_len, 1.0 / sigma});
    }
    return out;
}

// RMS phần dư KHÔNG trọng số, đơn vị mét -- đây là con số người dùng đọc được
// và là tiêu chí loại nghiệm xấu ở tầng trên.
double residual_rms(const std::vector<Meas>& m, const Vec3& p) {
    if (m.empty()) return kInf;
    double acc = 0.0;
    for (const Meas& k : m) {
        const double r = distance(k.tx, p) + distance(p, k.rx) - k.path_len;
        acc += r * r;
    }
    const double rms = std::sqrt(acc / static_cast<double>(m.size()));
    return std::isfinite(rms) ? rms : kInf;
}

// --------------------------------------------------------------------------
// Đại số tuyến tính nhỏ
// --------------------------------------------------------------------------

// Giải hệ đối xứng xác định dương bằng Cholesky. Trả về false khi ma trận
// không xác định dương -- lúc đó vòng lặp LM chỉ việc tăng giảm chấn.
template <std::size_t N>
bool cholesky_solve(std::array<std::array<double, N>, N> a,
                    const std::array<double, N>& b,
                    std::array<double, N>& out) {
    for (std::size_t i = 0; i < N; ++i) {
        for (std::size_t j = 0; j <= i; ++j) {
            double s = a[i][j];
            for (std::size_t k = 0; k < j; ++k) s -= a[i][k] * a[j][k];
            if (i == j) {
                if (!std::isfinite(s) || !(s > 0.0)) return false;
                a[i][i] = std::sqrt(s);
            } else {
                a[i][j] = s / a[j][j];
            }
        }
    }
    std::array<double, N> y{};
    for (std::size_t i = 0; i < N; ++i) {
        double s = b[i];
        for (std::size_t k = 0; k < i; ++k) s -= a[i][k] * y[k];
        y[i] = s / a[i][i];
    }
    for (std::size_t i = N; i-- > 0;) {
        double s = y[i];
        for (std::size_t k = i + 1; k < N; ++k) s -= a[k][i] * out[k];
        out[i] = s / a[i][i];
    }
    for (std::size_t i = 0; i < N; ++i) {
        if (!std::isfinite(out[i])) return false;
    }
    return true;
}

// --------------------------------------------------------------------------
// Vòng lặp Levenberg-Marquardt (dùng chung cho 3D và 2D)
// --------------------------------------------------------------------------

template <std::size_t N>
struct LmOutcome {
    std::array<double, N> x{};
    double cost = kInf;
    int iterations = 0;
    bool converged = false;
    bool ok = false;
};

template <std::size_t N, class Problem>
LmOutcome<N> run_lm(const Problem& prob, const std::array<double, N>& x0, int max_iter) {
    LmOutcome<N> out;
    out.x = x0;

    double cost = prob.cost(out.x);
    if (!std::isfinite(cost)) return out;

    double lambda = kLambdaInit;
    std::array<std::array<double, N>, N> jtj{};
    std::array<double, N> jtr{};
    std::array<double, N> rhs{};
    std::array<double, N> step{};

    for (int it = 0; it < max_iter; ++it) {
        prob.normal(out.x, jtj, jtr);

        double gnorm_sq = 0.0;
        for (std::size_t i = 0; i < N; ++i) gnorm_sq += jtr[i] * jtr[i];
        if (!std::isfinite(gnorm_sq)) break;
        const double gnorm = std::sqrt(gnorm_sq);

        bool accepted = false;
        double dnorm = 0.0;
        for (int t = 0; t < kMaxDamping; ++t) {
            std::array<std::array<double, N>, N> a = jtj;
            for (std::size_t i = 0; i < N; ++i) a[i][i] += lambda;
            for (std::size_t i = 0; i < N; ++i) rhs[i] = -jtr[i];

            if (cholesky_solve<N>(a, rhs, step)) {
                std::array<double, N> xn{};
                double dsq = 0.0;
                for (std::size_t i = 0; i < N; ++i) {
                    xn[i] = out.x[i] + step[i];
                    dsq += step[i] * step[i];
                }
                const double cn = prob.cost(xn);
                if (std::isfinite(cn) && cn < cost) {
                    out.x = xn;
                    cost = cn;
                    dnorm = std::sqrt(dsq);
                    lambda = std::fmax(lambda * 0.1, kLambdaMin);
                    accepted = true;
                    break;
                }
            }
            // Bước tồi hoặc hệ suy biến: tăng giảm chấn, tiến dần về hướng
            // gradient với bước ngắn hơn.
            lambda *= 10.0;
            if (lambda > kLambdaMax) break;
        }

        out.iterations = it + 1;
        if (!accepted) {
            // Không cải thiện được nữa. Chỉ coi là hội tụ nếu thực sự đang ở
            // điểm dừng bậc nhất, không phải vì giảm chấn đã nổ.
            out.converged = (gnorm < kGradTol);
            break;
        }
        if (dnorm < kStepTol) {
            out.converged = true;
            break;
        }
    }

    out.cost = cost;
    out.ok = std::isfinite(cost);
    for (std::size_t i = 0; i < N; ++i) {
        if (!std::isfinite(out.x[i]) || std::fabs(out.x[i]) > kMaxCoord) out.ok = false;
    }
    return out;
}

// --------------------------------------------------------------------------
// Bài toán 3D: ẩn là (x, y, z)
// --------------------------------------------------------------------------

struct Problem3 {
    const std::vector<Meas>* m;

    double cost(const std::array<double, 3>& x) const {
        const Vec3 p(x[0], x[1], x[2]);
        double acc = 0.0;
        for (const Meas& k : *m) {
            const double r =
                (distance(k.tx, p) + distance(p, k.rx) - k.path_len) * k.inv_sigma;
            acc += r * r;
        }
        return std::isfinite(acc) ? acc : kInf;
    }

    // d/dP (|P-tx| + |P-rx|) = unit(P-tx) + unit(P-rx). Giải tích, không sai
    // phân số: rẻ hơn và không có sai số bước.
    void normal(const std::array<double, 3>& x,
                std::array<std::array<double, 3>, 3>& jtj,
                std::array<double, 3>& jtr) const {
        for (std::size_t i = 0; i < 3; ++i) {
            jtr[i] = 0.0;
            for (std::size_t j = 0; j < 3; ++j) jtj[i][j] = 0.0;
        }
        const Vec3 p(x[0], x[1], x[2]);
        for (const Meas& k : *m) {
            const Vec3 u = unit_or_nudge(p - k.tx);
            const Vec3 v = unit_or_nudge(p - k.rx);
            const Vec3 g = u + v;
            const std::array<double, 3> row{g.x * k.inv_sigma,
                                            g.y * k.inv_sigma,
                                            g.z * k.inv_sigma};
            const double r =
                (distance(k.tx, p) + distance(p, k.rx) - k.path_len) * k.inv_sigma;
            for (std::size_t i = 0; i < 3; ++i) {
                jtr[i] += row[i] * r;
                for (std::size_t j = 0; j < 3; ++j) jtj[i][j] += row[i] * row[j];
            }
        }
    }
};

// --------------------------------------------------------------------------
// Bài toán 2D: ẩn là (x, z), y ghim ở chiều cao cho trước
// --------------------------------------------------------------------------

struct Problem2 {
    const std::vector<Meas>* m;
    double height = 0.0;

    double cost(const std::array<double, 2>& x) const {
        const Vec3 p(x[0], height, x[1]);
        double acc = 0.0;
        for (const Meas& k : *m) {
            const double r =
                (distance(k.tx, p) + distance(p, k.rx) - k.path_len) * k.inv_sigma;
            acc += r * r;
        }
        return std::isfinite(acc) ? acc : kInf;
    }

    void normal(const std::array<double, 2>& x,
                std::array<std::array<double, 2>, 2>& jtj,
                std::array<double, 2>& jtr) const {
        for (std::size_t i = 0; i < 2; ++i) {
            jtr[i] = 0.0;
            for (std::size_t j = 0; j < 2; ++j) jtj[i][j] = 0.0;
        }
        const Vec3 p(x[0], height, x[1]);
        for (const Meas& k : *m) {
            const Vec3 u = unit_or_nudge(p - k.tx);
            const Vec3 v = unit_or_nudge(p - k.rx);
            const Vec3 g = u + v;
            const std::array<double, 2> row{g.x * k.inv_sigma, g.z * k.inv_sigma};
            const double r =
                (distance(k.tx, p) + distance(p, k.rx) - k.path_len) * k.inv_sigma;
            for (std::size_t i = 0; i < 2; ++i) {
                jtr[i] += row[i] * r;
                for (std::size_t j = 0; j < 2; ++j) jtj[i][j] += row[i] * row[j];
            }
        }
    }
};

// --------------------------------------------------------------------------
// Mặt phẳng gương
// --------------------------------------------------------------------------

struct Plane {
    Vec3 point;
    Vec3 normal{0.0, 1.0, 0.0};
};

// Trị riêng ma trận đối xứng 3x3 bằng phép quay Jacobi. Vector riêng là các
// CỘT của evec.
void jacobi3(double a[3][3], double eval[3], double evec[3][3]) {
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) evec[i][j] = (i == j) ? 1.0 : 0.0;
    }
    const int pairs[3][2] = {{0, 1}, {0, 2}, {1, 2}};
    const double scale =
        std::fabs(a[0][0]) + std::fabs(a[1][1]) + std::fabs(a[2][2]) + 1e-300;

    for (int sweep = 0; sweep < 32; ++sweep) {
        double off = 0.0;
        for (const auto& pq : pairs) off += a[pq[0]][pq[1]] * a[pq[0]][pq[1]];
        if (std::sqrt(off) <= 1e-14 * scale) break;

        for (const auto& pq : pairs) {
            const int p = pq[0];
            const int q = pq[1];
            const double apq = a[p][q];
            if (std::fabs(apq) <= 1e-18 * scale) continue;

            const double theta = (a[q][q] - a[p][p]) / (2.0 * apq);
            const double sgn = (theta >= 0.0) ? 1.0 : -1.0;
            const double t = sgn / (std::fabs(theta) + std::sqrt(theta * theta + 1.0));
            const double c = 1.0 / std::sqrt(t * t + 1.0);
            const double s = t * c;

            const double app = a[p][p];
            const double aqq = a[q][q];
            a[p][p] = c * c * app - 2.0 * s * c * apq + s * s * aqq;
            a[q][q] = s * s * app + 2.0 * s * c * apq + c * c * aqq;
            a[p][q] = 0.0;
            a[q][p] = 0.0;
            for (int r = 0; r < 3; ++r) {
                if (r == p || r == q) continue;
                const double arp = a[r][p];
                const double arq = a[r][q];
                a[r][p] = c * arp - s * arq;
                a[p][r] = a[r][p];
                a[r][q] = s * arp + c * arq;
                a[q][r] = a[r][q];
            }
            for (int r = 0; r < 3; ++r) {
                const double vrp = evec[r][p];
                const double vrq = evec[r][q];
                evec[r][p] = c * vrp - s * vrq;
                evec[r][q] = s * vrp + c * vrq;
            }
        }
    }
    for (int i = 0; i < 3; ++i) eval[i] = a[i][i];
}

// Khớp bình phương tối thiểu một mặt phẳng qua toàn bộ tiêu điểm (tx và rx).
// Ba liên kết trong 3D luôn cho hai nghiệm đối xứng qua chính mặt phẳng này.
// Khi các điểm suy biến (thẳng hàng hoặc trùng nhau) thì lùi về mặt phẳng nằm
// ngang ở độ cao trung bình của node.
Plane fit_mirror_plane(const std::vector<Meas>& m) {
    std::vector<Vec3> pts;
    pts.reserve(kMaxPlanePoints);
    auto add = [&pts](const Vec3& p) {
        if (pts.size() >= kMaxPlanePoints) return;
        for (const Vec3& q : pts) {
            if ((p - q).norm() < 1e-6) return;  // topology AP chung lặp lại một tx
        }
        pts.push_back(p);
    };
    for (const Meas& k : m) {
        add(k.tx);
        add(k.rx);
    }

    Vec3 centroid;
    for (const Vec3& p : pts) centroid = centroid + p;
    if (!pts.empty()) centroid = centroid * (1.0 / static_cast<double>(pts.size()));

    Plane horizontal;
    horizontal.point = Vec3(centroid.x, centroid.y, centroid.z);
    horizontal.normal = Vec3(0.0, 1.0, 0.0);
    if (pts.size() < 3) return horizontal;

    double cov[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
    for (const Vec3& p : pts) {
        const Vec3 d = p - centroid;
        const double v[3] = {d.x, d.y, d.z};
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) cov[i][j] += v[i] * v[j];
        }
    }

    double eval[3] = {0, 0, 0};
    double evec[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
    jacobi3(cov, eval, evec);

    int lo = 0, mid = 1, hi = 2;
    for (int i = 1; i < 3; ++i) {
        if (eval[i] < eval[lo]) lo = i;
    }
    hi = 0;
    for (int i = 1; i < 3; ++i) {
        if (eval[i] > eval[hi]) hi = i;
    }
    if (lo == hi) return horizontal;  // mọi trị riêng bằng nhau -> vô định
    mid = 3 - lo - hi;

    // Trị riêng giữa ~ 0 nghĩa là các điểm thẳng hàng: vô số mặt phẳng chứa
    // chúng, không dùng làm gương được.
    if (!std::isfinite(eval[hi]) || eval[hi] <= 1e-12 ||
        eval[mid] <= 1e-9 * eval[hi]) {
        return horizontal;
    }

    Vec3 n(evec[0][lo], evec[1][lo], evec[2][lo]);
    const double nn = n.norm();
    if (!(nn > 1e-9) || !finite3(n)) return horizontal;
    n = n * (1.0 / nn);

    Plane pl;
    pl.point = centroid;
    pl.normal = n;
    return pl;
}

// --------------------------------------------------------------------------
// Chuẩn hoá tham số vào
// --------------------------------------------------------------------------

RoomBounds sane_room(const RoomBounds& room) {
    if (!finite3(room.lo) || !finite3(room.hi)) return RoomBounds{};
    RoomBounds out;
    out.lo = Vec3(std::fmin(room.lo.x, room.hi.x),
                  std::fmin(room.lo.y, room.hi.y),
                  std::fmin(room.lo.z, room.hi.z));
    out.hi = Vec3(std::fmax(room.lo.x, room.hi.x),
                  std::fmax(room.lo.y, room.hi.y),
                  std::fmax(room.lo.z, room.hi.z));
    return out;
}

// Xét trong/ngoài phòng có nới biên. Nghiệm nằm đúng trên mặt sàn/tường (rất
// hay gặp khi hình học suy biến) chỉ lệch vài ulp là bị coi là ngoài phòng và
// làm lật hẳn lựa chọn nghiệm gương.
bool inside(const RoomBounds& room, const Vec3& p) {
    return p.x >= room.lo.x - kInsideSlack && p.x <= room.hi.x + kInsideSlack &&
           p.y >= room.lo.y - kInsideSlack && p.y <= room.hi.y + kInsideSlack &&
           p.z >= room.lo.z - kInsideSlack && p.z <= room.hi.z + kInsideSlack;
}

Vec3 sane_start(const Vec3& guess, const RoomBounds& room) {
    if (!finite3(guess)) return room.center();
    if (std::fabs(guess.x) > kMaxCoord || std::fabs(guess.y) > kMaxCoord ||
        std::fabs(guess.z) > kMaxCoord) {
        return room.center();
    }
    return guess;
}

int sane_iter(int max_iter) {
    if (max_iter <= 0) return 1;
    return std::min(max_iter, 10000);
}

// Ứng viên nghiệm sau khi LM chạy xong.
struct Candidate {
    Vec3 p;
    double rms = kInf;
    int iterations = 0;
    bool converged = false;
};

}  // namespace

std::optional<SolveResult> solve_position(const std::vector<Link>& links,
                                          const RoomBounds& room_in,
                                          Vec3 init_guess,
                                          int max_iter) {
    const std::vector<Meas> m = sanitize(links);
    if (m.size() < 3) return std::nullopt;  // 3 ẩn cần ít nhất 3 ràng buộc

    const RoomBounds room = sane_room(room_in);
    const Vec3 start = sane_start(init_guess, room);
    const int iters = sane_iter(max_iter);

    // Hai điểm khởi tạo đối xứng qua mặt phẳng node: nghiệm gương là nghiệm
    // hình học hợp lệ thứ hai, phải tìm ra rồi mới loại được nó.
    const Plane plane = fit_mirror_plane(m);
    const double signed_d = dot3(start - plane.point, plane.normal);
    double offset = 0.5 * (room.hi.y - room.lo.y);
    if (!(offset > 0.25)) offset = 0.25;

    Vec3 guess_a = start;
    Vec3 guess_b;
    if (std::fabs(signed_d) < 1e-3) {
        // Điểm khởi tạo nằm ngay trên mặt phẳng -> soi gương cho ra chính nó.
        const Vec3 base = start - plane.normal * signed_d;
        guess_a = base + plane.normal * offset;
        guess_b = base - plane.normal * offset;
    } else {
        guess_b = start - plane.normal * (2.0 * signed_d);
    }

    const Problem3 prob{&m};
    const LmOutcome<3> ra =
        run_lm<3>(prob, std::array<double, 3>{guess_a.x, guess_a.y, guess_a.z}, iters);
    const LmOutcome<3> rb =
        run_lm<3>(prob, std::array<double, 3>{guess_b.x, guess_b.y, guess_b.z}, iters);

    std::vector<Candidate> cands;
    cands.reserve(2);
    for (const LmOutcome<3>* r : {&ra, &rb}) {
        if (!r->ok) continue;
        const Vec3 p(r->x[0], r->x[1], r->x[2]);
        const double rms = residual_rms(m, p);
        if (!std::isfinite(rms)) continue;
        cands.push_back(Candidate{p, rms, r->iterations, r->converged});
    }
    if (cands.empty()) return std::nullopt;  // phân kỳ hoàn toàn

    // Hai lần chạy về cùng một chỗ: bài toán này không có nghiệm gương thật.
    if (cands.size() == 2 && distance(cands[0].p, cands[1].p) < kSameSolutionTol) {
        if (cands[1].rms < cands[0].rms) cands[0] = cands[1];
        cands.pop_back();
    }

    std::size_t pick = 0;
    bool mirror_rejected = true;
    bool clamp_needed = false;

    if (cands.size() == 1) {
        clamp_needed = !inside(room, cands[0].p);
    } else {
        const bool in0 = inside(room, cands[0].p);
        const bool in1 = inside(room, cands[1].p);
        if (in0 != in1) {
            pick = in0 ? 0u : 1u;
            mirror_rejected = true;  // phòng đã loại được nghiệm ảo
        } else if (in0) {
            // Cả hai đều trong phòng: chọn nghiệm thấp hơn (người ở dưới các
            // node gắn trần) nhưng báo cho tầng trên biết kết quả còn nhập nhằng.
            pick = (cands[0].p.y <= cands[1].p.y) ? 0u : 1u;
            mirror_rejected = false;
        } else {
            // Không nghiệm nào trong phòng: giữ nghiệm khớp số liệu hơn. Khi
            // hai nghiệm khớp ngang nhau (hình học suy biến, cả hai đều đúng)
            // thì lấy nghiệm gần phòng hơn -- kẹp nó vào sẽ ít sai hơn.
            const double tie = 1e-9 + 1e-6 * std::fmax(cands[0].rms, cands[1].rms);
            if (std::fabs(cands[0].rms - cands[1].rms) <= tie) {
                const double d0 = distance(cands[0].p, room.clamp(cands[0].p));
                const double d1 = distance(cands[1].p, room.clamp(cands[1].p));
                pick = (d0 <= d1) ? 0u : 1u;
            } else {
                pick = (cands[0].rms < cands[1].rms) ? 0u : 1u;
            }
            mirror_rejected = false;
            clamp_needed = true;
        }
    }

    SolveResult res;
    res.position = clamp_needed ? room.clamp(cands[pick].p) : cands[pick].p;
    res.residual_rms = residual_rms(m, res.position);  // đo tại nghiệm TRẢ VỀ
    res.iterations = cands[pick].iterations;
    res.converged = cands[pick].converged && std::isfinite(res.residual_rms);
    res.mirror_rejected = mirror_rejected;
    return res;
}

std::optional<SolveResult> solve_position_2d(const std::vector<Link>& links,
                                             const RoomBounds& room_in,
                                             double fixed_height,
                                             Vec3 init_guess,
                                             int max_iter) {
    const std::vector<Meas> m = sanitize(links);
    if (m.size() < 2) return std::nullopt;  // 2 ẩn cần ít nhất 2 ràng buộc

    const RoomBounds room = sane_room(room_in);
    const Vec3 start = sane_start(init_guess, room);
    const int iters = sane_iter(max_iter);

    double height = fixed_height;
    if (!std::isfinite(height)) height = room.center().y;
    height = std::fmin(std::fmax(height, room.lo.y), room.hi.y);

    const Problem2 prob{&m, height};
    const LmOutcome<2> r =
        run_lm<2>(prob, std::array<double, 2>{start.x, start.z}, iters);
    if (!r.ok) return std::nullopt;

    Vec3 p(r.x[0], height, r.x[1]);
    // Chỉ kẹp theo x/z: y do người gọi ghim, không phải ẩn số.
    if (p.x < room.lo.x || p.x > room.hi.x || p.z < room.lo.z || p.z > room.hi.z) {
        p.x = std::fmin(std::fmax(p.x, room.lo.x), room.hi.x);
        p.z = std::fmin(std::fmax(p.z, room.lo.z), room.hi.z);
    }

    const double rms = residual_rms(m, p);
    if (!std::isfinite(rms)) return std::nullopt;

    SolveResult res;
    res.position = p;
    res.residual_rms = rms;
    res.iterations = r.iterations;
    res.converged = r.converged;
    // Bài toán phẳng không có nghiệm gương: mặt phẳng nghiệm đã bị ghim.
    res.mirror_rejected = true;
    return res;
}

}  // namespace fastc
