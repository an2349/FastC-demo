// Kiểu hình học cơ bản dùng chung cho toàn hệ thống.
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <vector>

namespace fastc {

struct Vec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    Vec3() = default;
    Vec3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}

    Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }

    double norm() const { return std::sqrt(x * x + y * y + z * z); }
    double norm_sq() const { return x * x + y * y + z * z; }
};

inline double distance(const Vec3& a, const Vec3& b) { return (a - b).norm(); }

// Một liên kết đo: sóng đi TX -> người -> RX.
//
// Đây là trừu tượng hoá trung tâm của hệ thống. Cả ba topology phần cứng đều
// quy về cùng một phương trình  L = |TX-P| + |P-RX|:
//   - tự thu tự phát : tx == rx  -> phương trình suy biến thành mặt cầu
//   - AP riêng       : mọi liên kết dùng chung tx = vị trí AP
//   - mạng lưới      : tx, rx là hai node khác nhau
// Nhờ vậy chỉ cần MỘT bộ giải cho mọi cấu hình.
struct Link {
    Vec3 tx;
    Vec3 rx;
    double path_len = 0.0;  // L đo được, mét
    double sigma = 1.0;     // độ lệch chuẩn của phép đo, mét

    // Độ dài đường đi lý thuyết nếu người ở P.
    double predict(const Vec3& p) const {
        return distance(tx, p) + distance(p, rx);
    }
};

struct RoomBounds {
    Vec3 lo{-6.0, 0.0, -6.0};
    Vec3 hi{6.0, 3.0, 6.0};

    bool contains(const Vec3& p) const {
        return p.x >= lo.x && p.x <= hi.x &&
               p.y >= lo.y && p.y <= hi.y &&
               p.z >= lo.z && p.z <= hi.z;
    }

    Vec3 center() const {
        return {(lo.x + hi.x) * 0.5, (lo.y + hi.y) * 0.5, (lo.z + hi.z) * 0.5};
    }

    Vec3 clamp(const Vec3& p) const {
        return {std::fmin(std::fmax(p.x, lo.x), hi.x),
                std::fmin(std::fmax(p.y, lo.y), hi.y),
                std::fmin(std::fmax(p.z, lo.z), hi.z)};
    }
};

}  // namespace fastc
