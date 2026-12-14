#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

namespace vehicle_dynamics {

constexpr double G = 9.81;
constexpr double PI = 3.14159265358979323846;

struct Vec3 {
    double x = 0, y = 0, z = 0;
    double& operator[](int i) { return i == 0 ? x : i == 1 ? y : z; }
    double operator[](int i) const { return i == 0 ? x : i == 1 ? y : z; }
};

inline Vec3 operator+(const Vec3& a, const Vec3& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(const Vec3& a, const Vec3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator*(const Vec3& a, double s) { return {a.x * s, a.y * s, a.z * s}; }
inline Vec3 operator*(double s, const Vec3& a) { return a * s; }
inline Vec3 operator/(const Vec3& a, double s) { return {a.x / s, a.y / s, a.z / s}; }
inline double dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline double norm(const Vec3& a) { return std::sqrt(dot(a, a)); }
inline Vec3 unit(const Vec3& a) { return a / norm(a); }

// rotate v by th about k
inline Vec3 rodrigues(const Vec3& v, const Vec3& k, double th) {
    double c = std::cos(th), s = std::sin(th);
    return v * c + cross(k, v) * s + k * (dot(k, v) * (1 - c));
}

inline double clamp(double v, double lo, double hi) { return v < lo ? lo : v > hi ? hi : v; }
inline int sgn(double v) { return v > 0 ? 1 : v < 0 ? -1 : 0; }
inline double deg(double rad) { return rad * 180 / PI; }
inline double rad(double deg) { return deg * PI / 180; }

inline int bracket(const std::vector<double>& xs, double x) {
    int n = static_cast<int>(xs.size());
    int i = static_cast<int>(std::upper_bound(xs.begin(), xs.end(), x) - xs.begin()) - 1;
    return i < 0 ? 0 : i > n - 2 ? n - 2 : i;
}

inline double lin(double x, const std::vector<double>& xs, const std::vector<double>& ys) {
    if (xs.size() == 1) return ys[0];
    if (x <= xs.front()) return ys.front();
    if (x >= xs.back()) return ys.back();
    int i = bracket(xs, x);
    return ys[i] + (ys[i + 1] - ys[i]) * (x - xs[i]) / (xs[i + 1] - xs[i]);
}

inline double lin_extrap(double x, const std::vector<double>& xs, const std::vector<double>& ys) {
    if (xs.size() == 1) return ys[0];
    int i = bracket(xs, x);
    return ys[i] + (ys[i + 1] - ys[i]) * (x - xs[i]) / (xs[i + 1] - xs[i]);
}

}  // namespace vehicle_dynamics
