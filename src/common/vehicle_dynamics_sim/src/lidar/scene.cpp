#include "vehicle_dynamics_sim/lidar/scene.hpp"

#include <algorithm>
#include <limits>
#include <random>

namespace vehicle_dynamics_sim::lidar {

namespace {

double hash01(int64_t i, int64_t j, uint64_t seed) {
    uint64_t h =
        seed ^ (static_cast<uint64_t>(i) * 0x9E3779B97F4A7C15ull) ^ (static_cast<uint64_t>(j) * 0xC2B2AE3D27D4EB4Full);
    h ^= h >> 31;
    h *= 0xBF58476D1CE4E5B9ull;
    h ^= h >> 29;
    return static_cast<double>(h >> 11) * (1.0 / 9007199254740992.0);
}

}  // namespace

Scene::Scene(const Track& truth, const Options& o, const Materials& m) : o_(o), m_(m) {
    std::mt19937 rng(o.seed);
    std::uniform_real_distribution<double> turn(0, M_PI / 2);
    auto big = [&](const Point& p) {
        for (const auto& b : truth.big_orange)
            if (std::hypot(b.x - p.x, b.y - p.y) < 1e-3) return true;
        return false;
    };
    for (const auto& p : truth.blue) cones_.push_back({p.x, p.y, 0, turn(rng), ConeKind::Blue});
    for (const auto& p : truth.yellow) cones_.push_back({p.x, p.y, 0, turn(rng), ConeKind::Yellow});
    for (const auto& p : truth.orange)
        cones_.push_back({p.x, p.y, 0, turn(rng), big(p) ? ConeKind::LargeOrange : ConeKind::Orange});

    double x0 = 1e9, y0 = 1e9, x1 = -1e9, y1 = -1e9;
    for (const auto& c : cones_)
        x0 = std::min(x0, c.x), y0 = std::min(y0, c.y), x1 = std::max(x1, c.x), y1 = std::max(y1, c.y);
    if (cones_.empty()) x0 = y0 = -50, x1 = y1 = 50;
    const double pad = 80;
    gx0_ = x0 - pad, gy0_ = y0 - pad;
    nx_ = static_cast<int>((x1 - x0 + 2 * pad) / cell_) + 2;
    ny_ = static_cast<int>((y1 - y0 + 2 * pad) / cell_) + 2;
    struct Wave {
        double kx, ky, amp, phase;
    };
    std::vector<Wave> waves;
    std::uniform_real_distribution<double> ang(0, 2 * M_PI);
    for (auto [len, amp] : {std::pair{40.0, 0.03}, {17.0, 0.015}, {7.0, 0.006}, {3.0, 0.002}}) {
        double a = ang(rng), k = 2 * M_PI / len;
        waves.push_back({k * std::cos(a), k * std::sin(a), amp * o.undulation, ang(rng)});
    }
    height_.assign(static_cast<size_t>(nx_) * ny_, 0.0f);
    for (int j = 0; j < ny_; j++)
        for (int i = 0; i < nx_; i++) {
            double x = gx0_ + i * cell_, y = gy0_ + j * cell_, h = 0;
            for (const auto& w : waves) h += w.amp * std::sin(w.kx * x + w.ky * y + w.phase);
            height_[static_cast<size_t>(j) * nx_ + i] = static_cast<float>(h);
        }
    for (auto& c : cones_) c.z = ground(c.x, c.y);
}

double Scene::ground(double x, double y) const {
    double fx = (x - gx0_) / cell_, fy = (y - gy0_) / cell_;
    if (fx < 0 || fy < 0 || fx >= nx_ - 1 || fy >= ny_ - 1) return 0;
    int i = static_cast<int>(fx), j = static_cast<int>(fy);
    double u = fx - i, v = fy - j;
    const float* r0 = &height_[static_cast<size_t>(j) * nx_ + i];
    const float* r1 = r0 + nx_;
    return (1 - v) * ((1 - u) * r0[0] + u * r0[1]) + v * ((1 - u) * r1[0] + u * r1[1]);
}

double Scene::asphalt(double x, double y) const {
    const double c = 0.3;
    double fx = x / c, fy = y / c;
    int64_t i = static_cast<int64_t>(std::floor(fx)), j = static_cast<int64_t>(std::floor(fy));
    double u = fx - i, v = fy - j;
    double n = (1 - v) * ((1 - u) * hash01(i, j, o_.seed) + u * hash01(i + 1, j, o_.seed)) +
               v * ((1 - u) * hash01(i, j + 1, o_.seed) + u * hash01(i + 1, j + 1, o_.seed));
    return std::max(0.01, m_.asphalt + m_.asphalt_spread * (2 * n - 1));
}

bool Scene::cast_ground(Vec3 o, Vec3 d, double t_max, Hit& hit) const {
    if (d.z >= -1e-6) return false;
    double t = (o.z - ground(o.x, o.y)) / -d.z;
    for (int k = 0; k < 4; k++) {
        double h = ground(o.x + t * d.x, o.y + t * d.y);
        t = (o.z - h) / -d.z;
    }
    if (t <= 0 || t > t_max) return false;
    double x = o.x + t * d.x, y = o.y + t * d.y, e = 0.25;
    double gx = (ground(x + e, y) - ground(x - e, y)) / (2 * e), gy = (ground(x, y + e) - ground(x, y - e)) / (2 * e);
    Vec3 n = normalised({-gx, -gy, 1});
    hit.t = t;
    hit.cos_i = std::abs(dot(n, d));
    hit.rho = asphalt(x, y);
    return true;
}

double Scene::cone_rho(const Cone& c, double z) const {
    const ConeShape& s = shape(c.kind);
    bool stripe = false;
    for (auto [lo, hi] : s.stripes) stripe |= z >= lo && z <= hi;
    switch (c.kind) {
        case ConeKind::Blue:
            return stripe ? m_.white : m_.blue;
        case ConeKind::Yellow:
            return stripe ? m_.black : m_.yellow;
        default:
            return stripe ? m_.white : m_.orange;
    }
}

bool Scene::cast_cone(const Cone& c, Vec3 o, Vec3 d, double t_max, Hit& hit) const {
    const ConeShape& s = shape(c.kind);
    double cy = std::cos(c.yaw), sy = std::sin(c.yaw);
    Vec3 p{o.x - c.x, o.y - c.y, o.z - c.z};
    Vec3 lo{cy * p.x + sy * p.y, -sy * p.x + cy * p.y, p.z};
    Vec3 ld{cy * d.x + sy * d.y, -sy * d.x + cy * d.y, d.z};
    double best = t_max;
    Vec3 n_best;
    double z_best = 0;

    {
        double t0 = 0, t1 = best;
        int axis = -1;
        bool neg = false;
        const double lo_b[3] = {-s.base_half, -s.base_half, 0}, hi_b[3] = {s.base_half, s.base_half, s.base_height};
        const double org[3] = {lo.x, lo.y, lo.z}, dir[3] = {ld.x, ld.y, ld.z};
        bool ok = true;
        for (int a = 0; a < 3 && ok; a++) {
            if (std::abs(dir[a]) < 1e-12) {
                ok = org[a] >= lo_b[a] && org[a] <= hi_b[a];
                continue;
            }
            double ta = (lo_b[a] - org[a]) / dir[a], tb = (hi_b[a] - org[a]) / dir[a];
            bool flip = ta > tb;
            if (flip) std::swap(ta, tb);
            if (ta > t0) t0 = ta, axis = a, neg = !flip;
            t1 = std::min(t1, tb);
            ok = t0 <= t1;
        }
        if (ok && axis >= 0 && t0 > 0 && t0 < best) {
            best = t0;
            n_best = {axis == 0 ? (neg ? -1.0 : 1.0) : 0, axis == 1 ? (neg ? -1.0 : 1.0) : 0,
                      axis == 2 ? (neg ? -1.0 : 1.0) : 0};
            z_best = lo.z + t0 * ld.z;
        }
    }
    {
        double z0 = s.base_height, z1 = s.height;
        double B = (s.top_radius - s.body_radius) / (z1 - z0), A = s.body_radius - B * z0;
        double ra = A + B * lo.z;
        double a = ld.x * ld.x + ld.y * ld.y - B * B * ld.z * ld.z;
        double b = 2 * (lo.x * ld.x + lo.y * ld.y - B * ld.z * ra);
        double cc = lo.x * lo.x + lo.y * lo.y - ra * ra;
        double disc = b * b - 4 * a * cc;
        if (std::abs(a) > 1e-12 && disc >= 0) {
            double q = std::sqrt(disc);
            for (double t : {(-b - q) / (2 * a), (-b + q) / (2 * a)}) {
                if (t <= 1e-6 || t >= best) continue;
                double z = lo.z + t * ld.z;
                if (z < z0 || z > z1 || A + B * z < 0) continue;
                double x = lo.x + t * ld.x, y = lo.y + t * ld.y;
                best = t;
                n_best = normalised({x, y, -B * (A + B * z)});
                z_best = z;
                break;
            }
        }
        if (std::abs(ld.z) > 1e-9) {
            double t = (z1 - lo.z) / ld.z;
            double x = lo.x + t * ld.x, y = lo.y + t * ld.y;
            if (t > 1e-6 && t < best && x * x + y * y <= s.top_radius * s.top_radius) {
                best = t;
                n_best = {0, 0, 1};
                z_best = z1;
            }
        }
    }
    if (best >= t_max) return false;
    hit.t = best;
    hit.cos_i = std::abs(dot(n_best, ld));
    hit.rho = cone_rho(c, z_best);
    return true;
}

bool Scene::cast_cones(Vec3 o, Vec3 d, double t_min, double t_max, const int* idx, int n, Hit& hit) const {
    bool any = false;
    Hit h;
    double best = t_max;
    for (int k = 0; k < n; k++)
        if (cast_cone(cones_[idx[k]], o, d, best, h) && h.t > t_min) best = h.t, hit = h, any = true;
    return any;
}

bool Scene::cast(Vec3 o, Vec3 d, double t_min, double t_max, const std::vector<int>& candidates, Hit& hit) const {
    bool any = false;
    Hit h;
    double best = t_max;
    if (cast_ground(o, d, best, h) && h.t > t_min) best = h.t, hit = h, any = true;
    for (int i : candidates)
        if (cast_cone(cones_[i], o, d, best, h) && h.t > t_min) best = h.t, hit = h, any = true;
    return any;
}

}  // namespace vehicle_dynamics_sim::lidar
