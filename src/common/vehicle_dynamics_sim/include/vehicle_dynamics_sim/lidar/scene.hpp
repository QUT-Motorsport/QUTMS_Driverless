// cone sizes from the FSG rules
#pragma once

#include <cmath>
#include <cstdint>
#include <vector>

#include "vehicle_dynamics_sim/track.hpp"

namespace vehicle_dynamics_sim::lidar {

struct Vec3 {
    double x = 0, y = 0, z = 0;
};
inline Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator*(double k, Vec3 a) { return {k * a.x, k * a.y, k * a.z}; }
inline double dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 normalised(Vec3 a) {
    double n = std::sqrt(dot(a, a));
    return n > 0 ? (1 / n) * a : a;
}

struct Materials {
    double asphalt = 0.10, asphalt_spread = 0.03;
    double blue = 0.45, yellow = 0.75, orange = 0.70, white = 0.85, black = 0.05;
};

struct ConeShape {
    double base_half = 0.114, base_height = 0.026;
    double body_radius = 0.095, top_radius = 0.022, height = 0.325;
    std::vector<std::pair<double, double>> stripes;
};

inline ConeShape small_cone() {
    ConeShape s;
    s.stripes = {{0.135, 0.215}};
    return s;
}

inline ConeShape large_cone() {
    ConeShape s;
    s.base_half = 0.1425, s.base_height = 0.03;
    s.body_radius = 0.13, s.top_radius = 0.028, s.height = 0.505;
    s.stripes = {{0.20, 0.265}, {0.335, 0.40}};
    return s;
}

enum class ConeKind : uint8_t { Blue, Yellow, Orange, LargeOrange };

struct Cone {
    double x, y, z, yaw;
    ConeKind kind;
};

struct Hit {
    double t = 0;      // m
    double cos_i = 1;  // cosine of incidence angle
    double rho = 0;    // reflectance
};

class Scene {
   public:
    struct Options {
        double undulation = 1.0;
        unsigned seed = 7;
    };

    Scene(const Track& truth, const Options& o, const Materials& m = {});

    double ground(double x, double y) const;
    const std::vector<Cone>& cones() const { return cones_; }
    const ConeShape& shape(ConeKind k) const { return k == ConeKind::LargeOrange ? large_ : small_; }

    bool cast(Vec3 o, Vec3 d, double t_min, double t_max, const std::vector<int>& candidates, Hit& hit) const;
    bool cast_ground(Vec3 o, Vec3 d, double t_max, Hit& hit) const;
    bool cast_cones(Vec3 o, Vec3 d, double t_min, double t_max, const int* idx, int n, Hit& hit) const;

   private:
    bool cast_cone(const Cone& c, Vec3 o, Vec3 d, double t_max, Hit& hit) const;
    double cone_rho(const Cone& c, double z) const;
    double asphalt(double x, double y) const;

    Options o_;
    Materials m_;
    ConeShape small_ = small_cone(), large_ = large_cone();
    std::vector<Cone> cones_;
    double gx0_ = 0, gy0_ = 0, cell_ = 0.5;
    int nx_ = 0, ny_ = 0;
    std::vector<float> height_;
};

}  // namespace vehicle_dynamics_sim::lidar
