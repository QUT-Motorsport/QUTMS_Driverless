// mm, x forward, y left, z up
#pragma once

#include <yaml-cpp/yaml.h>

#include <array>
#include <string>
#include <vector>

#include "vehicle_dynamics/math.hpp"

namespace vehicle_dynamics {

extern const char* const CORNERS[4];

using Mat3 = std::array<Vec3, 3>;

struct Pose {
    std::array<double, 6> x{};  // rotation vector, translation
    Mat3 R{};
    Vec3 t, PL, PU, PS, WC, SP;
};

Vec3 point(const YAML::Node& corner_hardpoints, const std::string& key);

class Corner {
   public:
    Corner(const YAML::Node& hp, bool left, bool steered, const Vec3& rack_axis);
    Pose transform(const std::array<double, 6>& x) const;
    Vec3 on_upright(const Pose& u, const Vec3& p0) const;
    std::array<double, 6> residual(const std::array<double, 6>& x, double heave, double rack) const;
    // heave and rack in mm
    Pose solve(double heave, double rack = 0.0, const std::array<double, 6>* x0 = nullptr) const;
    Vec3 contact_patch(const Pose& u) const;
    double camber_deg(const Pose& u) const;
    double toe_deg(const Pose& u) const;

    bool left, steered;
    Vec3 CLF, CLA, CUF, CUA, TIE0, PL, PU, PS, WC, SP0, c0, rack_axis;
    double radius;
    std::array<double, 5> d2;
};

class Rocker {
   public:
    Rocker(const Corner* corners[2], const YAML::Node hps[2], const std::string& rod_mount, const std::string& layout);
    Vec3 rotate(int side, const Vec3& p0, double th) const;
    Vec3 rod_wheel_at(int side, const Pose& u) const;
    void table(const std::vector<double>& z, std::vector<double>& left, std::vector<double>& right) const;

    const Corner* corners[2];
    std::string mount;
    bool corner_layout;
    Vec3 piv[2], axis[2], rod_rocker[2], rod_wheel[2], hev[2], rol[2];
    double L0[2];

   private:
    double theta(int side, const Vec3& wheel_end, double guess) const;
};

struct CornerTable {
    bool left = true, steered = false;
    double radius = 0;
    std::vector<double> z, rack;  // mm
    // [iz * rack.size() + ir]
    std::vector<double> nx, ny, nz, cpx, cpy, cpz, wcx, wcy, wcz, dcpx, dcpy, dwcx;
    double camber0 = 0, toe0 = 0;  // deg
};

struct RockerTable {
    bool present = false, corner_layout = false;
    std::vector<double> z, theta[2];
    Vec3 piv[2], axis[2], hev[2], rol[2];
};

struct Tables {
    std::array<CornerTable, 4> corners;
    std::array<RockerTable, 2> rockers;
    std::vector<double> rack_grid, rack_to_steer;  // mm, rad
};

inline double heading(double nx, double ny, bool left) { return left ? std::atan2(-nx, ny) : std::atan2(nx, -ny); }

Tables build_tables(const YAML::Node& car, double zmin = -60, double zmax = 70, double dz = 2.5, int n_rack = 21);

}  // namespace vehicle_dynamics
