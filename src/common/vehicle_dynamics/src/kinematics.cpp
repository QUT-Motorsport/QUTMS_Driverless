#include "vehicle_dynamics/kinematics.hpp"

#include <Eigen/Dense>
#include <cmath>
#include <functional>
#include <stdexcept>

#include "vehicle_dynamics/car.hpp"

namespace vehicle_dynamics {

const char* const CORNERS[4] = {"front_left", "front_right", "rear_left", "rear_right"};

namespace {

using X6 = std::array<double, 6>;

Mat3 rotvec(double rx, double ry, double rz) {
    double th = std::sqrt(rx * rx + ry * ry + rz * rz);
    if (th < 1e-14) return {Vec3{1, -rz, ry}, Vec3{rz, 1, -rx}, Vec3{-ry, rx, 1}};
    double kx = rx / th, ky = ry / th, kz = rz / th, s = std::sin(th), c = 1 - std::cos(th);
    // rodrigues rotation
    return {Vec3{1 + c * (-ky * ky - kz * kz), -s * kz + c * kx * ky, s * ky + c * kx * kz},
            Vec3{s * kz + c * kx * ky, 1 + c * (-kx * kx - kz * kz), -s * kx + c * ky * kz},
            Vec3{-s * ky + c * kx * kz, s * kx + c * ky * kz, 1 + c * (-kx * kx - ky * ky)}};
}

Vec3 mul(const Mat3& R, const Vec3& v) { return {dot(R[0], v), dot(R[1], v), dot(R[2], v)}; }

Vec3 perp(const Vec3& p, const Vec3& origin, const Vec3& axis) {
    Vec3 d = p - origin;
    return d - axis * dot(d, axis);
}

double angle_about(const Vec3& r0, const Vec3& r1, const Vec3& axis) {
    return std::atan2(dot(cross(r0, r1), axis), dot(r0, r1));
}

double max_abs(const X6& r) {
    double m = 0;
    for (double v : r) m = std::max(m, std::abs(v));
    return m;
}

bool newton(const std::function<X6(const X6&)>& f, X6& x, double tol = 1e-12, int max_iter = 60) {
    X6 r = f(x);
    double nrm = max_abs(r);
    for (int it = 0; it < max_iter; it++) {
        if (nrm < tol) return true;
        Eigen::Matrix<double, 6, 6> J;
        for (int j = 0; j < 6; j++) {
            X6 xp = x;
            double h = 1e-7 * std::max(1.0, std::abs(x[j]));
            xp[j] += h;
            X6 rp = f(xp);
            for (int i = 0; i < 6; i++) J(i, j) = (rp[i] - r[i]) / h;
        }
        Eigen::Matrix<double, 6, 1> rhs;
        for (int i = 0; i < 6; i++) rhs(i) = -r[i];
        Eigen::Matrix<double, 6, 1> dx = J.fullPivLu().solve(rhs);
        if (!dx.allFinite()) return false;
        double lam = 1.0;
        bool accepted = false;
        for (int k = 0; k < 30; k++) {
            X6 xt;
            for (int i = 0; i < 6; i++) xt[i] = x[i] + lam * dx(i);
            X6 rt = f(xt);
            double nt = max_abs(rt);
            if (nt < nrm || nt < tol) {
                x = xt;
                r = rt;
                nrm = nt;
                accepted = true;
                break;
            }
            lam *= 0.5;
        }
        if (!accepted) return nrm < tol * 1e3;
    }
    return nrm < tol * 10;
}

double bisect_root(const std::function<double(double)>& f, double a, double b, double tol = 1e-13) {
    double fa = f(a);
    for (int i = 0; i < 200; i++) {
        double m = 0.5 * (a + b), fm = f(m);
        if (fm == 0 || b - a < tol) return m;
        if ((fm > 0) == (fa > 0)) {
            a = m;
            fa = fm;
        } else {
            b = m;
        }
    }
    return 0.5 * (a + b);
}

double d2(const Vec3& a, const Vec3& b) { return dot(a - b, a - b); }

int nearest_zero(const std::vector<double>& z) {
    int best = 0;
    for (int i = 1; i < static_cast<int>(z.size()); i++)
        if (std::abs(z[i]) < std::abs(z[best])) best = i;
    return best;
}

std::vector<double> linspace(double a, double b, int n) {
    std::vector<double> v(n);
    for (int i = 0; i < n; i++) v[i] = n == 1 ? a : a + (b - a) * i / (n - 1);
    return v;
}

}  // namespace

Vec3 point(const YAML::Node& hp, const std::string& key) {
    const YAML::Node p = hp[key];
    if (!p || !p.IsSequence() || p.size() != 3) throw std::runtime_error("missing hardpoint " + key);
    return Vec3{p[0].as<double>(), p[1].as<double>(), p[2].as<double>()} * 1000.0;
}

Corner::Corner(const YAML::Node& hp, bool left_, bool steered_, const Vec3& axis) : left(left_), steered(steered_) {
    CLF = point(hp, "lower_front");
    CLA = point(hp, "lower_rear");
    CUF = point(hp, "upper_front");
    CUA = point(hp, "upper_rear");
    TIE0 = point(hp, "toe_inner");
    PL = point(hp, "lower_outer");
    PU = point(hp, "upper_outer");
    PS = point(hp, "toe_outer");
    WC = point(hp, "wheel_centre");
    Vec3 cp = point(hp, "contact_patch");
    Vec3 sp = point(hp, "bearing_outer") - point(hp, "bearing_inner");
    SP0 = norm(sp) > 1e-9 ? unit(sp) : Vec3{0, left ? 1.0 : -1.0, 0};
    double R = norm(WC - cp);
    radius = R >= 50 ? R : WC.z > 50 ? WC.z : 207.0;
    rack_axis = axis;
    c0 = (PL + PU + PS + WC) / 4.0;
    // lower front, lower rear, upper front, upper rear, toe link
    d2 = {vehicle_dynamics::d2(PL, CLF), vehicle_dynamics::d2(PL, CLA), vehicle_dynamics::d2(PU, CUF),
          vehicle_dynamics::d2(PU, CUA), vehicle_dynamics::d2(PS, TIE0)};
}

Pose Corner::transform(const X6& x) const {
    Pose u;
    u.x = x;
    u.R = rotvec(x[0], x[1], x[2]);
    u.t = {x[3], x[4], x[5]};
    u.PL = mul(u.R, PL - c0) + c0 + u.t;
    u.PU = mul(u.R, PU - c0) + c0 + u.t;
    u.PS = mul(u.R, PS - c0) + c0 + u.t;
    u.WC = mul(u.R, WC - c0) + c0 + u.t;
    u.SP = mul(u.R, SP0);
    return u;
}

Vec3 Corner::on_upright(const Pose& u, const Vec3& p0) const { return mul(u.R, p0 - c0) + c0 + u.t; }

X6 Corner::residual(const X6& x, double heave, double rack) const {
    Pose u = transform(x);
    Vec3 tie = TIE0 + rack_axis * rack;
    const double L = 1000.0;
    return {(vehicle_dynamics::d2(u.PL, CLF) - d2[0]) / L, (vehicle_dynamics::d2(u.PL, CLA) - d2[1]) / L,
            (vehicle_dynamics::d2(u.PU, CUF) - d2[2]) / L, (vehicle_dynamics::d2(u.PU, CUA) - d2[3]) / L,
            (vehicle_dynamics::d2(u.PS, tie) - d2[4]) / L, u.WC.z - (WC.z + heave)};
}

Pose Corner::solve(double heave, double rack, const X6* x0) const {
    if (!steered) rack = 0.0;
    auto f = [&](const X6& x) { return residual(x, heave, rack); };
    X6 x = x0 ? *x0 : X6{};
    bool ok = newton(f, x);
    if (!ok) {
        x = X6{};
        ok = newton(f, x);
    }
    if (!ok)
        throw std::runtime_error("corner kinematics failed at travel " + std::to_string(heave) + " mm, rack " +
                                 std::to_string(rack) + " mm");
    return transform(x);
}

Vec3 Corner::contact_patch(const Pose& u) const {
    Vec3 n = unit(u.SP), down{0, 0, -1};
    return u.WC + unit(down - n * dot(down, n)) * radius;
}

double Corner::camber_deg(const Pose& u) const { return -deg(std::atan2(u.SP.z, (left ? 1 : -1) * u.SP.y)); }

double Corner::toe_deg(const Pose& u) const { return -deg(std::atan2(u.SP.x, std::abs(u.SP.y))); }

Rocker::Rocker(const Corner* c[2], const YAML::Node hps[2], const std::string& rod_mount, const std::string& layout)
    : corners{c[0], c[1]}, mount(rod_mount), corner_layout(layout != "heave_roll") {
    for (int s = 0; s < 2; s++) {
        piv[s] = point(hps[s], "rocker_front");
        axis[s] = unit(point(hps[s], "rocker_rear") - piv[s]);
        rod_rocker[s] = point(hps[s], "rod_rocker");
        rod_wheel[s] = point(hps[s], "rod_wheel");
        hev[s] = point(hps[s], corner_layout ? "spring_rocker" : "heave_mount");
        rol[s] = point(hps[s], corner_layout ? "spring_chassis" : "roll_mount");
        L0[s] = norm(rod_wheel[s] - rod_rocker[s]);
    }
}

Vec3 Rocker::rotate(int side, const Vec3& p0, double th) const {
    return piv[side] + rodrigues(p0 - piv[side], axis[side], th);
}

Vec3 Rocker::rod_wheel_at(int side, const Pose& u) const {
    const Corner& c = *corners[side];
    const Vec3& p0 = rod_wheel[side];
    if (mount == "upright") return c.on_upright(u, p0);
    if (mount == "lower_wishbone") {
        Vec3 ax = unit(c.CLA - c.CLF);
        double th = angle_about(perp(c.PL, c.CLF, ax), perp(u.PL, c.CLF, ax), ax);
        return c.CLF + rodrigues(p0 - c.CLF, ax, th);
    }
    Vec3 ax = unit(c.CUA - c.CUF);
    double th = angle_about(perp(c.PU, c.CUF, ax), perp(u.PU, c.CUF, ax), ax);
    return c.CUF + rodrigues(p0 - c.CUF, ax, th);
}

double Rocker::theta(int side, const Vec3& wheel_end, double guess) const {
    auto res = [&](double t) { return norm(wheel_end - rotate(side, rod_rocker[side], t)) - L0[side]; };
    for (double br = 0.05; br <= 1.5; br *= 2) {
        double a = guess - br, b = guess + br;
        if (res(a) * res(b) < 0) return bisect_root(res, a, b);
    }
    throw std::runtime_error("rocker angle not found");
}

void Rocker::table(const std::vector<double>& z, std::vector<double>& left, std::vector<double>& right) const {
    int n = static_cast<int>(z.size()), i0 = nearest_zero(z);
    for (int side = 0; side < 2; side++) {
        std::vector<double>& th = side == 0 ? left : right;
        th.assign(n, 0.0);
        // step out from zero so it stays on the same branch
        for (int dir : {1, -1}) {
            X6 x{};
            const X6* guess = nullptr;
            double t = 0.0, zp = 0.0;
            for (int i = dir > 0 ? i0 : i0 - 1; i >= 0 && i < n; i += dir) {
                int steps = std::max(1, static_cast<int>(std::ceil(std::abs(z[i] - zp) / 0.5)));
                for (int k = 1; k <= steps; k++) {
                    double zk = zp + (z[i] - zp) * k / steps;
                    Pose u = corners[side]->solve(zk, 0.0, guess);
                    x = u.x;
                    guess = &x;
                    t = theta(side, rod_wheel_at(side, u), t);
                }
                th[i] = t;
                zp = z[i];
            }
        }
    }
}

namespace {

CornerTable corner_table(const Corner& c, const std::vector<double>& z, const std::vector<double>& rack) {
    CornerTable t;
    t.left = c.left;
    t.steered = c.steered;
    t.radius = c.radius;
    t.z = z;
    t.rack = rack;
    int nz = static_cast<int>(z.size()), nr = static_cast<int>(rack.size()), iz0 = nearest_zero(z);
    std::vector<double>* cols[9] = {&t.nx, &t.ny, &t.nz, &t.cpx, &t.cpy, &t.cpz, &t.wcx, &t.wcy, &t.wcz};
    for (auto* col : cols) col->assign(nz * nr, 0.0);
    for (int ir = 0; ir < nr; ir++) {
        X6 x0 = c.solve(0.0, rack[ir]).x;
        for (int dir : {1, -1}) {
            X6 x = x0;
            for (int iz = dir > 0 ? iz0 : iz0 - 1; iz >= 0 && iz < nz; iz += dir) {
                Pose u = c.solve(z[iz], rack[ir], &x);
                x = u.x;
                int k = iz * nr + ir;
                Vec3 n = unit(u.SP), cp = c.contact_patch(u);
                double v[9] = {n.x, n.y, n.z, cp.x, cp.y, cp.z, u.WC.x, u.WC.y, u.WC.z};
                for (int j = 0; j < 9; j++) (*cols[j])[k] = v[j];
            }
        }
    }
    auto deriv = [&](const std::vector<double>& a, std::vector<double>& d) {
        d.assign(nz * nr, 0.0);
        for (int ir = 0; ir < nr; ir++)
            for (int iz = 0; iz < nz; iz++) {
                int lo = std::max(0, iz - 1), hi = std::min(nz - 1, iz + 1);
                d[iz * nr + ir] = (a[hi * nr + ir] - a[lo * nr + ir]) / (z[hi] - z[lo]);
            }
    };
    deriv(t.cpx, t.dcpx);
    deriv(t.cpy, t.dcpy);
    deriv(t.wcx, t.dwcx);
    Pose u0 = c.solve(0.0, 0.0);
    t.camber0 = c.camber_deg(u0);
    t.toe0 = c.toe_deg(u0);
    return t;
}

}  // namespace

Tables build_tables(const YAML::Node& car, double zmin, double zmax, double dz, int n_rack) {
    const YAML::Node hp = car["hardpoints"];
    double max_rack = std::max(1.0, num(car, "steering.rack_max_travel", 0.0) * 1000.0);
    std::vector<double> z = linspace(zmin, zmax, static_cast<int>(std::lround((zmax - zmin) / dz)) + 1);
    std::vector<double> rz =
        linspace(zmin - 10, zmax + 10, static_cast<int>(std::lround((zmax - zmin + 20) / 0.5)) + 1);
    Tables out;
    const char* axles[2] = {"front", "rear"};
    for (int a = 0; a < 2; a++) {
        std::string axle = axles[a];
        bool steered = flag(car, "suspension." + axle + ".steered", false);
        const YAML::Node hps[2] = {hp[axle + "_left"], hp[axle + "_right"]};
        Vec3 rack_axis = unit(point(hps[0], "toe_inner") - point(hps[1], "toe_inner"));
        Corner cl(hps[0], true, steered, rack_axis), cr(hps[1], false, steered, rack_axis);
        std::vector<double> rack = steered ? linspace(-max_rack, max_rack, n_rack) : std::vector<double>{0.0};
        out.corners[2 * a] = corner_table(cl, z, rack);
        out.corners[2 * a + 1] = corner_table(cr, z, rack);
        bool has_rocker = true;
        for (const char* k : {"rocker_front", "rocker_rear", "rod_rocker", "rod_wheel"}) has_rocker &= bool(hps[0][k]);
        if (has_rocker) {
            const Corner* cs[2] = {&cl, &cr};
            Rocker rk(cs, hps, text(car, "suspension." + axle + ".rod_mount", "upper_wishbone"),
                      text(car, "suspension." + axle + ".springs", "heave_roll"));
            RockerTable& t = out.rockers[a];
            t.present = true;
            t.corner_layout = rk.corner_layout;
            t.z = rz;
            rk.table(rz, t.theta[0], t.theta[1]);
            for (int s = 0; s < 2; s++) {
                t.piv[s] = rk.piv[s];
                t.axis[s] = rk.axis[s];
                t.hev[s] = rk.hev[s];
                t.rol[s] = rk.rol[s];
            }
        }
    }
    const CornerTable &fl = out.corners[0], &fr = out.corners[1];
    if (fl.steered) {
        int nr = static_cast<int>(fl.rack.size()), iz = nearest_zero(z);
        out.rack_grid = fl.rack;
        for (int ir = 0; ir < nr; ir++) {
            int k = iz * nr + ir;
            out.rack_to_steer.push_back(0.5 * (heading(fl.nx[k], fl.ny[k], true) + heading(fr.nx[k], fr.ny[k], false)));
        }
    }
    return out;
}

}  // namespace vehicle_dynamics
