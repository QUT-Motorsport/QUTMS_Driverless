#include "vehicle_dynamics/model.hpp"

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <limits>
#include <stdexcept>

#include "vehicle_dynamics/car.hpp"
#include "vehicle_dynamics/powertrain.hpp"

namespace vehicle_dynamics {

namespace {

struct Weights {
    int k[4];
    double w[4];
    double e(const std::vector<double>& a) const {
        return a[k[0]] * w[0] + a[k[1]] * w[1] + a[k[2]] * w[2] + a[k[3]] * w[3];
    }
};

Weights weights(const CornerTable& t, double zmm, double rack) {
    int nr = static_cast<int>(t.rack.size());
    int iz = bracket(t.z, zmm);
    double tz = (zmm - t.z[iz]) / (t.z[iz + 1] - t.z[iz]);
    int ir = 0, ir1 = 0;
    double tr = 0.0;
    if (nr > 1) {
        ir = bracket(t.rack, rack);
        tr = clamp((rack - t.rack[ir]) / (t.rack[ir + 1] - t.rack[ir]), 0.0, 1.0);
        ir1 = ir + 1;
    }
    return {{iz * nr + ir, iz * nr + ir1, (iz + 1) * nr + ir, (iz + 1) * nr + ir1},
            {(1 - tz) * (1 - tr), (1 - tz) * tr, tz * (1 - tr), tz * tr}};
}

double d_rack(const CornerTable& t, const std::vector<double>& a, const Weights& w) {
    if (t.rack.size() < 2) return 0.0;
    double tz = w.w[2] + w.w[3];
    return ((a[w.k[1]] - a[w.k[0]]) * (1 - tz) + (a[w.k[3]] - a[w.k[2]]) * tz) / (t.rack[1] - t.rack[0]);
}

Vec3 vec(const YAML::Node& n, const std::string& key, const Vec3& def) {
    const YAML::Node v = n[key];
    if (!v || !v.IsSequence() || v.size() != 3) return def;
    return {v[0].as<double>(), v[1].as<double>(), v[2].as<double>()};
}

std::string find_tyre(const std::string& file, const std::vector<std::string>& dirs) {
    namespace fs = std::filesystem;
    for (std::string d : dirs) {
        if (!d.empty() && d[0] == '~') {
            const char* home = std::getenv("HOME");
            d = (home ? home : "") + d.substr(1);
        }
        fs::path p = fs::path(d) / file;
        if (fs::exists(p)) return p.string();
    }
    std::string where;
    for (const auto& d : dirs) where += (where.empty() ? "in " : ", ") + d;
    throw std::runtime_error("tyre file " + file + " not found " + (where.empty() ? "(no tyre folder given)" : where) +
                             ", set QUTMS_TYRE_DIR");
}

}  // namespace

Damper::Damper(const YAML::Node& d) {
    if (!d || !d.IsMap()) return;
    lsb = num(d, "bump", lsb);
    hsb = num(d, "bump_high", hsb);
    kb = num(d, "bump_knee", kb);
    lsr = num(d, "rebound", lsr);
    hsr = num(d, "rebound_high", hsr);
    kr = num(d, "rebound_knee", kr);
}

double Damper::force(double v) const {
    if (v >= 0) return v <= kr ? lsr * v : lsr * kr + hsr * (v - kr);
    double a = -v;
    return -(a <= kb ? lsb * a : lsb * kb + hsb * (a - kb));
}

Model::Model(const YAML::Node& car, const std::string& tyre_dir) {
    name = text(car, "name", text(car, "_name"));
    tables = build_tables(car);
    mass_properties(car);
    load_tyres(car, tyre_dir);
    statics(car);
    setup_powertrain(car);
    setup_springs(car);
    setup_steering(car);
    tc_on = flag(car, "driver_aids.traction_control", true);
    abs_on = flag(car, "driver_aids.abs", true);
    kappa_tc = kappa_abs = num(car, "driver_aids.slip_limit", 0.12);
    tc_ellipse = flag(car, "driver_aids.friction_ellipse", true);
    ell_n = std::max(1.0, num(car, "tyre.ellipse_exponent", 2.0));
}

void Model::mass_properties(const YAML::Node& car) {
    struct Part {
        double m;
        Vec3 at;
        int corner;
        double share;
    };
    std::vector<Part> parts;
    const YAML::Node chassis = car["mass"]["chassis"];
    parts.push_back({num(chassis, "mass", 0), vec(chassis, "cg", {}) * 1000, -1, 0});
    double rack_m = num(car, "mass.steering_rack", 0);
    for (const char* axle : {"front", "rear"}) {
        if (!flag(car, std::string("suspension.") + axle + ".steered", false)) continue;
        if (rack_m > 0) {
            const YAML::Node hp = car["hardpoints"];
            Vec3 at = 0.5 * (point(hp[std::string(axle) + "_left"], "toe_inner") +
                             point(hp[std::string(axle) + "_right"], "toe_inner"));
            parts.push_back({rack_m, at, -1, 0});
        }
        break;
    }
    for (int i = 0; i < 4; i++) {
        for (const auto& kv : car["parts"][CORNERS[i]]) {
            const YAML::Node p = kv.second;
            double m = num(p, "mass", 0);
            if (m > 0) parts.push_back({m, vec(p, "centre", {}) * 1000, i, num(p, "unsprung_share", 0)});
        }
    }
    M = 0;
    Vec3 mx, smx;
    Wheels unsprung{0, 0, 0, 0};
    for (const auto& p : parts) {
        M += p.m;
        mx = mx + p.at * p.m;
        smx = smx + p.at * (p.m * (1 - p.share));
        if (p.corner >= 0) unsprung[p.corner] += p.m * p.share;
    }
    cg = mx / M;
    Ms = M - (unsprung[0] + unsprung[1] + unsprung[2] + unsprung[3]);
    scg = smx / Ms;
    const YAML::Node in = chassis["inertia"];
    double ixx = in ? in[0].as<double>() : 18.0, iyy = in ? in[1].as<double>() : 70.0,
           izz = in ? in[2].as<double>() : 80.0;
    for (const auto& p : parts) {
        double mm = p.m * (1 - p.share);
        Vec3 r = (p.at - scg) / 1000;
        ixx += mm * (r.y * r.y + r.z * r.z);
        iyy += mm * (r.x * r.x + r.z * r.z);
        izz += mm * (r.x * r.x + r.y * r.y);
    }
    for (const auto& p : parts) {
        Vec3 r = (p.at - cg) / 1000;
        izz += p.m * p.share * (r.x * r.x + r.y * r.y);
    }
    Ixx = ixx;
    Iyy = iyy;
    Izz = izz;
    Hs = scg.z / 1000;
    for (int i = 0; i < 4; i++) Mw[i] = std::max(0.5, unsprung[i]);
}

void Model::load_tyres(const YAML::Node& car, const std::string& tyre_dir) {
    std::vector<std::string> dirs;
    if (!tyre_dir.empty()) dirs.push_back(tyre_dir);
    if (const char* env = std::getenv("QUTMS_TYRE_DIR")) dirs.push_back(env);
    TyreSettings s;
    s.grip_scale = num(car, "tyre.grip_scale", 1.0);
    s.method = combined_slip(text(car, "tyre.combined_slip", "auto"));
    s.ellipse_n = num(car, "tyre.ellipse_exponent", 2.0);
    s.mu_x_over_mu_y = num(car, "tyre.mu_x_over_mu_y", 0.95);
    s.peak_slip_ratio = num(car, "tyre.peak_slip_ratio", 0.12);
    auto make = [&](const std::string& lat, const std::string& lon) {
        return std::make_shared<Tyre>(
            Tyre::from_files(find_tyre(lat, dirs), lon.empty() ? "" : find_tyre(lon, dirs), s));
    };
    auto front = make(text(car, "tyre.lateral_file"), text(car, "tyre.longitudinal_file"));
    auto rear = front;
    if (!text(car, "tyre.rear_lateral_file").empty())
        rear = make(text(car, "tyre.rear_lateral_file"), text(car, "tyre.rear_longitudinal_file"));
    tyre = {front, front, rear, rear};
    relax = num(car, "tyre.relaxation_length", 0.25);
    rolling = num(car, "tyre.rolling_resistance", 0.015);
    double kt = num(car, "tyre.vertical_stiffness", 0);
    for (int i = 0; i < 4; i++) {
        tan_alpha_ref[i] = std::tan(std::max(rad(1), tyre[i]->alpha_ref));
        Kt[i] = kt > 0 ? kt : tyre[i]->vertical_stiffness;
        Ct[i] = tyre[i]->vertical_damping;
        Iw[i] = num(car, "tyre.wheel_inertia", 0.28);
    }
}

void Model::statics(const YAML::Node& car) {
    for (int i = 0; i < 4; i++) {
        const CornerTable& t = tables.corners[i];
        Weights w = weights(t, 0.0, 0.0);
        cpx0[i] = w.e(t.cpx);
        cpy0[i] = w.e(t.cpy);
        wcz0[i] = w.e(t.wcz);
        Xc[i] = (cpx0[i] - scg.x) / 1000;
        Yc[i] = (cpy0[i] - scg.y) / 1000;
        Rw[i] = wcz0[i] / 1000;
    }
    double xf = 0.5 * (cpx0[0] + cpx0[1]), xr = 0.5 * (cpx0[2] + cpx0[3]);
    double fr = (scg.x - xr) / (xf - xr);
    double wsf = Ms * G * fr, wsr = Ms * G * (1 - fr);
    double lf = (scg.y - cpy0[1]) / (cpy0[0] - cpy0[1]), lr = (scg.y - cpy0[3]) / (cpy0[2] - cpy0[3]);
    Wheels ws{wsf * lf, wsf * (1 - lf), wsr * lr, wsr * (1 - lr)};
    for (int i = 0; i < 4; i++) {
        Fz0[i] = ws[i] + Mw[i] * G;
        Delta0[i] = Fz0[i] / Kt[i];
    }
    const YAML::Node hp = car["hardpoints"];
    double xfront = 0.5 * (point(hp["front_left"], "contact_patch").x + point(hp["front_right"], "contact_patch").x);
    double xrear = 0.5 * (point(hp["rear_left"], "contact_patch").x + point(hp["rear_right"], "contact_patch").x);
    XFront = (xfront - scg.x) / 1000;
    XRear = (xrear - scg.x) / 1000;
    wheelbase = (xfront - xrear) / 1000;
    ClA = num(car, "aero.downforce_area", 0);
    CdA = num(car, "aero.drag_area", 0);
    rho = num(car, "aero.air_density", 1.204);
    Vec3 cop = car["aero"] ? vec(car["aero"], "centre_of_pressure", scg / 1000) * 1000 : scg;
    aero_front = num(car, "aero.front_share", (cop.x - xrear) / (xfront - xrear));
    ZCop = (cop.z - scg.z) / 1000;
    auto torque = [&](const std::string& ax) {
        double r = 0.5 * (num(car, "brakes.disc_diameter_" + ax, 0) - num(car, "brakes.pad_height_" + ax, 0));
        return num(car, "brakes.max_line_pressure", 7e6) * num(car, "brakes.piston_area_" + ax, 0) *
               num(car, "brakes.pad_mu_" + ax, 0) * num(car, "brakes.faces", 2) * r;
    };
    double tot = 2 * torque("front") + 2 * torque("rear"), bias = num(car, "brakes.bias_front", 0.6);
    TbMax = {bias * tot / 2, bias * tot / 2, (1 - bias) * tot / 2, (1 - bias) * tot / 2};
}

void Model::setup_powertrain(const YAML::Node& car) {
    std::string layout = text(car, "powertrain.layout", "rear"), drive = text(car, "powertrain.drive", "hub_motors");
    driven = {layout != "rear", layout != "rear", layout != "front", layout != "front"};
    n_driven = driven[0] + driven[1] + driven[2] + driven[3];
    hub_drive = drive == "hub_motors";
    single_diff = drive == "single_motor_differential";
    motors = num(car, "powertrain.motors", 2);
    table(car, "powertrain.motor_torque", tq_rpm, tq_nm);
    if (tq_rpm.size() < 2) throw std::runtime_error("powertrain.motor_torque needs at least two rows");
    rpm_limit = num(car, "powertrain.rpm_limit", tq_rpm.back());
    ratio = num(car, "powertrain.drive_ratio", 1);
    eff = num(car, "powertrain.drive_efficiency", 0.95);
    power_limit = num(car, "powertrain.power_limit", 80000);
    kt_motor = num(car, "powertrain.motor_kt", 2.03);
    winding_r = num(car, "powertrain.winding_resistance", 0.126);
    inverter_loss = num(car, "powertrain.inverter_loss", 0.02);
    table(car, "powertrain.motor_rotation_loss", loss_rpm, loss_w);
    if (loss_rpm.size() < 2) loss_rpm = {0, 1}, loss_w = {0, 0};
    motor_drag_on = flag(car, "powertrain.motor_drag", true);
    bool limits = num(car, "powertrain.max_phase_current", 0) > 0 || num(car, "powertrain.max_motor_power", 0) > 0 ||
                  num(car, "powertrain.max_dc_current", 0) > 0;
    if (flag(car, "powertrain.electrical_limits", true) && limits) torque_envelope(car, env_rpm, env_nm);
    double rotor = num(car, "powertrain.rotor_inertia", 0);
    for (int i = 0; i < 4; i++)
        if (driven[i]) Iw[i] += rotor * ratio * ratio;
}

void Model::setup_springs(const YAML::Node& car) {
    const char* names[2] = {"front", "rear"};
    for (int a = 0; a < 2; a++) {
        const YAML::Node s = car["suspension"][names[a]];
        Axle& ax = axle_[a];
        // N/mm
        ax.k[0] = num(s, "heave_spring", 0) / 1000;
        ax.k[1] = num(s, "roll_spring", 0) / 1000;
        ax.k[2] = num(s, "corner_spring", 0) / 1000;
        ax.dampers[0] = Damper(s["heave_damper"]);
        ax.dampers[1] = Damper(s["roll_damper"]);
        ax.dampers[2] = Damper(s["corner_damper"]);
        ax.arb = num(s, "anti_roll_bar", 0) / 1000;
        ax.bump = num(s, "bump_stop", 0.035) * 1000;
        ax.droop = num(s, "droop_limit", -0.045) * 1000;
        ax.bump_rate = num(s, "bump_stop_rate", 400000) / 1000;
        ax.L0[0] = ax.L0[1] = ax.preload[0] = ax.preload[1] = 0;
    }
    for (int a = 0; a < 2; a++) {
        Axle& ax = axle_[a];
        int iL = 2 * a, iR = 2 * a + 1;
        double WL = Fz0[iL] - Mw[iL] * G, WR = Fz0[iR] - Mw[iR] * G;
        if (!tables.rockers[a].present) {
            ax.preload[0] = WL;
            ax.preload[1] = WR;
            continue;
        }
        double ln[2], dl[2][2], thl, thr;
        element_geom(a, 0, 0, ln, dl, thl, thr);
        ax.L0[0] = ln[0];
        ax.L0[1] = ln[1];
        double a00 = dl[0][0], a01 = dl[1][0], a10 = dl[0][1], a11 = dl[1][1], det = a00 * a11 - a01 * a10;
        if (std::abs(det) > 1e-12) {
            ax.preload[0] = (-WL * a11 + WR * a01) / det;
            ax.preload[1] = (-WR * a00 + WL * a10) / det;
        }
    }
}

void Model::setup_steering(const YAML::Node& car) {
    max_rack = num(car, "steering.rack_max_travel", 0) * 1000;
    rack_cmd_limit = max_rack * (1 + std::max(0.0, num(car, "steering.lock_overtravel", 0.03)));
    double per_rev = num(car, "steering.rack_travel_per_rev", 0.0879);
    rack_rp = per_rev > 0 ? per_rev / (2 * PI) : 0.014;
    const auto &g = tables.rack_grid, &s = tables.rack_to_steer;
    rack_dof = flag(car, "steering.rack_dof", true) && g.size() > 2 && per_rev > 0 && max_rack > 0;
    if (!rack_dof) return;
    size_t mid = g.size() / 2;
    double d_steer = std::abs((s[mid + 1] - s[mid - 1]) / ((g[mid + 1] - g[mid - 1]) / 1000));
    double rp2 = rack_rp * rack_rp;
    // steering inertia at the rack
    double rack = std::max(0.2, num(car, "mass.steering_rack", 0.5));
    double pinion = std::max(0.0, num(car, "steering.pinion_inertia", 0.001)) / rp2;
    double uprights = 2 * std::max(0.0, num(car, "steering.kingpin_inertia", 0.12)) * d_steer * d_steer;
    rack_mass = rack + pinion + uprights;
    rack_k = std::max(1.0, num(car, "steering.column_stiffness", 300)) / rp2;
    rack_c = std::max(0.0, num(car, "steering.column_damping", 1.3)) / rp2;
    rack_fric = std::max(0.0, num(car, "steering.rack_friction", 200));
    rack_stop_k = 4 * rack_k;
    rack_stop_c = 2 * 0.5 * std::sqrt((rack_stop_k + rack_k) * rack_mass);
}

double Model::rack_command_limit() const { return (rack_dof ? rack_cmd_limit : max_rack) / 1000; }

double Model::steer_for_rack(double rack) const {
    return lin_extrap(rack * 1000, tables.rack_grid, tables.rack_to_steer);
}

double Model::rack_for_steer(double steer) const {
    std::vector<double> s = tables.rack_to_steer, g = tables.rack_grid;
    if (s.back() < s.front()) {
        std::reverse(s.begin(), s.end());
        std::reverse(g.begin(), g.end());
    }
    return lin_extrap(steer, s, g) / 1000;
}

State Model::initial_state(double u, double x, double y, double psi) const {
    State s{};
    s[X] = x;
    s[Y] = y;
    s[PSI] = psi;
    s[U] = u;
    for (int i = 0; i < 4; i++) s[OM + i] = u / Rw[i];
    return s;
}

double Model::motor_rpm(double om) const { return std::abs(om) * ratio * 60 / (2 * PI); }

double Model::max_wheel_torque(int i, double om) const {
    if (!driven[i]) return 0.0;
    double share = single_diff ? motors / n_driven : 1.0;
    double rpm = motor_rpm(om);
    double t = rpm >= rpm_limit ? 0.0 : lin(rpm, tq_rpm, tq_nm);
    if (!env_rpm.empty()) t = std::min(t, lin(rpm, env_rpm, env_nm));
    return t * share * ratio * eff;
}

double Model::motor_drag(int i, double om) const {
    if (!driven[i] || !motor_drag_on || std::abs(om) < 1e-3) return 0.0;
    double share = single_diff ? motors / n_driven : 1.0;
    double rpm = std::max(motor_rpm(om), 2500.0);
    double td = std::max(0.0, lin(rpm, loss_rpm, loss_w)) / (rpm * 2 * PI / 60);
    double d = td * ratio / std::max(0.5, eff) * share;
    return std::abs(om) < 0.5 ? d * om / 0.5 : d * sgn(om);
}

double Model::electrical_power(double pmech, const State& x) const {
    if (pmech <= 0) return 0.0;
    double nm = std::max(1.0, motors), om = 0;
    int n = 0;
    for (int i = 0; i < 4; i++)
        if (driven[i]) om += std::abs(x[OM + i]), n++;
    om /= std::max(1, n);
    double tm = pmech / std::max(1.0, om * ratio) / nm;
    double cur = tm * kt_motor;
    double loss = nm * (1.5 * cur * cur * winding_r + lin(motor_rpm(om), loss_rpm, loss_w));
    return (pmech / eff + loss) * (1 + inverter_loss);
}

void Model::element_geom(int a, double sl, double sr, double ln[2], double dl[2][2], double& thl, double& thr) const {
    const RockerTable& rk = tables.rockers[a];
    auto theta = [&](int side, double z, double& slope) {
        const auto& zs = rk.z;
        const auto& th = rk.theta[side];
        int i = bracket(zs, z);
        slope = (th[i + 1] - th[i]) / (zs[i + 1] - zs[i]);
        return th[i] + slope * (z - zs[i]);
    };
    double dthl, dthr;
    thl = theta(0, sl, dthl);
    thr = theta(1, sr, dthr);
    double c[2] = {std::cos(thl), std::cos(thr)}, s[2] = {std::sin(thl), std::sin(thr)};
    auto at = [&](int side, const Vec3& p0, Vec3& d) {
        const Vec3 &o = rk.piv[side], &k = rk.axis[side];
        Vec3 v = p0 - o;
        Vec3 r = v * c[side] + cross(k, v) * s[side] + k * (dot(k, v) * (1 - c[side]));
        d = cross(k, r);
        return o + r;
    };
    Vec3 dhl, dhr;
    Vec3 hl = at(0, rk.hev[0], dhl), hr = at(1, rk.hev[1], dhr);
    if (!rk.corner_layout) {
        Vec3 drl, drr;
        Vec3 rl = at(0, rk.rol[0], drl), rr = at(1, rk.rol[1], drr);
        Vec3 eh = hl - hr, er = rl - rr;
        ln[0] = norm(eh);
        ln[1] = norm(er);
        eh = eh / ln[0];
        er = er / ln[1];
        dl[0][0] = dot(eh, dhl) * dthl;
        dl[0][1] = -dot(eh, dhr) * dthr;
        dl[1][0] = dot(er, drl) * dthl;
        dl[1][1] = -dot(er, drr) * dthr;
        return;
    }
    Vec3 el = hl - rk.rol[0], er = hr - rk.rol[1];
    ln[0] = norm(el);
    ln[1] = norm(er);
    dl[0][0] = dot(el / ln[0], dhl) * dthl;
    dl[1][1] = dot(er / ln[1], dhr) * dthr;
    dl[0][1] = dl[1][0] = 0.0;
}

void Model::axle_forces(int a, double sl, double sr, double vl, double vr, Wheels& Qs, Outputs* o) const {
    const Axle& s = axle_[a];
    int iL = 2 * a, iR = 2 * a + 1;
    double slm = sl * 1000, srm = sr * 1000;
    if (!tables.rockers[a].present) {
        Qs[iL] = -(Fz0[iL] - Mw[iL] * G) - s.k[2] * slm + s.dampers[2].force(-vl);
        Qs[iR] = -(Fz0[iR] - Mw[iR] * G) - s.k[2] * srm + s.dampers[2].force(-vr);
    } else {
        Qs[iL] = Qs[iR] = 0.0;
        double ln[2], dl[2][2], thl, thr;
        element_geom(a, slm, srm, ln, dl, thl, thr);
        bool corner = tables.rockers[a].corner_layout;
        for (int e = 0; e < 2; e++) {
            double k = s.k[corner ? 2 : e];
            const Damper& damper = s.dampers[corner ? 2 : e];
            double vel = dl[e][0] * vl + dl[e][1] * vr;
            double fd = -damper.force(vel);
            double F = k * (s.L0[e] - ln[e]) + s.preload[e] + fd;
            Qs[iL] += F * dl[e][0];
            Qs[iR] += F * dl[e][1];
            if (o) {
                o->element_length[2 * a + e] = ln[e];
                o->element_force[2 * a + e] = F;
                o->damper_force[2 * a + e] = fd;
                o->element_velocity[2 * a + e] = vel;
            }
        }
        if (o) {
            o->rocker_angle[iL] = thl;
            o->rocker_angle[iR] = thr;
        }
    }
    if (s.arb > 0) {
        double fa = 0.5 * s.arb * (slm - srm);
        Qs[iL] -= fa;
        Qs[iR] += fa;
    }
    // bump and droop stops
    for (int i : {iL, iR}) {
        double smm = i == iL ? slm : srm;
        if (smm > s.bump) {
            double d = smm - s.bump;
            Qs[i] -= s.bump_rate * d * (1 + d / 10);
        }
        if (smm < s.droop) Qs[i] += 2000 * (s.droop - smm);
    }
}

void Model::derivative(const State& x, const Controls& c, State& dx, Outputs* o, const Wheels& road) const {
    if (o) *o = Outputs{};
    dx.fill(0.0);
    double u = x[U], v = x[V], r = x[R], psi = x[PSI];
    double Zb = x[Z], Wz = x[W], phi = x[PHI], p = x[P], th = x[THETA], q = x[Q];
    double sphi = std::sin(phi), cphi = std::cos(phi), sth = std::sin(th), cth = std::cos(th);
    Wheels s, sd, Qs{0, 0, 0, 0};
    for (int i = 0; i < 4; i++) {
        s[i] = x[ZW + i] - (Zb - Xc[i] * sth + Yc[i] * sphi);
        sd[i] = x[ZWD + i] - (Wz - Xc[i] * cth * q + Yc[i] * cphi * p);
    }
    axle_forces(0, s[0], s[1], sd[0], sd[1], Qs, o);
    axle_forces(1, s[2], s[3], sd[2], sd[3], Qs, o);
    double cmd_lim = rack_command_limit() * 1000;
    double rack_cmd = clamp(c.rack * 1000, -cmd_lim, cmd_lim);
    double rack = clamp(rack_dof ? x[RACK] : c.rack * 1000, -max_rack, max_rack);
    double rack_q = 0.0;
    double q2 = 0.5 * rho * u * u;
    double drag = q2 * CdA * sgn(u), down = q2 * ClA;
    double throttle = clamp(c.throttle, 0, 1), brake = clamp(c.brake, 0, 1);
    Wheels Td;
    double pmech = 0;
    for (int i = 0; i < 4; i++) {
        Td[i] = throttle * max_wheel_torque(i, x[OM + i]);
        pmech += Td[i] * std::max(0.0, x[OM + i]);
    }
    double plim = power_limit * eff;
    if (pmech > plim && pmech > 0)
        for (double& t : Td) t *= plim / pmech;
    double sum_fx = 0, sum_fy = 0, mz_sum = 0, sum_fb = 0, Mx = 0, My = 0, pm_act = 0;
    Wheels Fz;
    for (int i = 0; i < 4; i++) {
        const CornerTable& ct = tables.corners[i];
        Weights w = weights(ct, s[i] * 1000, ct.steered ? rack : 0.0);
        double nx = w.e(ct.nx), ny = w.e(ct.ny), nz = w.e(ct.nz);
        double cpx = (w.e(ct.cpx) - scg.x) / 1000, cpy = (w.e(ct.cpy) - scg.y) / 1000;
        double dxds = w.e(ct.dcpx), dyds = w.e(ct.dcpy), dwxds = w.e(ct.dwcx);
        bool left = ct.left;
        double delta = heading(nx, ny, left);
        double nz2 = -nx * sth + (ny * sphi + nz * cphi) * cth;
        double camber = -std::asin(clamp(nz2, -1, 1));
        double rz = -Hs - Zb;
        double vcx = u + q * rz - r * cpy + dxds * sd[i];
        double vcy = v + r * cpx - p * rz + dyds * sd[i];
        double rn = std::sqrt(nx * nx + ny * ny);
        double cd = left ? ny / rn : -ny / rn, sdl = left ? -nx / rn : nx / rn;
        double vxw = vcx * cd + vcy * sdl, vyw = -vcx * sdl + vcy * cd;
        double alpha_ss = std::atan2(-vyw, std::max(std::abs(vxw), vmin_lat));
        double alpha = relax > 0 ? x[ALPHA + i] : alpha_ss;
        double fz = std::max(0.0, Kt[i] * (Delta0[i] - (x[ZW + i] - road[i])) - Ct[i] * x[ZWD + i]);
        Fz[i] = fz;
        double Re = Rw[i] - (fz - Fz0[i]) / Kt[i];
        double om = x[OM + i];
        double kappa = clamp((om * Re - vxw) / std::max(std::abs(vxw), vmin_slip), -1, 1);
        double td = Td[i];
        // friction ellipse
        double ell = 1.0;
        if (tc_ellipse) {
            double ra = std::abs(std::tan(alpha)) / tan_alpha_ref[i];
            if (ra >= 1)
                ell = 0.3;
            else
                ell = std::max(0.3, ell_n == 2 ? std::sqrt(1 - ra * ra) : std::pow(1 - std::pow(ra, ell_n), 1 / ell_n));
        }
        double ktc = kappa_tc * ell, kabs = kappa_abs * ell;
        if (tc_on && td > 0 && kappa > ktc) td *= std::max(0.0, 1 - (kappa - ktc) / 0.04);
        double tb = brake * TbMax[i];
        if (abs_on && tb > 0 && kappa < -kabs) tb *= std::max(0.0, 1 - (-kappa - kabs) / 0.04);
        pm_act += td * std::max(0.0, om);
        double fx, fy, mz;
        tyre[i]->vehicle_forces(left, kappa, alpha, camber, fz, fx, fy, mz);
        double fxb = fx * cd - fy * sdl, fyb = fx * sdl + fy * cd;
        if (ct.steered) {
            double dX = d_rack(ct, ct.cpx, w), dY = d_rack(ct, ct.cpy, w), dZ = d_rack(ct, ct.cpz, w);
            double dnx = d_rack(ct, ct.nx, w), dny = d_rack(ct, ct.ny, w);
            double d_delta = (heading(nx + 0.1 * dnx, ny + 0.1 * dny, left) - delta) / 0.1;
            rack_q += fxb * dX + fyb * dY + fz * dZ + mz * d_delta * 1000;
        }
        double dx_eff = !hub_drive && driven[i] && td > tb ? dwxds : dxds;
        double J = -(fxb * dx_eff + fyb * dyds);
        dx[ZW + i] = x[ZWD + i];
        dx[ZWD + i] = (fz - Mw[i] * G + Qs[i] - J) / Mw[i];
        double rr = rolling * fz * Re * sgn(om);
        double tbs = om > 0.5 ? tb : om < -0.5 ? -tb : tb * om / 0.5;
        dx[OM + i] = (td - tbs - fx * Re - rr - motor_drag(i, om)) / Iw[i];
        dx[ALPHA + i] = relax > 0 ? (std::abs(vxw) + 0.5) / relax * (alpha_ss - x[ALPHA + i]) : 0.0;
        double Fb = -Qs[i] + J;
        sum_fx += fxb;
        sum_fy += fyb;
        mz_sum += cpx * fyb - cpy * fxb + mz;
        sum_fb += Fb;
        Mx += cpy * Fb - rz * fyb;
        My += rz * fxb - cpx * Fb;
        if (o) {
            o->Fz[i] = fz;
            o->Fx[i] = fx;
            o->Fy[i] = fy;
            o->Mz[i] = mz;
            o->alpha[i] = alpha;
            o->kappa[i] = kappa;
            o->camber[i] = camber;
            o->steer[i] = delta;
            o->travel[i] = s[i];
            o->travel_rate[i] = sd[i];
            o->jacking[i] = J;
            o->suspension_force[i] = -Qs[i];
            o->drive_torque[i] = td;
            o->brake_torque[i] = tbs;
            o->Fx_body[i] = fxb;
            o->Fy_body[i] = fyb;
        }
    }
    double ax = (sum_fx - drag) / M, ay = sum_fy / M;
    dx[U] = ax + v * r;
    dx[V] = ay - u * r;
    dx[R] = mz_sum / Izz;
    double cpsi = std::cos(psi), spsi = std::sin(psi);
    dx[X] = u * cpsi - v * spsi;
    dx[Y] = u * spsi + v * cpsi;
    dx[PSI] = r;
    for (int i = 0; i < 4; i++) {
        double rzw = (wcz0[i] - scg.z) / 1000;
        Mx += rzw * Mw[i] * ay;
        My += rzw * (-Mw[i] * ax);
    }
    My += ZCop * (-drag) + XFront * down * aero_front + XRear * down * (1 - aero_front);
    dx[Z] = Wz;
    dx[W] = (sum_fb - Ms * G - down) / Ms;
    dx[PHI] = p;
    dx[P] = Mx / Ixx;
    dx[THETA] = q;
    dx[Q] = My / Iyy;
    double f_col;
    if (rack_dof) {
        double xr = x[RACK], vr = x[RACKV];
        f_col = (rack_k * (rack_cmd - xr) + rack_c * (c.rack_rate * 1000 - vr)) * 1e-3;
        double over = std::abs(xr) - max_rack;
        double f_stop = over > 0 ? -sgn(xr) * rack_stop_k * over * 1e-3 - rack_stop_c * vr * 1e-3 : 0.0;
        dx[RACK] = vr;
        dx[RACKV] = (f_col + rack_q + f_stop - rack_fric * vr * 1e-3) / rack_mass * 1000;
    } else {
        f_col = -rack_q;
    }
    double pe = electrical_power(pm_act, x);
    dx[ENERGY] = pe;
    if (o) {
        o->rack = rack / 1000;
        o->rack_force = rack_q;
        o->steering_torque = f_col * rack_rp;
        o->ax = ax;
        o->ay = ay;
        o->yaw_moment = mz_sum;
        o->beta = std::atan2(v, std::max(std::abs(u), 0.1));
        o->drag = drag;
        o->downforce = down;
        o->power_mech = pm_act;
        o->power_elec = pe;
        double ltf = 0.5 * (Fz[1] - Fz[0]), ltr = 0.5 * (Fz[3] - Fz[2]);
        o->lltd_front =
            std::abs(ltf + ltr) > 0.05 * M * G ? ltf / (ltf + ltr) : std::numeric_limits<double>::quiet_NaN();
    }
}

Model load(const std::string& vehicle, const std::string& tyre_dir) { return Model(load_car(vehicle), tyre_dir); }

}  // namespace vehicle_dynamics
