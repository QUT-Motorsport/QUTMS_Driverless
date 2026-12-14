// 15 dof vehicle model
// SI units, mm in the suspension tables, wheels FL FR RL RR
#pragma once

#include <yaml-cpp/yaml.h>

#include <array>
#include <memory>
#include <string>
#include <vector>

#include "vehicle_dynamics/kinematics.hpp"
#include "vehicle_dynamics/tyre.hpp"

namespace vehicle_dynamics {

enum : int {
    X = 0,
    Y,
    PSI,
    U,            // forward speed
    V,            // lateral speed
    R,            // yaw rate
    Z,            // heave
    W,            // heave rate
    PHI,          // roll
    P,            // roll rate
    THETA,        // pitch
    Q,            // pitch rate
    ZW = 12,      // wheel heights
    ZWD = 16,     // wheel vertical speeds
    OM = 20,      // wheel spins
    ALPHA = 24,   // slip angles
    ENERGY = 28,  // J
    RACK = 29,    // rack travel (mm)
    RACKV = 30,   // rack speed (mm/s)
    N = 31
};

using State = std::array<double, N>;
using Wheels = std::array<double, 4>;

// m, m/s, throttle and brake 0 to 1
struct Controls {
    double rack = 0, rack_rate = 0, throttle = 0, brake = 0;
};

struct Outputs {
    Wheels Fz{}, Fx{}, Fy{}, Mz{}, alpha{}, kappa{}, camber{}, steer{}, travel{}, travel_rate{}, jacking{},
        suspension_force{}, drive_torque{}, brake_torque{}, Fx_body{}, Fy_body{}, rocker_angle{};
    std::array<double, 4> element_length{}, element_force{}, damper_force{}, element_velocity{};
    double rack = 0, rack_force = 0, steering_torque = 0, ax = 0, ay = 0, yaw_moment = 0, beta = 0, drag = 0,
           downforce = 0, power_mech = 0, power_elec = 0, lltd_front = 0;
};

struct Damper {
    Damper() = default;
    explicit Damper(const YAML::Node& d);
    // rebound is positive
    double force(double v) const;
    double lsb = 3000, hsb = 1200, kb = 0.05, lsr = 4500, hsr = 1800, kr = 0.05;
};

class Model {
   public:
    explicit Model(const YAML::Node& car, const std::string& tyre_dir = "");

    void derivative(const State& x, const Controls& c, State& dx, Outputs* o = nullptr,
                    const Wheels& road = {0, 0, 0, 0}) const;
    State initial_state(double u = 0, double x = 0, double y = 0, double psi = 0) const;

    void axle_forces(int axle, double sl, double sr, double vl, double vr, Wheels& Qs, Outputs* o = nullptr) const;
    // rad, + left
    double steer_for_rack(double rack) const;
    double rack_for_steer(double steer) const;
    double rack_command_limit() const;  // m

    std::string name;
    Tables tables;
    double M, Ms, Ixx, Iyy, Izz, Hs, wheelbase, XFront, XRear;
    Vec3 cg, scg;  // mm
    Wheels Mw, Fz0, Delta0, Kt, Ct, Iw, Rw, Xc, Yc, cpx0, cpy0, wcz0, TbMax, tan_alpha_ref;
    std::array<std::shared_ptr<Tyre>, 4> tyre;
    double max_rack = 0, rack_rp = 0, rack_mass = 0;  // mm, m/rad, kg
    bool rack_dof = false;

   private:
    struct Axle {
        double k[3];  // heave, roll, corner, N/mm
        Damper dampers[3];
        double arb, bump, droop, bump_rate;
        double L0[2], preload[2];
    };

    void mass_properties(const YAML::Node& car);
    void load_tyres(const YAML::Node& car, const std::string& tyre_dir);
    void statics(const YAML::Node& car);
    void setup_powertrain(const YAML::Node& car);
    void setup_springs(const YAML::Node& car);
    void setup_steering(const YAML::Node& car);
    void element_geom(int a, double sl, double sr, double ln[2], double dl[2][2], double& thl, double& thr) const;
    double max_wheel_torque(int i, double om) const;
    double motor_drag(int i, double om) const;
    double electrical_power(double pmech, const State& x) const;
    double motor_rpm(double om) const;

    std::array<Axle, 2> axle_;
    double relax, rolling, ClA, CdA, rho, aero_front, ZCop;
    std::array<bool, 4> driven{};
    int n_driven = 0;
    bool hub_drive, single_diff, motor_drag_on, tc_on, abs_on, tc_ellipse;
    double motors, ratio, eff, power_limit, rpm_limit, kt_motor, winding_r, inverter_loss;
    std::vector<double> tq_rpm, tq_nm, loss_rpm, loss_w, env_rpm, env_nm;
    double kappa_tc, kappa_abs, ell_n, vmin_slip = 3.0, vmin_lat = 1.0;
    double rack_cmd_limit = 0, rack_k = 0, rack_c = 0, rack_fric = 0, rack_stop_k = 0, rack_stop_c = 0;
};

Model load(const std::string& vehicle = "", const std::string& tyre_dir = "");

}  // namespace vehicle_dynamics
