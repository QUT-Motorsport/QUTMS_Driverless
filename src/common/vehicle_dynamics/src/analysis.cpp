#include "vehicle_dynamics/analysis.hpp"

#include <Eigen/Dense>

#include "vehicle_dynamics/simulator.hpp"

namespace vehicle_dynamics {

namespace {
const int POS[7] = {Z, PHI, THETA, ZW, ZW + 1, ZW + 2, ZW + 3};
const int VEL[7] = {W, P, Q, ZWD, ZWD + 1, ZWD + 2, ZWD + 3};
}  // namespace

WheelRates wheel_rates(const Model& m, int axle, double s, double ds, double dv) {
    auto q = [&](double sl, double sr, double vl, double vr) {
        Wheels Q{0, 0, 0, 0};
        m.axle_forces(axle, sl, sr, vl, vr, Q);
        return Q[2 * axle];
    };
    return {-(q(s + ds, s + ds, 0, 0) - q(s - ds, s - ds, 0, 0)) / (2 * ds),
            -(q(s + ds, s - ds, 0, 0) - q(s - ds, s + ds, 0, 0)) / (2 * ds),
            -(q(s, s, dv, dv) - q(s, s, -dv, -dv)) / (2 * dv), -(q(s, s, dv, -dv) - q(s, s, -dv, dv)) / (2 * dv)};
}

State equilibrium(const Model& m, double u) {
    State x = m.initial_state(u), d;
    Controls c;
    int pos[11], res[11];
    for (int i = 0; i < 7; i++) pos[i] = POS[i], res[i] = VEL[i];
    for (int i = 0; i < 4; i++) pos[7 + i] = res[7 + i] = OM + i;
    for (int it = 0; it < 15; it++) {
        m.derivative(x, c, d);
        Eigen::Matrix<double, 11, 1> f0;
        for (int i = 0; i < 11; i++) f0(i) = d[res[i]];
        if (f0.cwiseAbs().maxCoeff() < 1e-7) break;
        Eigen::Matrix<double, 11, 11> J;
        for (int j = 0; j < 11; j++) {
            double h = j < 7 ? 1e-6 : 1e-4, keep = x[pos[j]];
            x[pos[j]] = keep + h;
            m.derivative(x, c, d);
            for (int i = 0; i < 11; i++) J(i, j) = (d[res[i]] - f0(i)) / h;
            x[pos[j]] = keep;
        }
        Eigen::Matrix<double, 11, 1> step = J.fullPivLu().solve(-f0);
        if (!step.allFinite()) break;
        for (int j = 0; j < 11; j++) x[pos[j]] += j < 7 ? clamp(step(j), -0.02, 0.02) : clamp(step(j), -5, 5);
    }
    return x;
}

Stiffness stiffness(const Model& m, double u) {
    State x0 = equilibrium(m, u), dp, dm;
    Controls c;
    double mass[7] = {m.Ms, m.Ixx, m.Iyy, m.Mw[0], m.Mw[1], m.Mw[2], m.Mw[3]};
    Eigen::Matrix<double, 7, 7> K;
    const double h = 1e-5;
    for (int j = 0; j < 7; j++) {
        State xp = x0, xm = x0;
        xp[POS[j]] += h;
        xm[POS[j]] -= h;
        m.derivative(xp, c, dp);
        m.derivative(xm, c, dm);
        for (int i = 0; i < 7; i++) K(i, j) = -mass[i] * (dp[VEL[i]] - dm[VEL[i]]) / (2 * h);
    }
    Eigen::Matrix3d Kb =
        K.topLeftCorner<3, 3>() -
        K.topRightCorner<3, 4>() * K.bottomRightCorner<4, 4>().fullPivLu().solve(K.bottomLeftCorner<4, 3>());
    double xf = m.XFront, xr = m.XRear, det = xf - xr;
    Eigen::Matrix2d Ti, K2;
    Ti << -xr / det, xf / det, -1 / det, 1 / det;
    K2 << Kb(0, 0), Kb(0, 2), Kb(2, 0), Kb(2, 2);
    Eigen::Matrix2d Kz = Ti.transpose() * K2 * Ti;
    double msf = m.Ms * (-xr) / det;
    return {Kb(1, 1) * PI / 180, Kz(0, 0), Kz(1, 1), std::sqrt(std::max(0.0, Kz(0, 0)) / msf) / (2 * PI),
            std::sqrt(std::max(0.0, Kz(1, 1)) / (m.Ms - msf)) / (2 * PI)};
}

StepSteer step_steer(const Model& m, double speed, double rack, double duration, double dt, double settle,
                     double ramp) {
    Simulator sim(m, dt);
    State x = m.initial_state(speed);
    Controls c;
    double integ = 0, t = 0;
    StepSteer sum{0, 0, 0, 0, 0, 0, 0};
    int n = 0;
    int steps = static_cast<int>((duration + settle) / dt);
    for (int k = 0; k < steps; k++) {
        double tt = t - settle;
        c.rack = tt <= 0 ? 0.0 : std::min(1.0, tt / ramp) * rack;
        c.rack_rate = tt > 0 && tt < ramp ? rack / ramp : 0.0;
        double e = speed - x[U];
        integ = clamp(integ + e * dt, -1.5, 1.5);
        double cmd = 0.6 * e + 0.8 * integ;
        c.throttle = clamp(cmd, 0, 1);
        c.brake = clamp(-0.3 * cmd, 0, 1);
        sim.step(x, c);
        t += dt;
        if (t > duration) {
            Outputs o = sim.outputs(x, c);
            sum.yaw_rate += x[R];
            sum.ay += o.ay;
            sum.rack_force += o.rack_force;
            sum.steering_torque += o.steering_torque;
            sum.roll += x[PHI];
            sum.lltd_front += o.lltd_front;
            sum.speed += x[U];
            n++;
        }
    }
    if (n > 0) {
        double* f[7] = {&sum.yaw_rate, &sum.ay,         &sum.rack_force, &sum.steering_torque,
                        &sum.roll,     &sum.lltd_front, &sum.speed};
        for (double* v : f) *v /= n;
    }
    return sum;
}

}  // namespace vehicle_dynamics
