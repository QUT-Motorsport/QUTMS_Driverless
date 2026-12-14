#include "mppi_controller/closed_loop.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <utility>

#include "vehicle_dynamics/simulator.hpp"

namespace mppi_controller {

ClosedLoopResult run_closed_loop(const vd::Model& plant, Controller& ctl, const Cones& cones,
                                 const ClosedLoopOptions& o, const ClosedLoopLog& log) {
    ClosedLoopResult res;
    const Path& path = ctl.path();
    if (path.empty()) return res;
    const double bx = plant.wheelbase / 2 - plant.scg.x / 1000, by = -plant.scg.y / 1000;
    const double dt = o.plant_dt, half = ctl.params().car_half_width, out = ctl.params().half_width + 0.5;
    const double rack_limit = plant.rack_command_limit();

    double c0 = std::cos(o.start_yaw), s0 = std::sin(o.start_yaw);
    vd::State x = plant.initial_state(o.start_speed, o.start_x - (bx * c0 - by * s0), o.start_y - (bx * s0 + by * c0),
                                      o.start_yaw);
    vd::Simulator sim(plant, dt);
    vd::Controls c;
    std::deque<std::pair<double, Command>> pending;
    Command active;
    double rack = 0, integ = 0, next_ctrl = 0;
    double t = 0, travelled = 0, last_lap = 0, ess = 0;
    int updates = 0;
    bool inside = false;

    auto base = [&](double& px, double& py) {
        double cp = std::cos(x[vd::PSI]), sp = std::sin(x[vd::PSI]);
        px = x[vd::X] + bx * cp - by * sp;
        py = x[vd::Y] + bx * sp + by * cp;
    };
    double px, py;
    base(px, py);
    Projection pr = path.project(px, py);
    double s_prev = pr.s;
    int hint = pr.seg, step = 0;

    auto pure_pursuit = [&](double s_base) {
        Command cmd;
        double cp = std::cos(x[vd::PSI]), sp = std::sin(x[vd::PSI]), half = plant.wheelbase / 2;
        double rx = px - half * cp, ry = py - half * sp, u = std::max(0.0, x[vd::U]);
        double look = std::clamp(0.35 * u + 2.5, 3.0, 9.0), tx, ty;
        path.point(s_base - half + look, tx, ty);
        double dx = tx - rx, dy = ty - ry, lx = dx * cp + dy * sp, ly = -dx * sp + dy * cp;
        double ld = std::max(1.0, std::hypot(lx, ly));
        cmd.rack = plant.rack_for_steer(std::atan(2 * plant.wheelbase * ly / (ld * ld)));
        double reach = u * u / (2 * 0.8 * vd::G) + 6, kmax = 1e-3;
        for (double d = 0; d < reach; d += 0.5) kmax = std::max(kmax, std::abs(path.curvature(s_base + d)));
        cmd.speed = std::min(o.pp_speed, std::sqrt(o.pp_lateral_accel / kmax));
        if (!path.closed() && s_base > path.length() - 5) cmd.speed = 0;
        cmd.valid = true;
        return cmd;
    };

    ctl.reset();
    while (t < o.time) {
        if (t >= next_ctrl - 1e-9) {
            Measurement m{px, py, x[vd::PSI], x[vd::U], x[vd::V] + x[vd::R] * bx, x[vd::R]};
            pending.emplace_back(t + o.latency, o.pure_pursuit ? pure_pursuit(s_prev) : ctl.update(m, t));
            next_ctrl += 1.0 / o.rate;
            res.solve_ms.push_back(ctl.stats().solve_ms);
            ess += ctl.stats().effective_samples;
            updates++;
        }
        while (!pending.empty() && t >= pending.front().first - 1e-9) {
            active = pending.front().second;
            pending.pop_front();
        }
        double target = std::clamp(active.valid ? active.rack : 0.0, -rack_limit, rack_limit);
        double dr = std::clamp(target - rack, -o.rack_rate * dt, o.rack_rate * dt);
        rack += dr;
        c.rack = rack;
        c.rack_rate = dr / dt;
        if (o.direct_drive) {
            c.throttle = active.throttle;
            c.brake = active.brake;
        } else {
            double speed = active.valid ? active.speed : 0.0, e = speed - x[vd::U];
            integ = std::clamp(integ + e * dt, -1.5, 1.5);
            double cmd = o.kp * e + o.ki * integ;
            if (speed <= 0.01 && x[vd::U] < 0.3) cmd = -1, integ = 0;
            c.throttle = std::clamp(cmd, 0.0, 1.0);
            c.brake = std::clamp(-o.brake_gain * cmd, 0.0, 1.0);
        }
        sim.step(x, c);
        t += dt;
        if (log) log(t, x, active);

        if (++step % 10) continue;
        base(px, py);
        if (!std::isfinite(px) || !std::isfinite(py)) {
            res.left_track = true;
            break;
        }
        pr = path.project(px, py, hint, 5, 20);
        hint = pr.seg;
        travelled += path.advance(s_prev, pr.s);
        s_prev = pr.s;
        res.max_lateral = std::max(res.max_lateral, std::abs(pr.e));
        res.max_speed = std::max(res.max_speed, x[vd::U]);
        res.max_ay = std::max(res.max_ay, std::abs(sim.outputs(x, c).ay));
        res.max_sideslip = std::max(res.max_sideslip, std::abs(std::atan2(x[vd::V], std::max(1.0, x[vd::U]))));
        double near = std::numeric_limits<double>::infinity();
        for (const auto& k : cones) near = std::min(near, std::hypot(k[0] - px, k[1] - py));
        res.min_cone_distance = std::min(res.min_cone_distance, near);
        if (near < half && !inside) res.cone_strikes++;
        inside = near < half;
        if (path.closed() && travelled >= (res.lap_times.size() + 1) * path.length()) {
            res.lap_times.push_back(t - last_lap);
            last_lap = t;
            if (o.laps > 0 && static_cast<int>(res.lap_times.size()) >= o.laps) break;
        }
        if (std::abs(pr.e) > out) {
            res.left_track = true;
            break;
        }
    }
    res.time = t;
    res.distance = travelled;
    res.mean_speed = t > 0 ? travelled / t : 0;
    res.mean_effective_samples = updates ? ess / updates : 0;
    return res;
}

}  // namespace mppi_controller
