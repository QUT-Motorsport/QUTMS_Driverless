#include "track_eval/run.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <utility>

#include "vehicle_dynamics/simulator.hpp"

namespace track_eval {

namespace {

mc::Path real_centre(const Track& t) {
    std::vector<double> x, y;
    for (const auto& q : t.line) x.push_back(q.x), y.push_back(q.y);
    if (t.closed && !t.line.empty()) x.push_back(t.line.front().x), y.push_back(t.line.front().y);
    return mc::Path(x, y, 0.5);
}

void real_widths(const mc::Path& p, const Track& t, std::vector<double>& left, std::vector<double>& right) {
    size_t n = p.x().size();
    left.assign(n, std::numeric_limits<double>::infinity());
    right = left;
    for (const auto* set : {&t.blue, &t.yellow, &t.orange})
        for (const auto& c : *set) {
            mc::Projection pr = p.project(c.x, c.y);
            if (std::abs(pr.e) > 4) continue;
            for (size_t i = 0; i < n; i++) {
                double ds = std::abs(p.s()[i] - pr.s);
                if (p.closed()) ds = std::min(ds, p.length() - ds);
                if (ds > 3) continue;
                auto& w = pr.e >= 0 ? left[i] : right[i];
                w = std::min(w, std::abs(pr.e));
            }
        }
    for (auto* w : {&left, &right})
        for (auto& v : *w)
            if (!std::isfinite(v)) v = 2.0;
}

}  // namespace

RunResult run(const Track& truth, const Track& map, Planner& planner, Driver& driver, const vd::Model& model,
              const RunOptions& o) {
    RunResult res;
    const mc::Path centre = real_centre(truth);
    std::vector<double> wl, wr;
    real_widths(centre, truth, wl, wr);
    auto width_at = [&](const mc::Projection& pr) {
        size_t i = std::min(wl.size() - 1, static_cast<size_t>(std::max(0.0, pr.s / 0.5)));
        return pr.e >= 0 ? wl[i] : wr[i];
    };
    std::vector<vehicle_dynamics_sim::Point> cones;
    for (const auto* set : {&truth.blue, &truth.yellow, &truth.orange})
        cones.insert(cones.end(), set->begin(), set->end());
    std::vector<bool> hit(cones.size(), false);

    const double bx = model.wheelbase / 2 - model.scg.x / 1000, by = -model.scg.y / 1000;
    const double half_w = 0.8, half_l = model.wheelbase / 2 + 0.45;
    Pose start{truth.start.x, truth.start.y, truth.start_heading};

    mc::Path plan;
    if (!planner.plan(map, start, plan) || plan.empty()) {
        res.outcome = "no_path";
        return res;
    }
    for (size_t i = 0; i < plan.x().size(); i++)
        res.path_error = std::max(res.path_error, std::abs(centre.project(plan.x()[i], plan.y()[i]).e));
    driver.set_path(plan);

    const double dt = 0.001, rack_limit = model.rack_command_limit();
    double c0 = std::cos(start.yaw), s0 = std::sin(start.yaw);
    vd::State x = model.initial_state(0.0, start.x - (bx * c0 - by * s0), start.y - (bx * s0 + by * c0), start.yaw);
    vd::Simulator sim(model, dt);
    vd::Controls c;
    std::deque<std::pair<double, mc::Command>> pending;
    mc::Command active;
    double rack = 0, integ = 0, next_ctrl = 0, t = 0, travelled = 0, last_lap = 0, solve = 0;
    double best_progress = 0, best_progress_time = 0;
    int updates = 0, step = 0, lap_strikes = 0;

    double px = start.x, py = start.y;
    mc::Projection pr = centre.project(px, py);
    double s_prev = pr.s;
    int hint = pr.seg;
    res.outcome = "timeout";

    while (t < o.time_limit) {
        if (t >= next_ctrl - 1e-9) {
            mc::Measurement m{px, py, x[vd::PSI], x[vd::U], x[vd::V] + x[vd::R] * bx, x[vd::R]};
            pending.emplace_back(t + o.latency, driver.update(m, t));
            next_ctrl += 1.0 / o.rate;
            solve += driver.solve_ms();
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
        double speed = active.valid ? active.speed : 0.0, e = speed - x[vd::U];
        integ = std::clamp(integ + e * dt, -1.5, 1.5);
        double cmd = 0.6 * e + 0.8 * integ;
        if (speed <= 0.01 && x[vd::U] < 0.3) cmd = -1, integ = 0;
        c.throttle = std::clamp(cmd, 0.0, 1.0);
        c.brake = std::clamp(-0.3 * cmd, 0.0, 1.0);
        sim.step(x, c);
        t += dt;
        if (++step % 10) continue;

        double cp = std::cos(x[vd::PSI]), sp = std::sin(x[vd::PSI]);
        px = x[vd::X] + bx * cp - by * sp;
        py = x[vd::Y] + bx * sp + by * cp;
        if (!std::isfinite(px) || !std::isfinite(py)) {
            res.outcome = "exit";
            break;
        }
        pr = centre.project(px, py, hint, 10, 40);
        hint = pr.seg;
        travelled += centre.advance(s_prev, pr.s);
        s_prev = pr.s;
        res.max_offset = std::max(res.max_offset, std::abs(pr.e));
        for (size_t i = 0; i < cones.size(); i++) {
            if (hit[i]) continue;
            double rx = cones[i].x - px, ry = cones[i].y - py;
            if (std::abs(rx * cp + ry * sp) < half_l + 0.1 && std::abs(-rx * sp + ry * cp) < half_w + 0.1)
                hit[i] = true, res.strikes++, lap_strikes++;
        }
        if (std::abs(pr.e) > width_at(pr) + half_w) {
            res.outcome = "exit";
            break;
        }
        if (travelled > best_progress + 1) best_progress = travelled, best_progress_time = t;
        if (t - best_progress_time > o.stuck_time) {
            res.outcome = "stuck";
            break;
        }
        bool lap = centre.closed() ? travelled >= (res.lap_times.size() + 1) * centre.length()
                                   : travelled >= centre.length() - 1;
        if (lap) {
            res.lap_times.push_back(t - last_lap + o.strike_penalty * lap_strikes);
            last_lap = t;
            lap_strikes = 0;
            std::fill(hit.begin(), hit.end(), false);
            if (static_cast<int>(res.lap_times.size()) >= o.laps || !centre.closed()) {
                res.outcome = "ok";
                break;
            }
        }
    }
    res.end_x = px;
    res.end_y = py;
    res.end_offset = pr.e;
    res.end_width = width_at(pr);
    res.time = t;
    res.distance = travelled;
    res.mean_solve_ms = updates ? solve / updates : 0;
    return res;
}

}  // namespace track_eval
