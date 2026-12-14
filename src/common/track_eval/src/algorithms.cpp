#include <algorithm>
#include <cmath>

#include "mppi_controller/corridor.hpp"
#include "track_eval/algorithm.hpp"

namespace track_eval {

namespace {

mc::Cones all_cones(const Track& map) {
    mc::Cones c;
    for (const auto* set : {&map.blue, &map.yellow, &map.orange})
        for (const auto& q : *set) c.push_back({q.x, q.y});
    return c;
}

mc::Path line_path(const Track& t) {
    std::vector<double> x, y;
    for (const auto& q : t.line) x.push_back(q.x), y.push_back(q.y);
    if (t.closed && !t.line.empty()) x.push_back(t.line.front().x), y.push_back(t.line.front().y);
    return mc::Path(x, y);
}

class Centreline : public Planner {
   public:
    bool plan(const Track& map, const Pose&, mc::Path& out) override {
        if (map.line.size() < 4) return false;
        out = line_path(map);
        return true;
    }
};

class Corridor : public Planner {
   public:
    bool plan(const Track& map, const Pose& car, mc::Path& out) override {
        mc::Cones cones = all_cones(map);
        mc::Corridor c = mc::build_corridor(mc::trace_centre(cones, car.x, car.y, car.yaw), cones);
        if (!c.ok) return false;
        out = c.path;
        return true;
    }
};

class CentrelineCorridor : public Planner {
   public:
    bool plan(const Track& map, const Pose&, mc::Path& out) override {
        if (map.line.size() < 4) return false;
        mc::Corridor c = mc::build_corridor(line_path(map), all_cones(map));
        if (!c.ok) return false;
        out = c.path;
        return true;
    }
};

class Oracle : public Planner {
   public:
    explicit Oracle(const Track* truth) : truth_(truth) {}
    bool plan(const Track&, const Pose&, mc::Path& out) override {
        if (!truth_ || truth_->line.size() < 4) return false;
        mc::Corridor c = mc::build_corridor(line_path(*truth_), all_cones(*truth_));
        out = c.ok ? c.path : line_path(*truth_);
        return true;
    }

   private:
    const Track* truth_;
};

class PurePursuit : public Driver {
   public:
    explicit PurePursuit(const Context& c)
        : model_(*c.model), speed_(c.get("pp_speed", 20.0)), ay_(c.get("pp_lateral_accel", 11.8)) {}
    void set_path(const mc::Path& p) override {
        path_ = p;
        hint_ = -1;
    }
    mc::Command update(const mc::Measurement& m, double) override {
        mc::Command cmd;
        if (path_.empty()) return cmd;
        mc::Projection pr = hint_ < 0 ? path_.project(m.x, m.y) : path_.project(m.x, m.y, hint_, 10, 40);
        hint_ = pr.seg;
        double cp = std::cos(m.yaw), sp = std::sin(m.yaw), half = model_.wheelbase / 2;
        double rx = m.x - half * cp, ry = m.y - half * sp, u = std::max(0.0, m.vx);
        double look = std::clamp(0.35 * u + 2.5, 3.0, 9.0), tx, ty;
        path_.point(pr.s - half + look, tx, ty);
        double dx = tx - rx, dy = ty - ry, lx = dx * cp + dy * sp, ly = -dx * sp + dy * cp;
        double ld = std::max(1.0, std::hypot(lx, ly));
        cmd.rack = model_.rack_for_steer(std::atan(2 * model_.wheelbase * ly / (ld * ld)));
        double reach = u * u / (2 * 0.8 * vd::G) + 6, kmax = 1e-3;
        for (double d = 0; d < reach; d += 0.5) kmax = std::max(kmax, std::abs(path_.curvature(pr.s + d)));
        cmd.speed = std::min(speed_, std::sqrt(ay_ / kmax));
        if (!path_.closed() && pr.s > path_.length() - 5) cmd.speed = 0;
        cmd.valid = true;
        return cmd;
    }

   private:
    const vd::Model& model_;
    double speed_, ay_;
    mc::Path path_;
    int hint_ = -1;
};

class Mppi : public Driver {
   public:
    explicit Mppi(const Context& c) {
        mc::Params p;
        p.latency = 0.04;
        for (const auto& [k, v] : c.settings) mc::set_param(p, k, v);
        ctl_ = std::make_unique<mc::Controller>(*c.model, p);
    }
    void set_path(const mc::Path& p) override {
        ctl_->set_path(p);
        ctl_->reset();
    }
    mc::Command update(const mc::Measurement& m, double t) override { return ctl_->update(m, t); }
    double solve_ms() const override { return ctl_->stats().solve_ms; }

   private:
    std::unique_ptr<mc::Controller> ctl_;
};

}  // namespace

std::map<std::string, Registered>& planners() {
    static std::map<std::string, Registered> r = {
        {"centreline",
         {[](const Context&) { return std::make_unique<Centreline>(); },
          "midpoints of blue and nearest yellow, chained; fixed width"}},
        {"corridor",
         {[](const Context&) { return std::make_unique<Corridor>(); },
          "colour free: traced through gates, edges from supported cone lines"}},
        {"centreline_corridor",
         {[](const Context&) { return std::make_unique<CentrelineCorridor>(); },
          "colour paired centreline, edges and recentring from the corridor fit"}},
        {"oracle",
         {[](const Context& c) { return std::make_unique<Oracle>(c.truth); },
          "the real track, ignoring the map: the upper bound"}},
    };
    return r;
}

std::map<std::string, RegisteredDriver>& drivers() {
    static std::map<std::string, RegisteredDriver> r = {
        {"pp",
         {[](const Context& c) { return std::make_unique<PurePursuit>(c); },
          "regulated pure pursuit (pp_speed, pp_lateral_accel)"}},
        {"mppi", {[](const Context& c) { return std::make_unique<Mppi>(c); }, "MPPI on the 15 dof model"}},
    };
    return r;
}

}  // namespace track_eval
