// MPPI on the 15 dof vehicle model
#pragma once

#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "mppi_controller/path.hpp"
#include "vehicle_dynamics/model.hpp"

namespace mppi_controller {

namespace vd = vehicle_dynamics;

struct Params {
    int samples = 256;
    double horizon = 1.5;         // s
    double knot_dt = 0.05;        // s
    double model_dt = 0.005;      // s
    double model_dt_fast = 0.01;  // s
    double fast_speed = 6.0;      // m/s
    double cost_dt = 0.01;        // s
    int threads = 0;              // 0 uses all but one core
    unsigned seed = 1;
    double rack_sigma = 0.004;  // m
    double noise_speed = 8.0;   // m/s, less noise above this
    double drive_sigma = 0.4;
    double noise_smoothing = 0.6;
    double ess_fraction = 0.1;
    int policy_samples = 5;
    double policy_speed_min = 0.0, policy_speed_max = 1.1;
    double policy_lookahead = 0.35;  // s
    // fit the sample count to the solve time
    int adaptive_samples = 1;
    int min_samples = 48;
    double solve_budget = 0.02;  // s
    double explore_tail = 1.5;
    // drop samples this far above the best, 0 is off
    double cull_lambdas = 12.0;

    double rack_rate = 0.15;  // m/s
    double max_speed = 20.0;  // m/s

    double half_width = 1.5;         // m
    double car_half_width = 0.8;     // m
    double boundary_margin = 0.3;    // m
    double margin_per_speed = 0.02;  // m per m/s
    double crash_margin = 0.0;       // m
    double w_drift_speed = 10.0;     // per m per (m/s)2
    double recover_gain = 1.5;
    double recover_min_speed = 3.0;  // m/s
    double escape_margin = 0.3;      // m
    // full brake at the edge
    int emergency_stop = 1;
    double emergency_time = 0.6;
    double stranded = 2.0;      // m
    double lat_accel = 11.0;    // m/s2
    double brake_decel = 10.0;  // m/s2

    double w_progress = 10.0;    // per m
    double w_lateral = 0.5;      // per m2 s
    double w_boundary = 2000.0;  // per m2 s
    double w_sideslip = 200.0;   // per rad2 s
    double max_sideslip = 0.08;  // rad
    double w_speed = 10.0;       // per (m/s)2 s
    // m past the end of the known track, below 0 is off
    double stop_beyond = -1;
    double w_terminal_speed = 20.0;  // per (m/s)2
    double w_rack_rate = 2000.0;     // per (m/s)2 s
    double w_drive_rate = 0.05;      // per (1/s)2 s
    double crash_cost = 5000.0;

    double latency = 0.0;        // s
    double speed_preview = 0.3;  // s
};

std::vector<std::string> param_names();
bool set_param(Params& p, const std::string& name, double value);
double get_param(const Params& p, const std::string& name);

struct Measurement {
    double x = 0, y = 0, yaw = 0, vx = 0, vy = 0, yaw_rate = 0;
};

struct Command {
    bool valid = false;
    double rack = 0, rack_rate = 0;  // m, m/s, + right
    double throttle = 0, brake = 0;  // 0 to 1
    double speed = 0, accel = 0;
};

struct Stats {
    double solve_ms = 0, min_cost = 0, mean_cost = 0, plan_cost = 0, effective_samples = 0, temperature = 0;
    double lateral = 0, progress = 0;
    int samples = 0, crashed = 0, culled = 0;
    bool fallback = false;     // used the best sample, not the average
    bool policy_best = false;  // best sample was pure pursuit
    bool plan_crashed = false;
    double plan_crash_time = 0;  // s
    bool recovering = false;
    bool emergency = false;
};

struct PlanPoint {
    double x = 0, y = 0, speed = 0;
};

struct RolloutView {
    std::vector<PlanPoint> points;
    double weight = 0;
    int crashed = 0;
};

class Controller {
   public:
    explicit Controller(const vd::Model& model, const Params& params = {});
    ~Controller();
    Controller(const Controller&) = delete;
    Controller& operator=(const Controller&) = delete;

    void set_path(const Path& path);
    bool set_params(const Params& p);
    const Path& path() const { return path_; }
    void reset();

    Command update(const Measurement& m, double t);

    const std::vector<PlanPoint>& plan() const { return plan_; }
    std::vector<std::vector<PlanPoint>> rollouts(int n) const;

    std::vector<RolloutView> rollout_view(int n) const;
    const Stats& stats() const { return stats_; }
    const Params& params() const { return p_; }

   private:
    struct Knot {
        double rack, drive;
    };
    class Pool;
    struct Scratch;

    vd::State initial_state(const Measurement& m, double elapsed) const;
    void constrain(Knot* v) const;
    // returns the knot it crashed in plus one, 0 if it did not
    double rollout(const vd::State& x0, Knot* v, Scratch& w, PlanPoint* traj, vd::State* states, int hint, int& crashed,
                   double policy = -1, bool cull = false) const;
    void pursue(const vd::State& x, double s, double drift, double scale, Knot* v, int k) const;
    double edge_at(const Projection& pr) const;
    void shift(double elapsed);
    double temperature(const std::vector<double>& cost, double rho);
    int active_ = 0;
    double cull_at_ = 0;
    double rho_prev_ = 0, solve_avg_ = 0;
    bool have_prev_ = false;

    vd::Model model_;
    Params p_;
    Path path_;
    double end_cap(double s) const;
    int knots_ = 0, sub_ = 0, sub_fast_ = 0;
    double bx_ = 0, by_ = 0, rack_limit_ = 0;

    std::vector<Knot> u_;
    std::vector<Knot> eps_;
    std::vector<double> cost_;
    std::vector<int> crashed_;
    std::vector<PlanPoint> traj_;
    std::vector<PlanPoint> plan_;
    std::vector<vd::State> plan_states_;
    std::vector<std::unique_ptr<Scratch>> scratch_;
    std::unique_ptr<Pool> pool_;

    bool have_plan_ = false;
    unsigned long iteration_ = 0;
    double t_last_ = 0, rack_now_ = 0, lambda_ = 10.0;
    int hint_ = 0;
    bool have_hint_ = false;
    Stats stats_;
};

}  // namespace mppi_controller
