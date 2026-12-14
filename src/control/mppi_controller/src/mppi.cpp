#include "mppi_controller/mppi.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <functional>
#include <limits>
#include <mutex>
#include <numeric>
#include <random>
#include <thread>

#include "vehicle_dynamics/simulator.hpp"

namespace mppi_controller {

class Controller::Pool {
   public:
    explicit Pool(int n) : n_(n) {
        for (int i = 1; i < n; i++) threads_.emplace_back([this, i] { loop(i); });
    }
    ~Pool() {
        {
            std::lock_guard<std::mutex> lk(m_);
            stop_ = true;
        }
        cv_.notify_all();
        for (auto& t : threads_) t.join();
    }
    int size() const { return n_; }

    void run(const std::function<void(int)>& fn) {
        {
            std::lock_guard<std::mutex> lk(m_);
            fn_ = &fn;
            pending_ = n_ - 1;
            gen_++;
        }
        cv_.notify_all();
        fn(0);
        std::unique_lock<std::mutex> lk(m_);
        done_.wait(lk, [this] { return pending_ == 0; });
        fn_ = nullptr;
    }

   private:
    void loop(int id) {
        unsigned long seen = 0;
        for (;;) {
            const std::function<void(int)>* fn;
            {
                std::unique_lock<std::mutex> lk(m_);
                cv_.wait(lk, [&] { return stop_ || gen_ != seen; });
                if (stop_) return;
                seen = gen_;
                fn = fn_;
            }
            (*fn)(id);
            std::lock_guard<std::mutex> lk(m_);
            if (--pending_ == 0) done_.notify_one();
        }
    }

    int n_;
    std::vector<std::thread> threads_;
    std::mutex m_;
    std::condition_variable cv_, done_;
    const std::function<void(int)>* fn_ = nullptr;
    unsigned long gen_ = 0;
    int pending_ = 0;
    bool stop_ = false;
};

struct Controller::Scratch {
    Scratch(const vd::Model& m, double dt, int knots) : sim(m, dt), v(knots) {}
    vd::Simulator sim;
    std::mt19937_64 rng;
    std::normal_distribution<double> nd;
    std::vector<Knot> v;
};

namespace {
double sq(double v) { return v * v; }

// clang-format off
#define MPPI_INT_PARAMS(X) X(samples) X(threads) X(policy_samples) X(emergency_stop) X(adaptive_samples) X(min_samples)
#define MPPI_DOUBLE_PARAMS(X) \
    X(horizon) X(knot_dt) X(model_dt) X(model_dt_fast) X(fast_speed) X(cost_dt) X(rack_sigma) X(noise_speed) X(drive_sigma) X(noise_smoothing) X(ess_fraction) \
    X(policy_speed_min) X(policy_speed_max) X(policy_lookahead) \
    X(rack_rate) X(max_speed) X(half_width) X(car_half_width) X(boundary_margin) X(margin_per_speed) X(crash_margin) X(w_drift_speed) X(recover_gain) X(recover_min_speed) X(escape_margin) X(emergency_time) X(stranded) X(lat_accel) X(brake_decel) X(w_progress) X(w_lateral) \
    X(w_boundary) X(w_sideslip) X(max_sideslip) X(w_speed) X(w_terminal_speed) X(w_rack_rate) X(w_drive_rate) \
    X(crash_cost) X(latency) X(speed_preview) X(solve_budget) X(explore_tail) X(cull_lambdas) X(stop_beyond)
// clang-format on
}  // namespace

std::vector<std::string> param_names() {
    std::vector<std::string> n;
#define MPPI_NAME(f) n.push_back(#f);
    MPPI_INT_PARAMS(MPPI_NAME)
    MPPI_DOUBLE_PARAMS(MPPI_NAME)
#undef MPPI_NAME
    n.push_back("seed");
    return n;
}

bool set_param(Params& p, const std::string& name, double value) {
#define MPPI_SET_INT(f)                             \
    if (name == #f) {                               \
        p.f = static_cast<int>(std::lround(value)); \
        return true;                                \
    }
#define MPPI_SET_DOUBLE(f) \
    if (name == #f) {      \
        p.f = value;       \
        return true;       \
    }
    MPPI_INT_PARAMS(MPPI_SET_INT)
    MPPI_DOUBLE_PARAMS(MPPI_SET_DOUBLE)
#undef MPPI_SET_INT
#undef MPPI_SET_DOUBLE
    if (name == "seed") {
        p.seed = static_cast<unsigned>(std::lround(value));
        return true;
    }
    return false;
}

double get_param(const Params& p, const std::string& name) {
#define MPPI_GET(f) \
    if (name == #f) return static_cast<double>(p.f);
    MPPI_INT_PARAMS(MPPI_GET)
    MPPI_DOUBLE_PARAMS(MPPI_GET)
#undef MPPI_GET
    if (name == "seed") return p.seed;
    return std::numeric_limits<double>::quiet_NaN();
}

Controller::Controller(const vd::Model& model, const Params& params) : model_(model), p_(params) {
    knots_ = std::max(2, static_cast<int>(std::lround(p_.horizon / p_.knot_dt)));
    sub_ = std::max(1, static_cast<int>(std::lround(p_.knot_dt / p_.model_dt)));
    p_.model_dt = p_.knot_dt / sub_;
    sub_fast_ = std::clamp(static_cast<int>(std::lround(p_.knot_dt / p_.model_dt_fast)), 1, sub_);
    p_.model_dt_fast = p_.knot_dt / sub_fast_;
    p_.samples = std::max(2, p_.samples);
    // base_footprint is mid wheelbase, the model uses the sprung cg
    bx_ = model_.wheelbase / 2 - model_.scg.x / 1000;
    by_ = -model_.scg.y / 1000;
    rack_limit_ = model_.rack_command_limit();

    int n = p_.threads > 0 ? p_.threads : std::max(1, static_cast<int>(std::thread::hardware_concurrency()) - 1);
    for (int i = 0; i < n; i++) scratch_.push_back(std::make_unique<Scratch>(model_, p_.model_dt, knots_));
    pool_ = std::make_unique<Pool>(n);

    int K = p_.samples, N = knots_;
    eps_.assign(K * N, {0, 0});
    traj_.assign(K * N, {});
    cost_.assign(K, 0.0);
    crashed_.assign(K, 0);
    plan_.assign(N, {});
    plan_states_.assign(N, vd::State{});
    reset();
}

Controller::~Controller() = default;

double Controller::end_cap(double s) const {
    return std::sqrt(2 * p_.brake_decel * std::max(0.0, path_.length() + p_.stop_beyond - s));
}

void Controller::set_path(const Path& path) {
    path_ = path;
    path_.speed_profile(p_.lat_accel, p_.brake_decel, p_.max_speed);
    have_hint_ = false;
}

bool Controller::set_params(const Params& p) {
    if (p.samples != p_.samples || p.threads != p_.threads || p.horizon != p_.horizon || p.knot_dt != p_.knot_dt ||
        p.model_dt != p_.model_dt || p.model_dt_fast != p_.model_dt_fast)
        return false;
    bool profile = p.lat_accel != p_.lat_accel || p.brake_decel != p_.brake_decel || p.max_speed != p_.max_speed;
    p_ = p;
    if (profile && !path_.empty()) path_.speed_profile(p_.lat_accel, p_.brake_decel, p_.max_speed);
    return true;
}

void Controller::reset() {
    u_.assign(knots_, {0.0, 0.0});
    have_plan_ = false;
    have_hint_ = false;
    have_prev_ = false;
    rack_now_ = 0;
}

void Controller::constrain(Knot* v) const {
    double step = p_.rack_rate * p_.knot_dt, prev = rack_now_;
    for (int k = 0; k < knots_; k++) {
        double r = std::clamp(v[k].rack, prev - step, prev + step);
        v[k].rack = prev = std::clamp(r, -rack_limit_, rack_limit_);
        v[k].drive = std::clamp(v[k].drive, -1.0, 1.0);
    }
}

void Controller::shift(double elapsed) {
    double f = elapsed / p_.knot_dt;
    if (f <= 0) return;
    std::vector<Knot> old = u_;
    for (int k = 0; k < knots_; k++) {
        double at = k + f;
        int i = static_cast<int>(at);
        if (i >= knots_ - 1) {
            u_[k] = old[knots_ - 1];
            continue;
        }
        double t = at - i;
        u_[k] = {old[i].rack + t * (old[i + 1].rack - old[i].rack),
                 old[i].drive + t * (old[i + 1].drive - old[i].drive)};
    }
}

vd::State Controller::initial_state(const Measurement& m, double elapsed) const {
    double c = std::cos(m.yaw), s = std::sin(m.yaw);
    double px = m.x - (bx_ * c - by_ * s), py = m.y - (bx_ * s + by_ * c);
    vd::State x{};
    bool carried = false;
    if (have_plan_ && elapsed > 0) {
        int k = std::clamp(static_cast<int>(std::lround(elapsed / p_.knot_dt)) - 1, 0, knots_ - 1);
        const vd::State& p = plan_states_[k];
        if (std::hypot(p[vd::X] - px, p[vd::Y] - py) < 1.5 && std::abs(p[vd::U] - m.vx) < 2.0) {
            x = p;
            if (p[vd::U] > 1.0)
                for (int i = 0; i < 4; i++) x[vd::OM + i] *= m.vx / p[vd::U];
            carried = true;
        }
    }
    if (!carried) {
        x = model_.initial_state(std::max(0.0, m.vx), px, py, m.yaw);
        x[vd::RACK] = rack_now_ * 1000;
    }
    x[vd::X] = px;
    x[vd::Y] = py;
    x[vd::PSI] = m.yaw;
    x[vd::U] = m.vx;
    x[vd::V] = m.vy - m.yaw_rate * bx_;
    x[vd::R] = m.yaw_rate;
    return x;
}

double Controller::rollout(const vd::State& x0, Knot* v, Scratch& w, PlanPoint* traj, vd::State* states, int hint,
                           int& crashed, double policy, bool cull) const {
    vd::State x = x0;
    vd::Controls c;
    auto base = [&](double& bx, double& by) {
        double cp = std::cos(x[vd::PSI]), sp = std::sin(x[vd::PSI]);
        bx = x[vd::X] + bx_ * cp - by_ * sp;
        by = x[vd::Y] + bx_ * sp + by_ * cp;
    };
    double bx, by;
    base(bx, by);
    Projection pr = path_.project(bx, by, hint, 3, 10);
    double s_prev = pr.s, cost = 0, progress = 0, prev_drive = v[0].drive;
    double drift = std::max(0.0, std::abs(pr.e) - (edge_at(pr) - p_.boundary_margin));
    int seg = pr.seg, k = 0;
    crashed = 0;
    const double escape = std::abs(pr.e) + p_.escape_margin;
    const double beta_out = std::max(0.6, std::abs(std::atan2(x[vd::V], std::max(std::abs(x[vd::U]), 1.0))) + 0.15);
    const bool open_end = p_.stop_beyond >= 0 && !path_.closed();
    for (; k < knots_ && !crashed; k++) {
        if (policy >= 0) pursue(x, s_prev, drift, policy, v, k);
        double r0 = v[k].rack, r1 = k + 1 < knots_ ? v[k + 1].rack : r0, rate = (r1 - r0) / p_.knot_dt;
        double d = v[k].drive;
        c.throttle = std::max(0.0, d);
        c.brake = std::max(0.0, -d);
        c.rack_rate = rate;
        cost += p_.knot_dt * (p_.w_rack_rate * rate * rate + p_.w_drive_rate * sq((d - prev_drive) / p_.knot_dt));
        prev_drive = d;
        const int sub = x[vd::U] > p_.fast_speed ? sub_fast_ : sub_;
        const double h = p_.knot_dt / sub;
        const int every = std::clamp(static_cast<int>(std::lround(p_.cost_dt / h)), 1, sub);
        const double dtc = every * h;
        w.sim.dt = h;
        for (int j = 0; j < sub; j++) {
            c.rack = r0 + rate * j * h;
            w.sim.step(x, c);
            if ((j + 1) % every != 0) continue;
            base(bx, by);
            if (!std::isfinite(bx) || !std::isfinite(by) || !std::isfinite(x[vd::U])) {
                crashed = k + 1;
                x = x0;
                base(bx, by);
                break;
            }
            pr = path_.project(bx, by, seg, 2, 8);
            seg = pr.seg;
            progress += path_.advance(s_prev, pr.s);
            s_prev = pr.s;
            double e = std::abs(pr.e), u = x[vd::U], edge = edge_at(pr), soft = edge - p_.boundary_margin;
            drift = std::max(0.0, e - soft);
            double beta = std::atan2(x[vd::V], std::max(std::abs(u), 1.0));
            const double soft_u = soft - p_.margin_per_speed * std::max(0.0, u);
            double stage = p_.w_lateral * e * e;
            if (e > soft_u) stage += p_.w_boundary * sq(e - soft_u) + p_.w_drift_speed * (e - soft_u) * u * u;
            double sb = std::abs(beta) - p_.max_sideslip;
            if (sb > 0) stage += p_.w_sideslip * sb * sb;
            if (u > p_.max_speed) stage += p_.w_speed * sq(u - p_.max_speed);
            if (open_end) {
                double cap = end_cap(pr.s);
                if (u > cap) stage += p_.w_speed * sq(u - cap);
            }
            cost += stage * dtc;
            if (e > std::max(edge + p_.crash_margin, escape) || std::abs(beta) > beta_out) {
                crashed = k + 1;
                break;
            }
        }
        if (traj) traj[k] = {bx, by, x[vd::U]};
        if (states) states[k] = x;
        if (cull && !crashed && k + 1 < knots_) {
            double left = (knots_ - k - 1) * p_.knot_dt, vtop = std::max(x[vd::U], p_.max_speed);
            if (cost - p_.w_progress * (progress + vtop * left) > cull_at_) {
                crashed = -(k + 1);
                k++;
                break;
            }
        }
    }
    if (crashed < 0) {
        for (int j = k; j < knots_; j++)
            if (traj) traj[j] = traj[k - 1];
        double left = (knots_ - k) * p_.knot_dt, vtop = std::max(x[vd::U], p_.max_speed);
        return cost - p_.w_progress * (progress + vtop * left);
    }
    if (crashed) {
        for (int j = k; j < knots_; j++) {
            if (traj) traj[j] = traj[k - 1];
            if (states) states[j] = x;
        }
        cost += p_.crash_cost * (2.0 - static_cast<double>(k) / knots_);
    } else {
        double over = x[vd::U] - path_.safe_speed(s_prev);
        if (over > 0) cost += p_.w_terminal_speed * over * over;
    }
    return cost - p_.w_progress * progress;
}

double Controller::edge_at(const Projection& pr) const {
    double w = path_.has_widths() ? (pr.e >= 0 ? path_.left_width(pr.s) : path_.right_width(pr.s)) : p_.half_width;
    return w - p_.car_half_width;
}

void Controller::pursue(const vd::State& x, double s, double drift, double scale, Knot* v, int k) const {
    double cp = std::cos(x[vd::PSI]), sp = std::sin(x[vd::PSI]), half = model_.wheelbase / 2;
    double bx = x[vd::X] + bx_ * cp - by_ * sp, by = x[vd::Y] + bx_ * sp + by_ * cp;
    double rx = bx - half * cp, ry = by - half * sp, u = std::max(0.0, x[vd::U]);
    double look = std::max(3.0, std::clamp(p_.policy_lookahead * u + 2.5, 3.0, 9.0) - 2 * drift), tx, ty;
    path_.point(s - half + look, tx, ty);
    double dx = tx - rx, dy = ty - ry, lx = dx * cp + dy * sp, ly = -dx * sp + dy * cp;
    double delta = std::atan(2 * model_.wheelbase * ly / std::max(1.0, lx * lx + ly * ly));
    if (k + 1 < knots_) {
        double step = p_.rack_rate * p_.knot_dt, r = model_.rack_for_steer(delta);
        v[k + 1].rack = std::clamp(std::clamp(r, v[k].rack - step, v[k].rack + step), -rack_limit_, rack_limit_);
    }
    double target =
        scale * std::min(p_.max_speed, path_.safe_speed(s + 0.5 * u)) * std::max(0.25, 1 - p_.recover_gain * drift);
    v[k].drive = std::clamp(0.6 * (target - u), -1.0, 1.0);
}

double Controller::temperature(const std::vector<double>& cost, double rho) {
    // bisect for the effective sample count
    double target = std::max(1.0, p_.ess_fraction * static_cast<double>(cost.size()));
    auto ess = [&](double lambda) {
        double s = 0, s2 = 0;
        for (double c : cost) {
            double w = std::exp(-(c - rho) / lambda);
            s += w;
            s2 += w * w;
        }
        return s2 > 0 ? s * s / s2 : 0.0;
    };
    double lo = std::log(1e-3), hi = std::log(1e6);
    for (int i = 0; i < 30; i++) {
        double mid = 0.5 * (lo + hi);
        if (ess(std::exp(mid)) < target)
            lo = mid;
        else
            hi = mid;
    }
    return std::exp(0.5 * (lo + hi));
}

Command Controller::update(const Measurement& m, double t) {
    auto t0 = std::chrono::steady_clock::now();
    Command cmd;
    if (path_.empty()) return cmd;
    double elapsed = have_plan_ ? std::clamp(t - t_last_, 0.0, p_.horizon) : 0.0;

    Projection here = have_hint_ ? path_.project(m.x, m.y, hint_, 10, 40) : path_.project(m.x, m.y);
    if (std::abs(here.e) > 5) here = path_.project(m.x, m.y);
    hint_ = here.seg;
    have_hint_ = true;

    vd::State x0 = initial_state(m, elapsed);
    if (have_plan_)
        shift(elapsed);
    else
        u_.assign(knots_, {rack_now_, 0.0});

    if (!p_.adaptive_samples) active_ = p_.samples;
    if (active_ <= 0) active_ = std::min(p_.samples, 128);
    active_ = std::clamp(active_, std::min(p_.samples, std::max(p_.policy_samples + 2, p_.min_samples)), p_.samples);
    const int K = active_, N = knots_, P = std::clamp(p_.policy_samples, 0, K - 1);
    cull_at_ = p_.cull_lambdas > 0 && have_prev_ ? rho_prev_ + p_.cull_lambdas * lambda_
                                                 : std::numeric_limits<double>::infinity();
    const double beta = std::clamp(p_.noise_smoothing, 0.0, 0.99), sb = std::sqrt(1 - beta * beta);
    const double rack_sigma = p_.rack_sigma / (1 + sq(m.vx / std::max(0.1, p_.noise_speed)));
    const std::vector<Knot> before = u_;
    const unsigned long iteration = iteration_++;
    std::atomic<int> next{0};
    pool_->run([&](int id) {
        Scratch& w = *scratch_[id];
        for (int i = next++; i < K; i = next++) {
            Knot* v = w.v.data();
            std::copy(u_.begin(), u_.end(), v);
            double policy = -1;
            if (i >= 1 && i <= P) {
                policy =
                    p_.policy_speed_min + (p_.policy_speed_max - p_.policy_speed_min) * (i - 1) / std::max(1, P - 1);
            } else if (i > 0) {
                // same result for any thread count
                w.rng.seed(p_.seed * 0x9E3779B97F4A7C15ULL + iteration * 1000003ULL + i);
                w.nd.reset();
                double q = K - P > 2 ? static_cast<double>(i - P - 1) / (K - P - 2) : 0.5;
                double scale = 0.4 + p_.explore_tail * q * q;
                double er = w.nd(w.rng), ed = w.nd(w.rng);
                for (int k = 0; k < N; k++) {
                    if (k > 0) {
                        er = beta * er + sb * w.nd(w.rng);
                        ed = beta * ed + sb * w.nd(w.rng);
                    }
                    v[k].rack += scale * rack_sigma * er;
                    v[k].drive += scale * p_.drive_sigma * ed;
                }
            }
            constrain(v);
            cost_[i] = rollout(x0, v, w, &traj_[i * N], nullptr, hint_, crashed_[i], policy, i > P);
            for (int k = 0; k < N; k++) eps_[i * N + k] = {v[k].rack - u_[k].rack, v[k].drive - u_[k].drive};
        }
    });

    const std::vector<double> used(cost_.begin(), cost_.begin() + K);
    double rho = *std::min_element(used.begin(), used.end());
    lambda_ = temperature(used, rho);
    rho_prev_ = rho;
    have_prev_ = true;
    double sum = 0, sum2 = 0;
    std::vector<double> wt(K);
    for (int i = 0; i < K; i++) {
        wt[i] = std::exp(-(cost_[i] - rho) / lambda_);
        sum += wt[i];
    }
    for (int i = 0; i < K; i++) {
        wt[i] /= sum;
        sum2 += wt[i] * wt[i];
    }
    for (int k = 0; k < N; k++) {
        double dr = 0, dd = 0;
        for (int i = 0; i < K; i++) {
            dr += wt[i] * eps_[i * N + k].rack;
            dd += wt[i] * eps_[i * N + k].drive;
        }
        u_[k].rack += dr;
        u_[k].drive += dd;
    }
    constrain(u_.data());
    int plan_crashed = 0;
    stats_.plan_cost = rollout(x0, u_.data(), *scratch_[0], plan_.data(), plan_states_.data(), hint_, plan_crashed);
    // an average of good samples can still be bad
    int best = static_cast<int>(std::min_element(cost_.begin(), cost_.begin() + K) - cost_.begin());
    stats_.fallback = plan_crashed || stats_.plan_cost > cost_[best];
    if (stats_.fallback) {
        for (int k = 0; k < N; k++)
            u_[k] = {before[k].rack + eps_[best * N + k].rack, before[k].drive + eps_[best * N + k].drive};
        stats_.plan_cost = rollout(x0, u_.data(), *scratch_[0], plan_.data(), plan_states_.data(), hint_, plan_crashed);
    }
    stats_.policy_best = best >= 1 && best <= P;
    stats_.plan_crashed = plan_crashed;
    stats_.plan_crash_time = plan_crashed ? plan_crashed * p_.knot_dt : 0;

    auto rack_at = [&](double tt) {
        double f = std::max(0.0, tt / p_.knot_dt);
        int i = static_cast<int>(f);
        if (i >= N - 1) return u_[N - 1].rack;
        return u_[i].rack + (f - i) * (u_[i + 1].rack - u_[i].rack);
    };
    cmd.valid = true;
    cmd.rack = rack_at(p_.latency);
    int kl = std::clamp(static_cast<int>(p_.latency / p_.knot_dt), 0, N - 2);
    cmd.rack_rate = (u_[kl + 1].rack - u_[kl].rack) / p_.knot_dt;
    double drive = u_[std::clamp(static_cast<int>(p_.latency / p_.knot_dt), 0, N - 1)].drive;
    cmd.throttle = std::max(0.0, drive);
    cmd.brake = std::max(0.0, -drive);
    double f = p_.speed_preview / p_.knot_dt - 1;
    if (f < 0) {
        cmd.speed = m.vx + (f + 1) * (plan_[0].speed - m.vx);
    } else {
        int i = std::min(static_cast<int>(f), N - 1), j = std::min(i + 1, N - 1);
        cmd.speed = plan_[i].speed + (f - i) * (plan_[j].speed - plan_[i].speed);
    }
    cmd.speed = std::max(0.0, cmd.speed);
    if (p_.stop_beyond >= 0 && !path_.closed()) {
        double cap = end_cap(here.s + m.vx * p_.latency);
        if (cmd.speed > cap) {
            cmd.speed = cap;
            if (m.vx > cap) cmd.throttle = 0, cmd.brake = std::max(cmd.brake, std::min(1.0, 0.3 * (m.vx - cap)));
        }
    }
    const double edge = edge_at(here), drift = std::abs(here.e) - (edge - p_.boundary_margin);
    stats_.recovering = drift > 0;
    if (drift > 0) {
        double cap = std::max(p_.recover_min_speed, m.vx * (1 - p_.recover_gain * drift));
        if (cap < cmd.speed) {
            cmd.speed = cap;
            cmd.throttle = 0;
            cmd.brake = std::max(cmd.brake, std::min(1.0, p_.recover_gain * drift));
        }
    }
    const bool danger =
        p_.emergency_stop && (std::abs(here.e) > edge || (plan_crashed && stats_.plan_crash_time <= p_.emergency_time));
    stats_.emergency = danger && m.vx > p_.recover_min_speed;
    if (stats_.emergency) {
        cmd.speed = 0;
        cmd.throttle = 0;
        cmd.brake = 1;
    } else if (danger) {
        cmd.speed = std::min(cmd.speed, 0.5 * p_.recover_min_speed);
        if (std::abs(here.e) > edge) {
            double cp = std::cos(m.yaw), sp = std::sin(m.yaw), half = model_.wheelbase / 2, tx, ty;
            path_.point(here.s + std::max(3.0, std::abs(here.e)), tx, ty);
            double dx = tx - (m.x - half * cp), dy = ty - (m.y - half * sp);
            double lx = dx * cp + dy * sp, ly = -dx * sp + dy * cp;
            double delta = lx > 0 ? std::atan(2 * model_.wheelbase * ly / std::max(1.0, lx * lx + ly * ly))
                                  : (ly > 0 ? 1.0 : -1.0);
            cmd.rack = std::clamp(model_.rack_for_steer(delta), -rack_limit_, rack_limit_);
            cmd.rack_rate = 0;
        }
        if (std::abs(here.e) > edge + p_.stranded) {
            cmd.speed = 0;
            cmd.throttle = 0;
            cmd.brake = 1;
            stats_.emergency = true;
        }
    }
    cmd.accel = (cmd.speed - m.vx) / std::max(1e-3, p_.speed_preview);

    rack_now_ = cmd.rack;
    t_last_ = t;
    have_plan_ = true;

    stats_.solve_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    stats_.min_cost = rho;
    stats_.mean_cost = std::accumulate(cost_.begin(), cost_.begin() + K, 0.0) / K;
    stats_.effective_samples = 1 / sum2;
    stats_.temperature = lambda_;
    stats_.samples = K;
    stats_.crashed =
        static_cast<int>(std::count_if(crashed_.begin(), crashed_.begin() + K, [](int c) { return c > 0; }));
    stats_.culled =
        static_cast<int>(std::count_if(crashed_.begin(), crashed_.begin() + K, [](int c) { return c < 0; }));
    if (p_.adaptive_samples && stats_.solve_ms > 0) {
        double budget = 1000 * p_.solve_budget;
        solve_avg_ = solve_avg_ > 0 ? 0.7 * solve_avg_ + 0.3 * stats_.solve_ms : stats_.solve_ms;
        double f = stats_.solve_ms > 1.25 * budget ? 0.75 : std::clamp(budget / solve_avg_, 0.9, 1.04);
        active_ = static_cast<int>(std::lround(active_ * f));
    }
    stats_.lateral = here.e;
    stats_.progress = here.s;
    return cmd;
}

std::vector<std::vector<PlanPoint>> Controller::rollouts(int n) const {
    const int K = active_ > 0 ? std::min(active_, p_.samples) : p_.samples;
    std::vector<int> order(K);
    std::iota(order.begin(), order.end(), 0);
    n = std::clamp(n, 0, K);
    std::partial_sort(order.begin(), order.begin() + n, order.end(), [&](int a, int b) { return cost_[a] < cost_[b]; });
    std::vector<std::vector<PlanPoint>> out;
    for (int i = 0; i < n; i++)
        out.emplace_back(traj_.begin() + order[i] * knots_, traj_.begin() + (order[i] + 1) * knots_);
    return out;
}

std::vector<RolloutView> Controller::rollout_view(int n) const {
    std::vector<RolloutView> out;
    if (cost_.empty() || n <= 0) return out;
    const int K = active_ > 0 ? std::min(active_, p_.samples) : p_.samples;
    std::vector<int> order(K);
    std::iota(order.begin(), order.end(), 0);
    std::sort(order.begin(), order.end(), [&](int a, int b) { return cost_[a] < cost_[b]; });
    n = std::min(n, K);
    double rho = cost_[order[0]];
    for (int j = 0; j < n; j++) {
        int i = order[static_cast<size_t>(j) * K / n];
        RolloutView v;
        v.weight = std::exp(-(cost_[i] - rho) / std::max(1e-9, lambda_));
        v.crashed = crashed_[i];
        int len = v.crashed != 0 ? std::min(knots_, std::abs(v.crashed)) : knots_;
        v.points.assign(traj_.begin() + static_cast<long>(i) * knots_,
                        traj_.begin() + static_cast<long>(i) * knots_ + len);
        out.push_back(std::move(v));
    }
    return out;
}

}  // namespace mppi_controller
