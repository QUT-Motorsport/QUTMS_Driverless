#include "mppi_controller/mppi.hpp"

#include <algorithm>
#include <cmath>

namespace mppi_controller {

Controller::Controller(const Bicycle& model, const Params& params)
    : model_(model), p_(params), steps_(std::max(1, static_cast<int>(std::lround(p_.horizon / p_.dt)))), rng_(p_.seed) {
    reset();
}

void Controller::set_path(const Path& path) {
    path_ = path;
    if (!path_.empty()) path_.speed_profile(p_.max_lat_accel, model_.max_brake, p_.max_speed);
}

void Controller::reset() { plan_.assign(steps_, {0, 0}); }

double Controller::edge_at(const Projection& pr) const {
    double w = path_.has_widths() ? (pr.e >= 0 ? path_.left_width(pr.s) : path_.right_width(pr.s)) : p_.half_width;
    return w - p_.car_half_width;
}

double Controller::rollout(BicycleState s, const std::vector<Control>& u) const {
    Projection pr = path_.project(s.x, s.y);
    double cost = 0, progress = 0;
    for (const Control& c : u) {
        double steer = s.steer;
        model_.step(s, c.steer, c.accel, p_.dt);
        Projection next = path_.project(s.x, s.y, pr.seg, 5, 20);
        progress += path_.advance(pr.s, next.s);
        pr = next;

        double out = std::max(0.0, std::abs(pr.e) - edge_at(pr));
        double fast = std::max(0.0, s.v - path_.safe_speed(pr.s));
        double lat = std::max(0.0, std::abs(model_.lat_accel(s)) - p_.max_lat_accel);
        double rate = (s.steer - steer) / p_.dt;
        cost += p_.dt * (p_.w_lateral * pr.e * pr.e + p_.w_boundary * out * out + p_.w_speed * fast * fast +
                         p_.w_lat_accel * lat * lat + p_.w_steer_rate * rate * rate);
    }
    return cost - p_.w_progress * progress;
}

Command Controller::update(const BicycleState& now) {
    Command cmd;
    if (path_.empty()) return cmd;
    std::rotate(plan_.begin(), plan_.begin() + 1, plan_.end());
    plan_.back() = steps_ > 1 ? plan_[steps_ - 2] : plan_.back();

    const double b = p_.noise_smoothing, sb = std::sqrt(1 - b * b);
    std::normal_distribution<double> noise;
    std::vector<std::vector<Control>> samples(p_.samples, plan_);
    std::vector<double> cost(p_.samples);
    for (int i = 0; i < p_.samples; i++) {
        double es = noise(rng_), ea = noise(rng_);
        for (int k = 0; k < steps_ && i > 0; k++) {
            es = b * es + sb * noise(rng_);
            ea = b * ea + sb * noise(rng_);
            Control& c = samples[i][k];
            c.steer = std::clamp(c.steer + p_.steer_sigma * es, -model_.max_steer, model_.max_steer);
            c.accel = std::clamp(c.accel + p_.accel_sigma * ea, -model_.max_brake, model_.max_accel);
        }
        cost[i] = rollout(now, samples[i]);
    }

    const double best = *std::min_element(cost.begin(), cost.end());
    double total = 0;
    std::vector<Control> mean(steps_, {0, 0});
    for (int i = 0; i < p_.samples; i++) {
        double w = std::exp(-(cost[i] - best) / p_.temperature);
        total += w;
        for (int k = 0; k < steps_; k++) {
            mean[k].steer += w * samples[i][k].steer;
            mean[k].accel += w * samples[i][k].accel;
        }
    }
    for (int k = 0; k < steps_; k++) plan_[k] = {mean[k].steer / total, mean[k].accel / total};

    cmd.valid = true;
    cmd.steer = plan_[0].steer;
    cmd.accel = plan_[0].accel;
    cmd.speed = std::max(0.0, now.v + cmd.accel * p_.dt);
    return cmd;
}

}
