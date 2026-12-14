#pragma once

#include <array>
#include <functional>
#include <limits>
#include <vector>

#include "mppi_controller/mppi.hpp"

namespace mppi_controller {

struct ClosedLoopOptions {
    double time = 60;  // s
    int laps = 0;
    double rate = 20;         // Hz
    double latency = 0.0;     // s
    double plant_dt = 0.001;  // s
    double rack_rate = 0.15, kp = 0.6, ki = 0.8, brake_gain = 0.3;
    bool direct_drive = false;
    double start_x = 0, start_y = 0, start_yaw = 0, start_speed = 0;  // base_footprint
    bool pure_pursuit = false;
    double pp_speed = 20.0, pp_lateral_accel = 11.8;  // m/s, m/s2
};

struct ClosedLoopResult {
    std::vector<double> lap_times, solve_ms;
    double time = 0, distance = 0, mean_speed = 0, max_speed = 0, max_lateral = 0, max_ay = 0, max_sideslip = 0;
    double min_cone_distance = std::numeric_limits<double>::infinity();
    int cone_strikes = 0;
    bool left_track = false;
    double mean_effective_samples = 0;
};

using Cones = std::vector<std::array<double, 2>>;
using ClosedLoopLog = std::function<void(double, const vd::State&, const Command&)>;

ClosedLoopResult run_closed_loop(const vd::Model& plant, Controller& ctl, const Cones& cones,
                                 const ClosedLoopOptions& o, const ClosedLoopLog& log = nullptr);

}  // namespace mppi_controller
