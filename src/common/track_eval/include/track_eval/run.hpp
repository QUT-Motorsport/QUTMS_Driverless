#pragma once

#include <string>
#include <vector>

#include "track_eval/algorithm.hpp"

namespace track_eval {

struct RunOptions {
    int laps = 2;
    double time_limit = 120;      // s
    double stuck_time = 10;       // s
    double rate = 20;             // Hz
    double latency = 0.04;        // s
    double rack_rate = 0.15;      // m/s
    double strike_penalty = 2.0;  // s per cone
};

struct RunResult {
    std::string outcome;            // ok, exit, stuck, timeout, no_path
    std::vector<double> lap_times;  // s
    int strikes = 0;
    double time = 0, distance = 0, max_offset = 0, mean_solve_ms = 0;
    double path_error = 0;  // m
    double end_x = 0, end_y = 0, end_offset = 0, end_width = 0;
};

RunResult run(const Track& truth, const Track& map, Planner& planner, Driver& driver, const vd::Model& model,
              const RunOptions& o);

}  // namespace track_eval
