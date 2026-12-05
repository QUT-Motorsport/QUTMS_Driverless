// MPPI on a kinematic bicycle model
#pragma once

#include <random>
#include <vector>

#include "mppi_controller/bicycle.hpp"
#include "mppi_controller/path.hpp"

namespace mppi_controller {

struct Params {
    int samples = 500;
    double horizon = 2.0;  // s
    double dt = 0.05;      // s
    unsigned seed = 1;
    double steer_sigma = 0.08;  // rad
    double accel_sigma = 1.5;   // m/s2
    double noise_smoothing = 0.6;
    double temperature = 2.0;

    double max_speed = 8.0;       // m/s
    double max_lat_accel = 6.0;   // m/s2
    double half_width = 1.5;      // m
    double car_half_width = 0.8;  // m

    double w_progress = 10.0;
    double w_lateral = 10.0;
    double w_boundary = 500.0;
    double w_speed = 10.0;
    double w_lat_accel = 5.0;
    double w_steer_rate = 0.5;
};

struct Command {
    bool valid = false;
    double steer = 0;  // rad, + left
    double accel = 0;  // m/s2
    double speed = 0;  // m/s
};

class Controller {
   public:
    explicit Controller(const Bicycle& model, const Params& params = {});

    void set_path(const Path& path);
    void reset();
    Command update(const BicycleState& now);

   private:
    struct Control {
        double steer, accel;
    };
    double rollout(BicycleState s, const std::vector<Control>& u) const;
    double edge_at(const Projection& pr) const;

    Bicycle model_;
    Params p_;
    Path path_;
    int steps_;
    std::vector<Control> plan_;
    std::mt19937 rng_;
};

}
