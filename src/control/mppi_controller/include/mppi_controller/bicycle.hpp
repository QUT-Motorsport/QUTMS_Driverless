// kinematic bicycle model about mid wheelbase
#pragma once

namespace mppi_controller {

struct BicycleState {
    double x = 0, y = 0, yaw = 0, v = 0, steer = 0;
};

struct Bicycle {
    double wheelbase = 1.526;   // m
    double max_steer = 0.28;    // rad
    double steer_rate = 0.5;    // rad/s
    double max_accel = 4.0;     // m/s2
    double max_brake = 6.0;     // m/s2

    void step(BicycleState& s, double steer, double accel, double dt) const;
    double lat_accel(const BicycleState& s) const;
};

}
