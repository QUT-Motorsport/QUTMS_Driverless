#pragma once

#include "vehicle_dynamics/model.hpp"

namespace vehicle_dynamics {

struct WheelRates {
    double heave, roll;                  // N/m
    double heave_damping, roll_damping;  // N s/m
};
WheelRates wheel_rates(const Model& m, int axle, double s = 0, double ds = 0.0005, double dv = 0.02);

State equilibrium(const Model& m, double u = 0);

struct Stiffness {
    double roll;                                       // N m/deg
    double ride_front, ride_rear;                      // N/m
    double ride_frequency_front, ride_frequency_rear;  // Hz
};
Stiffness stiffness(const Model& m, double u = 15);

struct StepSteer {
    double yaw_rate, ay, rack_force, steering_torque, roll, lltd_front, speed;
};
StepSteer step_steer(const Model& m, double speed = 50 / 3.6, double rack = 0.006, double duration = 3.5,
                     double dt = 0.001, double settle = 1.0, double ramp = 0.15);

}  // namespace vehicle_dynamics
