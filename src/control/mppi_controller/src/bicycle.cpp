#include "mppi_controller/bicycle.hpp"

#include <algorithm>
#include <cmath>

namespace mppi_controller {

void Bicycle::step(BicycleState& s, double steer, double accel, double dt) const {
    double target = std::clamp(steer, -max_steer, max_steer);
    s.steer += std::clamp(target - s.steer, -steer_rate * dt, steer_rate * dt);
    s.v = std::max(0.0, s.v + std::clamp(accel, -max_brake, max_accel) * dt);

    double slip = std::atan(0.5 * std::tan(s.steer));
    s.x += s.v * std::cos(s.yaw + slip) * dt;
    s.y += s.v * std::sin(s.yaw + slip) * dt;
    s.yaw += s.v * std::cos(slip) * std::tan(s.steer) / wheelbase * dt;
}

double Bicycle::lat_accel(const BicycleState& s) const { return s.v * s.v * std::tan(s.steer) / wheelbase; }

}
