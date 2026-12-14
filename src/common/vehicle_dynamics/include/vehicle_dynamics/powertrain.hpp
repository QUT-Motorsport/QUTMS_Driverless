#pragma once

#include <yaml-cpp/yaml.h>

#include <vector>

namespace vehicle_dynamics {

// rpm, N m
void torque_envelope(const YAML::Node& car, std::vector<double>& rpm, std::vector<double>& torque, double soc = -1,
                     int n = 61);

}  // namespace vehicle_dynamics
