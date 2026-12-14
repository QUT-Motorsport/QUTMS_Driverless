#pragma once

#include <yaml-cpp/yaml.h>

#include <stdexcept>
#include <string>
#include <vector>

namespace vehicle_dynamics {

struct CarError : std::runtime_error {
    using std::runtime_error::runtime_error;
};

std::string vehicles_dir();

std::vector<std::string> available(const std::string& dir = "");

// name defaults to QUTMS_VEHICLE
YAML::Node load_car(const std::string& name = "", const std::string& dir = "");

double num(const YAML::Node& n, const std::string& key, double def);
bool flag(const YAML::Node& n, const std::string& key, bool def);
std::string text(const YAML::Node& n, const std::string& key, const std::string& def = "");
void table(const YAML::Node& n, const std::string& key, std::vector<double>& xs, std::vector<double>& ys);

}  // namespace vehicle_dynamics
