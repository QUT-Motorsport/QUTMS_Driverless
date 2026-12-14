#pragma once

#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "mppi_controller/mppi.hpp"
#include "mppi_controller/path.hpp"
#include "vehicle_dynamics/model.hpp"
#include "vehicle_dynamics_sim/track.hpp"

namespace track_eval {

namespace mc = mppi_controller;
namespace vd = vehicle_dynamics;
using vehicle_dynamics_sim::Track;

struct Pose {
    double x = 0, y = 0, yaw = 0;
};

struct Context {
    const vd::Model* model = nullptr;
    std::map<std::string, double> settings;
    const Track* truth = nullptr;
    double get(const std::string& k, double fallback) const {
        auto it = settings.find(k);
        return it == settings.end() ? fallback : it->second;
    }
};

class Planner {
   public:
    virtual ~Planner() = default;
    virtual bool plan(const Track& map, const Pose& car, mc::Path& out) = 0;
};

class Driver {
   public:
    virtual ~Driver() = default;
    virtual void set_path(const mc::Path& path) = 0;
    virtual mc::Command update(const mc::Measurement& m, double t) = 0;
    virtual double solve_ms() const { return 0; }
};

using PlannerFactory = std::function<std::unique_ptr<Planner>(const Context&)>;
using DriverFactory = std::function<std::unique_ptr<Driver>(const Context&)>;

struct Registered {
    PlannerFactory make;
    std::string about;
};
struct RegisteredDriver {
    DriverFactory make;
    std::string about;
};

std::map<std::string, Registered>& planners();
std::map<std::string, RegisteredDriver>& drivers();

}  // namespace track_eval
