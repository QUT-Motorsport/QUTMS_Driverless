#pragma once

#include <functional>

#include "vehicle_dynamics/model.hpp"

namespace vehicle_dynamics {

class Simulator {
   public:
    // ground height (m) at (left, distance)
    using Road = std::function<double(bool, double)>;

    explicit Simulator(const Model& model, double dt = 0.001, Road road = nullptr);
    void step(State& x, const Controls& c);
    Outputs outputs(const State& x, const Controls& c) const;

    const Model& model;
    double dt, distance = 0;

   private:
    Wheels road_at(double d) const;
    Road road_;
    State k1_, k2_, k3_, k4_, tmp_;
};

}  // namespace vehicle_dynamics
