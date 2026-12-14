#include "vehicle_dynamics/simulator.hpp"

namespace vehicle_dynamics {

Simulator::Simulator(const Model& m, double step, Road road) : model(m), dt(step), road_(std::move(road)) {}

Wheels Simulator::road_at(double d) const {
    if (!road_) return {0, 0, 0, 0};
    double wb = model.wheelbase;
    return {road_(true, d + wb), road_(false, d + wb), road_(true, d), road_(false, d)};
}

void Simulator::step(State& x, const Controls& c) {
    Wheels r = road_at(distance);
    model.derivative(x, c, k1_, nullptr, r);
    for (int i = 0; i < N; i++) tmp_[i] = x[i] + 0.5 * dt * k1_[i];
    r = road_at(distance + 0.5 * dt * x[U]);
    model.derivative(tmp_, c, k2_, nullptr, r);
    for (int i = 0; i < N; i++) tmp_[i] = x[i] + 0.5 * dt * k2_[i];
    model.derivative(tmp_, c, k3_, nullptr, r);
    for (int i = 0; i < N; i++) tmp_[i] = x[i] + dt * k3_[i];
    r = road_at(distance + dt * x[U]);
    model.derivative(tmp_, c, k4_, nullptr, r);
    double u0 = x[U];
    for (int i = 0; i < N; i++) x[i] += dt / 6.0 * (k1_[i] + 2 * k2_[i] + 2 * k3_[i] + k4_[i]);
    distance += 0.5 * (u0 + x[U]) * dt;
}

Outputs Simulator::outputs(const State& x, const Controls& c) const {
    Outputs o;
    State dx;
    model.derivative(x, c, dx, &o, road_at(distance));
    return o;
}

}  // namespace vehicle_dynamics
