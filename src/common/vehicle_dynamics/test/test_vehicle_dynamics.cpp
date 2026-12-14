// needs QUTMS_TYRE_DIR
#include <gtest/gtest.h>

#include <cmath>
#include <cstdlib>
#include <memory>

#include "vehicle_dynamics/analysis.hpp"
#include "vehicle_dynamics/car.hpp"

using namespace vehicle_dynamics;

namespace {

YAML::Node car() {
    static YAML::Node c = load_car("qev6", VEHICLES_DIR);
    return c;
}

const Model& model() {
    static std::unique_ptr<Model> m;
    if (!m) m = std::make_unique<Model>(car());
    return *m;
}

#define NEEDS_TYRES() \
    if (!std::getenv("QUTMS_TYRE_DIR")) GTEST_SKIP() << "QUTMS_TYRE_DIR not set"

}  // namespace

TEST(Car, LayersAndDerivedGeometry) {
    YAML::Node c = car();
    EXPECT_NEAR(num(c, "geometry.wheelbase", 0), 1.526097, 1e-6);
    EXPECT_EQ(num(c, "steering.actuator.max_position", 0), 9500);
}

TEST(Kinematics, StaticAlignment) {
    Tables t = build_tables(car());
    EXPECT_NEAR(t.corners[0].camber0, -2.3907, 2e-3);
    EXPECT_NEAR(t.corners[0].toe0, -0.6580, 2e-3);
    EXPECT_NEAR(t.corners[2].camber0, -0.6340, 2e-3);
    EXPECT_NEAR(t.corners[2].toe0, 0.0, 2e-3);
}

TEST(Kinematics, CornerClosesAtTravel) {
    const YAML::Node hp = car()["hardpoints"];
    Vec3 axis = unit(point(hp["front_left"], "toe_inner") - point(hp["front_right"], "toe_inner"));
    Corner c(hp["front_left"], true, true, axis);
    Pose u = c.solve(30.0, 10.0);
    EXPECT_NEAR(u.WC.z, c.WC.z + 30.0, 1e-6);
    for (double r : c.residual(u.x, 30.0, 10.0)) EXPECT_LT(std::abs(r), 1e-9);
}

TEST(Model, Mass) {
    NEEDS_TYRES();
    EXPECT_NEAR(model().M, 313.296, 1e-3);
}

TEST(Model, Equilibrium) {
    NEEDS_TYRES();
    State x = equilibrium(model(), 15.0), dx;
    model().derivative(x, Controls{}, dx);
    const int vel[] = {W, P, Q, ZWD, ZWD + 1, ZWD + 2, ZWD + 3};
    const int pos[] = {Z, PHI, THETA, ZW, ZW + 1, ZW + 2, ZW + 3};
    for (int i : vel) EXPECT_LT(std::abs(dx[i]), 1e-5);
    for (int i : pos) EXPECT_LT(std::abs(x[i]), 0.005);
}

TEST(Model, WheelRate) {
    NEEDS_TYRES();
    EXPECT_NEAR(wheel_rates(model(), 0).heave / 1000, 70.5, 0.1);
}

TEST(Model, RollStiffness) {
    NEEDS_TYRES();
    EXPECT_NEAR(stiffness(model()).roll, 557.9, 1.0);
}

TEST(Model, StepSteer) {
    NEEDS_TYRES();
    StepSteer r = step_steer(model());
    EXPECT_NEAR(deg(r.yaw_rate), -28.47, 0.1);
    EXPECT_NEAR(r.ay / G, -0.703, 0.003);
    EXPECT_NEAR(r.rack_force, -696, 5);
    EXPECT_NEAR(r.steering_torque, 9.73, 0.1);
    EXPECT_NEAR(deg(r.roll), -0.595, 0.005);
    EXPECT_NEAR(r.lltd_front, 0.389, 0.002);
}
