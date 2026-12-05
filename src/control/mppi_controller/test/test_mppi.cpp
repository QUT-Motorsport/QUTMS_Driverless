#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "mppi_controller/mppi.hpp"

using namespace mppi_controller;

namespace {

Path circle(double r, int n = 200) {
    std::vector<double> x, y;
    for (int i = 0; i <= n; i++) {
        double a = 2 * M_PI * i / n;
        x.push_back(r * std::cos(a));
        y.push_back(r * std::sin(a));
    }
    return Path(x, y);
}

void oval(double straight, double r, std::vector<double>& x, std::vector<double>& y) {
    for (double s = 0; s < straight; s += 0.5) x.push_back(s), y.push_back(-r);
    for (int i = 0; i < 60; i++) {
        double a = -M_PI / 2 + M_PI * i / 60;
        x.push_back(straight + r * std::cos(a)), y.push_back(r * std::sin(a));
    }
    for (double s = straight; s > 0; s -= 0.5) x.push_back(s), y.push_back(r);
    for (int i = 0; i <= 60; i++) {
        double a = M_PI / 2 + M_PI * i / 60;
        x.push_back(r * std::cos(a)), y.push_back(r * std::sin(a));
    }
}

}

TEST(Path, Circle) {
    Path p = circle(10);
    ASSERT_TRUE(p.closed());
    EXPECT_NEAR(p.length(), 2 * M_PI * 10, 0.05);
    Projection q = p.project(11, 0);
    EXPECT_NEAR(q.e, -1.0, 0.01);
    EXPECT_NEAR(std::cos(q.heading), 0.0, 0.02);
    EXPECT_NEAR(p.curvature(5.0), 0.1, 0.002);
    p.speed_profile(9.81, 9.81, 50);
    EXPECT_NEAR(p.safe_speed(20.0), std::sqrt(98.1), 0.1);
    EXPECT_NEAR(p.advance(p.length() - 1, 1), 2.0, 1e-9);
    EXPECT_NEAR(p.advance(1, p.length() - 1), -2.0, 1e-9);
}

TEST(Bicycle, TurningRadius) {
    Bicycle car;
    BicycleState s;
    s.v = 3, s.steer = 0.2;
    for (int i = 0; i < 1000; i++) car.step(s, 0.2, 0, 0.001);
    double radius = std::hypot(car.wheelbase / std::tan(0.2), car.wheelbase / 2);
    EXPECT_NEAR(s.yaw, 3.0 / radius, 1e-3);
}

TEST(Controller, LapsAnOval) {
    std::vector<double> x, y;
    oval(30, 10, x, y);
    Path path(x, y);
    ASSERT_TRUE(path.closed());
    Bicycle car;
    Controller controller(car);
    controller.set_path(path);

    BicycleState s;
    s.y = -10;
    Projection at = path.project(s.x, s.y);
    double distance = 0, worst = 0;
    for (int i = 0; i < 800 && distance < path.length(); i++) {
        Command cmd = controller.update(s);
        ASSERT_TRUE(cmd.valid);
        for (int k = 0; k < 10; k++) car.step(s, cmd.steer, cmd.accel, 0.005);
        Projection next = path.project(s.x, s.y);
        distance += path.advance(at.s, next.s);
        worst = std::max(worst, std::abs(next.e));
        at = next;
    }
    EXPECT_GE(distance, path.length());
    EXPECT_LT(worst, 0.7);
}
