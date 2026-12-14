#include <gtest/gtest.h>

#include <cmath>
#include <cstdlib>

#include "mppi_controller/closed_loop.hpp"
#include "mppi_controller/corridor.hpp"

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

}  // namespace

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

TEST(Path, OpenCarriesOnPastItsEnds) {
    Path p({0, 10, 20}, {0, 0, 0});
    ASSERT_FALSE(p.closed());
    EXPECT_NEAR(p.length(), 20, 1e-9);
    Projection q = p.project(25, 1);
    EXPECT_NEAR(q.s, 25, 1e-9);
    EXPECT_NEAR(q.e, 1, 1e-9);
    q = p.project(-3, -2);
    EXPECT_NEAR(q.s, -3, 1e-9);
    EXPECT_NEAR(q.e, -2, 1e-9);
    EXPECT_NEAR(p.project(12.3, 0.4, 40, 3, 10).s, 12.3, 1e-9);
}

std::vector<std::array<double, 2>> ring_cones(double r = 15, double half = 1.6) {
    std::vector<std::array<double, 2>> c;
    for (int side : {-1, 1}) {
        double rr = r + side * half;
        int n = static_cast<int>(2 * M_PI * rr / 2.5);
        for (int i = 0; i < n; i++) {
            double a = 2 * M_PI * i / n;
            c.push_back({rr * std::cos(a), rr * std::sin(a)});
        }
    }
    return c;
}

void check_ring(const Corridor& c, double r, double& off, double& narrowest) {
    off = 0, narrowest = 1e9;
    const Path& p = c.path;
    for (size_t i = 0; i < p.x().size(); i++) {
        off = std::max(off, std::abs(std::hypot(p.x()[i], p.y()[i]) - r));
        narrowest = std::min({narrowest, p.left_width(p.s()[i]), p.right_width(p.s()[i])});
    }
}

TEST(Corridor, EdgesFromCones) {
    Corridor c = build_corridor(circle(15), ring_cones());
    ASSERT_TRUE(c.ok);
    ASSERT_TRUE(c.path.closed());
    double off, narrowest;
    check_ring(c, 15, off, narrowest);
    EXPECT_LT(off, 0.05);
    EXPECT_NEAR(narrowest, 1.5, 0.05);
    EXPECT_TRUE(c.inside.empty());
}

TEST(Corridor, FalseConeInsideIsDropped) {
    auto cones = ring_cones();
    cones.push_back({15.2, 0.3});
    cones.push_back({-14.6, -1.0});
    Corridor c = build_corridor(circle(15), cones);
    ASSERT_TRUE(c.ok);
    double off, narrowest;
    check_ring(c, 15, off, narrowest);
    EXPECT_EQ(c.inside.size(), 2u);
    EXPECT_LT(off, 0.05);
    EXPECT_GT(narrowest, 1.4);
}

TEST(Corridor, BentReferenceIsStraightened) {
    std::vector<double> x, y;
    for (int i = 0; i <= 400; i++) {
        double a = 2 * M_PI * i / 400, s = 15 * a, r = 15 - std::max(0.0, 1 - std::abs(s - 40) / 3);
        x.push_back(r * std::cos(a));
        y.push_back(r * std::sin(a));
    }
    Corridor c = build_corridor(Path(x, y), ring_cones());
    ASSERT_TRUE(c.ok);
    double off, narrowest;
    check_ring(c, 15, off, narrowest);
    EXPECT_LT(off, 0.15);
    EXPECT_GT(narrowest, 1.3);
}

TEST(Corridor, FakeConesOutsideDoNotWiden) {
    auto cones = ring_cones();
    for (int i = 0; i < 5; i++) {
        double a = 0.5 + 0.06 * i, r = 15 + 2.8;
        cones.push_back({r * std::cos(a), r * std::sin(a)});
    }
    Corridor c = build_corridor(circle(15), cones);
    ASSERT_TRUE(c.ok);
    double off, narrowest, widest = 0;
    check_ring(c, 15, off, narrowest);
    for (double s : c.path.s()) widest = std::max({widest, c.path.left_width(s), c.path.right_width(s)});
    EXPECT_LT(off, 0.05);
    EXPECT_LT(widest, 1.55);
    EXPECT_EQ(c.outside.size(), 5u);
}

TEST(Corridor, TracedWithoutColoursOrPath) {
    auto cones = ring_cones();
    cones.push_back({15.2, 0.3});
    for (int i = 0; i < 5; i++) {
        double a = 2.0 + 0.06 * i, r = 15 + 2.8;
        cones.push_back({r * std::cos(a), r * std::sin(a)});
    }
    Path centre = trace_centre(cones, 0.4, -15.5, 0.05);
    ASSERT_FALSE(centre.empty());
    EXPECT_TRUE(centre.closed());
    Corridor c = build_corridor(centre, cones);
    ASSERT_TRUE(c.ok);
    double off, narrowest;
    check_ring(c, 15, off, narrowest);
    EXPECT_LT(off, 0.15);
    EXPECT_GT(narrowest, 1.3);
}

TEST(Params, ByName) {
    Params p;
    EXPECT_TRUE(set_param(p, "samples", 77));
    EXPECT_TRUE(set_param(p, "w_progress", 3.5));
    EXPECT_FALSE(set_param(p, "nope", 1));
    EXPECT_EQ(p.samples, 77);
    EXPECT_DOUBLE_EQ(get_param(p, "w_progress"), 3.5);
    for (const auto& n : param_names()) EXPECT_FALSE(std::isnan(get_param(p, n))) << n;
}

TEST(Controller, DrivesAnOpenCorridorFromOffCentre) {
    if (!std::getenv("QUTMS_TYRE_DIR")) GTEST_SKIP() << "QUTMS_TYRE_DIR not set";
    vehicle_dynamics::Model model = vehicle_dynamics::load("qev6");
    std::vector<double> x, y;
    for (int i = 0; i <= 48; i++) x.push_back(0.25 * i), y.push_back(0.0);
    Params p;
    p.samples = 64;
    p.half_width = 1.5;
    p.stop_beyond = 3.0;
    Controller ctl(model, p);
    ctl.set_path(Path(x, y));
    ASSERT_FALSE(ctl.path().closed());
    ClosedLoopOptions o;
    o.time = 5;
    o.start_x = 0.5;
    o.start_y = 0.55;
    o.start_yaw = 0.1;
    ClosedLoopResult r = run_closed_loop(model, ctl, {}, o);
    EXPECT_GT(r.distance, 6.0);
    EXPECT_GT(r.max_speed, 2.0);
}

TEST(Controller, LapsAnOval) {
    if (!std::getenv("QUTMS_TYRE_DIR")) GTEST_SKIP() << "QUTMS_TYRE_DIR not set";
    vehicle_dynamics::Model model = vehicle_dynamics::load("qev6");
    std::vector<double> x, y;
    oval(30, 9, x, y);
    Params p;
    p.samples = 64;
    p.half_width = 1.5;
    Controller ctl(model, p);
    ctl.set_path(Path(x, y));
    ASSERT_TRUE(ctl.path().closed());
    ClosedLoopOptions o;
    o.time = 12;
    o.start_x = 0;
    o.start_y = -9;
    o.start_yaw = 0;
    ClosedLoopResult r = run_closed_loop(model, ctl, {}, o);
    EXPECT_FALSE(r.left_track);
    EXPECT_LT(r.max_lateral, 1.0);
    EXPECT_GT(r.mean_speed, 6.0);
}
