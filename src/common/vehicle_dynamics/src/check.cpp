// ros2 run vehicle_dynamics check [vehicle] [--tyre-dir DIR] [--step-steer]
#include <chrono>
#include <cstdio>
#include <cstring>
#include <exception>
#include <string>

#include "vehicle_dynamics/analysis.hpp"
#include "vehicle_dynamics/car.hpp"

using namespace vehicle_dynamics;

int main(int argc, char** argv) {
    std::string vehicle, tyre_dir;
    bool steer = false;
    for (int i = 1; i < argc; i++) {
        std::string a = argv[i];
        if (a == "--step-steer") {
            steer = true;
        } else if (a == "--tyre-dir" && i + 1 < argc) {
            tyre_dir = argv[++i];
        } else if (a == "-h" || a == "--help") {
            std::printf("usage: check [vehicle] [--tyre-dir DIR] [--step-steer]\n");
            return 0;
        } else if (a.rfind("--ros-args", 0) == 0) {
            break;
        } else {
            vehicle = a;
        }
    }
    using clock = std::chrono::steady_clock;
    auto secs = [](clock::time_point t0) { return std::chrono::duration<double>(clock::now() - t0).count(); };
    try {
        auto t0 = clock::now();
        Model m = load(vehicle, tyre_dir);
        std::printf("%s: built in %.1f s\n", m.name.c_str(), secs(t0));
        std::printf("mass %.3f kg, sprung %.3f kg, sprung cg [%.4f, %.4f, %.4f] m\n", m.M, m.Ms, m.scg.x / 1000,
                    m.scg.y / 1000, m.scg.z / 1000);
        std::printf("inertia Ixx %.2f Iyy %.2f Izz %.2f kg m2, wheelbase %.4f m\n", m.Ixx, m.Iyy, m.Izz, m.wheelbase);
        std::printf("static loads %.1f %.1f %.1f %.1f N\n", m.Fz0[0], m.Fz0[1], m.Fz0[2], m.Fz0[3]);
        const char* names[4] = {"FL", "FR", "RL", "RR"};
        for (int i = 0; i < 4; i++)
            std::printf("  %s camber %+.4f toe %+.4f deg\n", names[i], m.tables.corners[i].camber0,
                        m.tables.corners[i].toe0);
        for (int a = 0; a < 2; a++) {
            WheelRates w = wheel_rates(m, a);
            std::printf("%s wheel rate heave %.2f roll %.2f N/mm\n", a == 0 ? "front" : "rear", w.heave / 1000,
                        w.roll / 1000);
        }
        Stiffness s = stiffness(m);
        std::printf("roll stiffness %.1f N m/deg, ride %.2f / %.2f Hz\n", s.roll, s.ride_frequency_front,
                    s.ride_frequency_rear);
        if (m.rack_dof)
            std::printf("rack %.2f mm, road wheel angle at full rack %.2f deg\n", m.max_rack,
                        deg(m.steer_for_rack(m.max_rack / 1000)));
        if (steer) {
            t0 = clock::now();
            StepSteer r = step_steer(m);
            std::printf(
                "step steer: yaw rate %.2f deg/s, ay %.3f g, roll %.3f deg, rack force %.0f N, steering torque %.2f N "
                "m,"
                " front LLTD %.3f (%.2f s)\n",
                deg(r.yaw_rate), r.ay / G, deg(r.roll), r.rack_force, r.steering_torque, r.lltd_front, secs(t0));
        }
    } catch (const std::exception& e) {
        std::fprintf(stderr, "%s\n", e.what());
        return 1;
    }
    return 0;
}
