// ros2 run mppi_controller bench [--track small_track] [--laps 3] [--time 90] [--set name=value ...] [--csv file]
#include <algorithm>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <numeric>
#include <string>
#include <vector>

#include "mppi_controller/closed_loop.hpp"
#include "mppi_controller/corridor.hpp"
#include "vehicle_dynamics_sim/track.hpp"

namespace mc = mppi_controller;
namespace vd = vehicle_dynamics;
namespace fs = std::filesystem;

namespace {

std::string find_track(const std::string& name) {
    if (fs::exists(name)) return name;
    std::vector<fs::path> dirs;
    for (auto [pkg, sub] : {std::pair{"vehicle_dynamics_sim", "tracks"}, std::pair{"qutms_sim", "worlds"}}) {
        try {
            dirs.push_back(fs::path(ament_index_cpp::get_package_share_directory(pkg)) / sub);
        } catch (const std::exception&) {
        }
    }
    dirs.push_back("src/common/vehicle_dynamics_sim/tracks");
    dirs.push_back("src/QUTMS_AV_Sim/qutms_sim/worlds");
    for (const auto& d : dirs)
        if (fs::exists(d / (name + ".csv"))) return (d / (name + ".csv")).string();
    return "";
}

double percentile(std::vector<double> v, double q) {
    if (v.empty()) return 0;
    std::sort(v.begin(), v.end());
    return v[std::min(v.size() - 1, static_cast<size_t>(q * (v.size() - 1) + 0.5))];
}

int usage() {
    std::printf(
        "bench [--track name|csv] [--laps n] [--time s] [--vehicle name] [--tyre-dir dir] [--latency s] [--rate hz]\n"
        "      [--controller mppi|pp] [--pp-speed m/s] [--pp-lateral-accel g] [--start-offset m] [--start-speed m/s]\n"
        "      [--no-corridor] [--direct-drive] [--set name=value ...]\n"
        "      [--csv file]\nparameters:");
    for (const auto& n : mc::param_names()) std::printf(" %s", n.c_str());
    std::printf("\n");
    return 1;
}

}  // namespace

int main(int argc, char** argv) {
    std::string track_name = "small_track", vehicle, tyre_dir, csv;
    mc::Params p;
    mc::ClosedLoopOptions o;
    o.laps = 3;
    o.time = 120;
    bool width_set = false;
    double start_offset = 0;  // m
    bool corridor = true;
    for (int i = 1; i < argc; i++) {
        std::string a = argv[i];
        auto next = [&]() -> std::string { return i + 1 < argc ? argv[++i] : ""; };
        if (a == "--track")
            track_name = next();
        else if (a == "--laps")
            o.laps = std::stoi(next());
        else if (a == "--time")
            o.time = std::stod(next());
        else if (a == "--vehicle")
            vehicle = next();
        else if (a == "--tyre-dir")
            tyre_dir = next();
        else if (a == "--latency")
            o.latency = std::stod(next());
        else if (a == "--rate")
            o.rate = std::stod(next());
        else if (a == "--direct-drive")
            o.direct_drive = true;
        else if (a == "--start-offset")
            start_offset = std::stod(next());
        else if (a == "--start-speed")
            o.start_speed = std::stod(next());
        else if (a == "--no-corridor")
            corridor = false;
        else if (a == "--controller") {
            std::string c = next();
            if (c != "pp" && c != "mppi") return usage();
            o.pure_pursuit = c == "pp";
        } else if (a == "--pp-speed")
            o.pp_speed = std::stod(next());
        else if (a == "--pp-lateral-accel")
            o.pp_lateral_accel = std::stod(next()) * vd::G;
        else if (a == "--csv")
            csv = next();
        else if (a == "--set") {
            std::string kv = next();
            auto eq = kv.find('=');
            if (eq == std::string::npos || !mc::set_param(p, kv.substr(0, eq), std::stod(kv.substr(eq + 1)))) {
                std::printf("unknown parameter %s\n", kv.c_str());
                return usage();
            }
            width_set |= kv.substr(0, eq) == "half_width";
        } else
            return usage();
    }

    std::string path = find_track(track_name);
    vehicle_dynamics_sim::Track track;
    if (path.empty() || !track.load(path) || track.line.size() < 4) {
        std::printf("cannot load track %s\n", track_name.c_str());
        return 1;
    }
    std::vector<double> lx, ly;
    for (const auto& q : track.line) lx.push_back(q.x), ly.push_back(q.y);
    if (track.closed) lx.push_back(track.line.front().x), ly.push_back(track.line.front().y);
    mc::Cones cones;
    for (const auto* set : {&track.blue, &track.yellow, &track.orange})
        for (const auto& q : *set) cones.push_back({q.x, q.y});

    std::vector<double> widths;
    for (const auto& q : track.line) {
        double b = 1e9, y = 1e9;
        for (const auto& k : track.blue) b = std::min(b, vehicle_dynamics_sim::dist(q, k));
        for (const auto& k : track.yellow) y = std::min(y, vehicle_dynamics_sim::dist(q, k));
        widths.push_back(std::min(b, y) - 0.1);
    }
    if (!width_set) p.half_width = percentile(widths, 0.1);

    vd::Model model = vd::load(vehicle, tyre_dir);
    mc::Controller ctl(model, p);
    ctl.set_path(mc::Path(lx, ly));
    if (corridor) {
        mc::Path centre = mc::trace_centre(cones, o.start_x, o.start_y, o.start_yaw);
        mc::Corridor c = mc::build_corridor(centre, cones);
        if (c.ok) {
            ctl.set_path(c.path);
            std::printf("corridor %.0f m %s from %zu cones, %zu inside dropped, %zu outside ignored\n", c.path.length(),
                        c.path.closed() ? "loop" : "open", cones.size(), c.inside.size(), c.outside.size());
        } else {
            std::printf("no corridor, following the centreline\n");
        }
    }
    const mc::Params& q = ctl.params();
    o.start_x = track.start.x;
    o.start_y = track.start.y;
    o.start_yaw = track.start_heading;
    o.start_x -= start_offset * std::sin(o.start_yaw);
    o.start_y += start_offset * std::cos(o.start_yaw);
    std::printf("%s, %s: %.0f m %s, half width %.2f m (10th percentile, median %.2f)\n", model.name.c_str(),
                fs::path(path).stem().c_str(), ctl.path().length(), ctl.path().closed() ? "loop" : "open", q.half_width,
                percentile(widths, 0.5));
    std::printf("%d samples, %.2f s horizon, %d knots, rollout dt %.4f s (%.4f above %.1f m/s), %.0f Hz\n", q.samples,
                q.horizon, static_cast<int>(std::lround(q.horizon / q.knot_dt)), q.model_dt, q.model_dt_fast,
                q.fast_speed, o.rate);

    std::ofstream out;
    if (!csv.empty()) {
        out.open(csv);
        out << "t,x,y,psi,u,v,r,rack_cmd,speed_cmd\n";
    }
    int n = 0;
    mc::ClosedLoopLog log = nullptr;
    if (out)
        log = [&](double t, const vd::State& x, const mc::Command& c) {
            if (n++ % 20) return;
            out << t << ',' << x[vd::X] << ',' << x[vd::Y] << ',' << x[vd::PSI] << ',' << x[vd::U] << ',' << x[vd::V]
                << ',' << x[vd::R] << ',' << c.rack << ',' << c.speed << '\n';
        };
    mc::ClosedLoopResult r = mc::run_closed_loop(model, ctl, cones, o, log);

    for (size_t i = 0; i < r.lap_times.size(); i++) std::printf("lap %zu  %.2f s\n", i + 1, r.lap_times[i]);
    double mean_ms =
        r.solve_ms.empty() ? 0 : std::accumulate(r.solve_ms.begin(), r.solve_ms.end(), 0.0) / r.solve_ms.size();
    std::printf(
        "%s after %.1f s, %.0f m: mean %.2f m/s, top %.2f m/s, peak ay %.2f g, peak sideslip %.1f deg, max offset %.2f "
        "m "
        "(edge %.2f), nearest cone %.2f m, %d cone strikes\n",
        r.left_track ? "LEFT THE TRACK" : "ok", r.time, r.distance, r.mean_speed, r.max_speed, r.max_ay / vd::G,
        vd::deg(r.max_sideslip), r.max_lateral, q.half_width - q.car_half_width, r.min_cone_distance, r.cone_strikes);
    if (!o.pure_pursuit)
        std::printf("solve mean %.2f ms, p95 %.2f, max %.2f; effective samples %.1f\n", mean_ms,
                    percentile(r.solve_ms, 0.95), percentile(r.solve_ms, 1.0), r.mean_effective_samples);
    return r.left_track ? 2 : 0;
}
