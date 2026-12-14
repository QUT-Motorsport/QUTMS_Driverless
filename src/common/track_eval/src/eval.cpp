// ros2 run track_eval eval --algo corridor+mppi --track trackdrive_2026_01_16_a --level 3 --seed 2
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <sstream>
#include <string>

#include "track_eval/algorithm.hpp"
#include "track_eval/run.hpp"
#include "vehicle_dynamics_sim/map_errors.hpp"

namespace fs = std::filesystem;
namespace te = track_eval;
using vehicle_dynamics_sim::MapErrors;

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
    for (const auto& d : dirs)
        if (fs::exists(d / (name + ".csv"))) return (d / (name + ".csv")).string();
    return "";
}

// per 100 m of track
MapErrors at_level(double level, const std::string& mix, double length, double plausibility) {
    double k = level * length / 100;
    auto n = [&](const char* kind, double rate) {
        return (mix == "all" || mix == kind) ? static_cast<int>(std::lround(k * rate)) : 0;
    };
    MapErrors e;
    e.false_cones = n("false_cones", 1);
    e.swapped = n("swapped", 1);
    e.clusters = n("clusters", 0.5);
    e.isolated = n("isolated", 3);
    e.patterns = n("patterns", 1);
    e.decoys = n("decoys", 2);
    e.plausibility = plausibility;
    return e;
}

int usage() {
    std::printf(
        "eval --algo planner+driver --track name|csv [--level L] [--mix all|false_cones|swapped|clusters|isolated|"
        "patterns|decoys]\n     [--plausibility 0..1] [--seed n] [--laps n] [--time-limit s] [--vehicle name] "
        "[--tyre-dir dir] [--set name=value ...]\n     eval --list\n");
    return 1;
}

}  // namespace

int main(int argc, char** argv) {
    std::string algo, track_name, mix = "all", vehicle, tyre_dir;
    double level = 0, plausibility = 0.5;
    unsigned seed = 1;
    te::RunOptions o;
    te::Context ctx;
    for (int i = 1; i < argc; i++) {
        std::string a = argv[i];
        auto next = [&]() -> std::string { return i + 1 < argc ? argv[++i] : ""; };
        if (a == "--list") {
            std::printf("planners:\n");
            for (const auto& [k, v] : te::planners()) std::printf("  %-22s %s\n", k.c_str(), v.about.c_str());
            std::printf("drivers:\n");
            for (const auto& [k, v] : te::drivers()) std::printf("  %-22s %s\n", k.c_str(), v.about.c_str());
            return 0;
        }
        if (a == "--algo")
            algo = next();
        else if (a == "--track")
            track_name = next();
        else if (a == "--level")
            level = std::stod(next());
        else if (a == "--mix")
            mix = next();
        else if (a == "--plausibility")
            plausibility = std::stod(next());
        else if (a == "--seed")
            seed = static_cast<unsigned>(std::stoul(next()));
        else if (a == "--laps")
            o.laps = std::stoi(next());
        else if (a == "--time-limit")
            o.time_limit = std::stod(next());
        else if (a == "--vehicle")
            vehicle = next();
        else if (a == "--tyre-dir")
            tyre_dir = next();
        else if (a == "--set") {
            std::string kv = next();
            auto eq = kv.find('=');
            if (eq == std::string::npos) return usage();
            ctx.settings[kv.substr(0, eq)] = std::stod(kv.substr(eq + 1));
        } else
            return usage();
    }
    auto plus = algo.find('+');
    if (plus == std::string::npos || track_name.empty()) return usage();
    std::string pname = algo.substr(0, plus), dname = algo.substr(plus + 1);
    if (!te::planners().count(pname) || !te::drivers().count(dname)) {
        std::printf("unknown algorithm %s, see --list\n", algo.c_str());
        return 1;
    }
    std::string path = find_track(track_name);
    te::Track truth;
    if (path.empty() || !truth.load(path) || truth.line.size() < 4) {
        std::printf("cannot load track %s\n", track_name.c_str());
        return 1;
    }
    double length = 0.5 * truth.line.size();
    MapErrors e = at_level(level, mix, length, plausibility);
    te::Track map = truth;
    auto fakes = vehicle_dynamics_sim::corrupt(map, truth, e, seed);

    vehicle_dynamics::Model model = vehicle_dynamics::load(vehicle, tyre_dir);
    ctx.model = &model;
    ctx.truth = &truth;
    auto planner = te::planners()[pname].make(ctx);
    auto driver = te::drivers()[dname].make(ctx);
    te::RunResult r = te::run(truth, map, *planner, *driver, model, o);

    std::ostringstream laps;
    for (size_t i = 0; i < r.lap_times.size(); i++) laps << (i ? "," : "") << r.lap_times[i];
    std::printf(
        "{\"algo\": \"%s\", \"track\": \"%s\", \"mix\": \"%s\", \"level\": %g, \"plausibility\": %g, \"seed\": %u, "
        "\"fakes\": %zu, \"swapped\": %d, \"outcome\": \"%s\", \"laps\": [%s], \"strikes\": %d, \"time\": %.2f, "
        "\"distance\": %.1f, \"max_offset\": %.3f, \"path_error\": %.3f, \"solve_ms\": %.2f, \"end\": [%.2f, %.2f], "
        "\"end_offset\": %.2f, \"end_width\": %.2f}\n",
        algo.c_str(), fs::path(path).stem().c_str(), mix.c_str(), level, plausibility, seed, fakes.size(), e.swapped,
        r.outcome.c_str(), laps.str().c_str(), r.strikes, r.time, r.distance, r.max_offset, r.path_error,
        r.mean_solve_ms, r.end_x, r.end_y, r.end_offset, r.end_width);
    return 0;
}
