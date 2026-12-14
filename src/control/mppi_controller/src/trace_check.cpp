// ros2 run mppi_controller trace_check [track ...]
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <random>
#include <string>
#include <vector>

#include "mppi_controller/corridor.hpp"
#include "vehicle_dynamics_sim/track.hpp"

namespace mc = mppi_controller;
namespace fs = std::filesystem;

int main(int argc, char** argv) {
    std::vector<std::string> names;
    for (int i = 1; i < argc; i++) names.push_back(argv[i]);
    std::string dir = "src/common/vehicle_dynamics_sim/tracks";
    if (names.empty())
        for (const auto& e : fs::directory_iterator(dir))
            if (e.path().extension() == ".csv") names.push_back(e.path().stem().string());
    std::sort(names.begin(), names.end());
    const double range = 20, p_detect = 0.6, noise = 0.05, step = 2.0;
    int all_st = 0, all_short = 0, all_bad = 0;
    for (const auto& name : names) {
        vehicle_dynamics_sim::Track t;
        if (!t.load(dir + "/" + name + ".csv") || t.line.size() < 10) {
            std::printf("%-26s cannot load\n", name.c_str());
            continue;
        }
        std::vector<double> lx, ly;
        for (const auto& p : t.line) lx.push_back(p.x), ly.push_back(p.y);
        mc::Path truth(lx, ly, 0.25);
        std::vector<vehicle_dynamics_sim::Point> cones;
        for (const auto* v : {&t.blue, &t.yellow, &t.orange})
            for (const auto& c : *v) cones.push_back(c);
        auto line_d = [](const std::vector<vehicle_dynamics_sim::Point>& v, double x, double y) {
            const vehicle_dynamics_sim::Point *c1 = nullptr, *c2 = nullptr;
            double b1 = 1e9, b2 = 1e9;
            for (const auto& c : v) {
                double d = std::hypot(c.x - x, c.y - y);
                if (d < b1)
                    b2 = b1, c2 = c1, b1 = d, c1 = &c;
                else if (d < b2)
                    b2 = d, c2 = &c;
            }
            if (!c1) return 1e9;
            if (!c2 || std::hypot(c1->x - c2->x, c1->y - c2->y) > 7) return b1;
            double ux = c2->x - c1->x, uy = c2->y - c1->y, l2 = ux * ux + uy * uy;
            double k = std::clamp(((x - c1->x) * ux + (y - c1->y) * uy) / l2, 0.0, 1.0);
            return std::hypot(x - c1->x - k * ux, y - c1->y - k * uy);
        };
        auto off_centre = [&](double x, double y) {
            double b = line_d(t.blue, x, y), yl = line_d(t.yellow, x, y);
            if (b > 8 || yl > 8) return 0.0;
            return 0.5 * std::abs(b - yl);
        };
        std::mt19937 rng(1);
        std::uniform_real_distribution<double> u(0, 1);
        std::normal_distribution<double> n(0, 1);
        std::vector<bool> seen(cones.size(), false);
        mc::Cones map;
        int stations = 0, short_ = 0, bad = 0;
        double sum_good = 0;
        std::vector<double> goods;
        for (double s = 0; s < truth.length(); s += step) {
            double x, y;
            truth.point(s, x, y);
            double x2, y2;
            truth.point(std::fmod(s + 0.5, truth.length()), x2, y2);
            double h = std::atan2(y2 - y, x2 - x);
            for (size_t i = 0; i < cones.size(); i++)
                if (!seen[i] && std::hypot(cones[i].x - x, cones[i].y - y) < range && u(rng) < p_detect) {
                    seen[i] = true;
                    map.push_back({cones[i].x + noise * n(rng), cones[i].y + noise * n(rng)});
                }
            double off = 0.4 * n(rng), cx = x - std::sin(h) * off, cy = y + std::cos(h) * off, ch = h + 0.08 * n(rng);
            mc::Path p = mc::trace_centre(map, cx, cy, ch, {}, 0.25);
            if (!p.empty() && !std::getenv("TRACE_RAW")) {
                mc::Corridor cor = mc::build_corridor(p, map);
                if (std::getenv("TRACE_LEN"))
                    std::printf("raw %.1f built %.1f\n", p.length(), cor.ok ? cor.path.length() : -1.0);
                if (cor.ok) p = cor.path;
            }
            stations++;
            double good = 0;
            if (!p.empty()) {
                for (size_t i = 0; i < p.x().size(); i++) {
                    if (p.s()[i] < 3.0) continue;
                    if (off_centre(p.x()[i], p.y()[i]) > 1.0) break;
                    good = p.s()[i];
                }
            }
            goods.push_back(good);
            if (const char* dump = std::getenv("TRACE_DUMP"); dump && good < 3) {
                FILE* f = std::fopen(dump, "a");
                std::fprintf(f, "case,%s,%.1f,%.3f,%.3f,%.4f\n", name.c_str(), s, cx, cy, ch);
                for (const auto& c : map) std::fprintf(f, "map,%.3f,%.3f\n", c[0], c[1]);
                for (const auto& c : cones) std::fprintf(f, "all,%.3f,%.3f\n", c.x, c.y);
                for (size_t i = 0; i < p.x().size(); i++) std::fprintf(f, "path,%.3f,%.3f\n", p.x()[i], p.y()[i]);
                for (size_t i = 0; i < lx.size(); i++) std::fprintf(f, "line,%.3f,%.3f\n", lx[i], ly[i]);
                std::fclose(f);
            }
            sum_good += good;
            if (good < 10) short_++;
            if (p.empty() || good < 3) bad++;
        }
        {
            mc::Cones full;
            for (const auto& c : cones) full.push_back({c.x + noise * n(rng), c.y + noise * n(rng)});
            int loops = 0, tries = 0;
            double shortest = 1e9;
            for (double s = 0; s < truth.length(); s += 10.0) {
                double x, y, x2, y2;
                truth.point(s, x, y);
                truth.point(std::fmod(s + 0.5, truth.length()), x2, y2);
                mc::Path p = mc::trace_centre(full, x, y, std::atan2(y2 - y, x2 - x), {}, 0.25);
                tries++;
                if (p.closed())
                    loops++;
                else
                    shortest = std::min(shortest, p.length());
                if (const char* dump = std::getenv("FULL_DUMP"); dump && !p.closed()) {
                    FILE* f = std::fopen(dump, "a");
                    std::fprintf(f, "case,%s,%.1f,%.3f,%.3f,%.4f\n", name.c_str(), s, x, y, std::atan2(y2 - y, x2 - x));
                    for (const auto& c : full) std::fprintf(f, "map,%.3f,%.3f\n", c[0], c[1]);
                    for (size_t i = 0; i < p.x().size(); i++) std::fprintf(f, "path,%.3f,%.3f\n", p.x()[i], p.y()[i]);
                    std::fclose(f);
                }
            }
            std::printf(
                "%-26s full map: loop from %d of %d starts (track %.0f m%s)\n", name.c_str(), loops, tries,
                truth.length(),
                loops < tries ? (", shortest open " + std::to_string(static_cast<int>(shortest)) + " m").c_str() : "");
        }
        std::sort(goods.begin(), goods.end());
        std::printf(
            "%-26s %3d stations | right for: median %5.1f m, worst 10%% %5.1f m | under 10 m %4.1f%% | under 3 m "
            "%4.1f%%\n",
            name.c_str(), stations, goods[goods.size() / 2], goods[goods.size() / 10], 100.0 * short_ / stations,
            100.0 * bad / stations);
        all_st += stations, all_short += short_, all_bad += bad;
    }
    std::printf("all: under 10 m right %.1f%%, under 3 m %.1f%%\n", 100.0 * all_short / all_st,
                100.0 * all_bad / all_st);
}
