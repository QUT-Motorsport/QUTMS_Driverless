#pragma once

#include <algorithm>
#include <cmath>
#include <random>
#include <vector>

#include "vehicle_dynamics_sim/track.hpp"

namespace vehicle_dynamics_sim {

struct MapErrors {
    int false_cones = 0;  // on the track
    int swapped = 0;      // wrong colour
    int clusters = 0;     // groups of four outside the track
    int isolated = 0;     // lone cones outside the track
    int patterns = 0;     // lines, arcs and blobs outside the track
    int decoys = 0;
    double plausibility = 0.5;
    bool any() const {
        return false_cones > 0 || swapped > 0 || clusters > 0 || isolated > 0 || patterns > 0 || decoys > 0;
    }
};

inline std::vector<Point> corrupt(Track& map, const Track& truth, const MapErrors& e, unsigned seed) {
    std::vector<Point> fakes;
    if (truth.line.size() < 4 || !e.any()) return fakes;
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> uni(0, 1);
    for (int i = 0; i < e.swapped && !map.blue.empty() && !map.yellow.empty(); i++) {
        auto& from = uni(rng) < 0.5 ? map.blue : map.yellow;
        auto& to = &from == &map.blue ? map.yellow : map.blue;
        size_t k = std::min(from.size() - 1, static_cast<size_t>(uni(rng) * from.size()));
        to.push_back(from[k]);
        from.erase(from.begin() + k);
    }
    const auto& line = truth.line;
    for (int i = 0; i < e.false_cones; i++) {
        size_t k = std::min(line.size() - 2, static_cast<size_t>(uni(rng) * (line.size() - 1)));
        double dx = line[k + 1].x - line[k].x, dy = line[k + 1].y - line[k].y, d = std::max(1e-6, std::hypot(dx, dy));
        double off = uni(rng) - 0.5;
        Point p{line[k].x - dy / d * off, line[k].y + dx / d * off};
        (uni(rng) < 0.5 ? map.blue : map.yellow).push_back(p);
        fakes.push_back(p);
    }
    for (int i = 0; i < e.clusters; i++) {
        size_t k = std::min(line.size() - 2, static_cast<size_t>(uni(rng) * (line.size() - 1)));
        double dx = line[k + 1].x - line[k].x, dy = line[k + 1].y - line[k].y, d = std::max(1e-6, std::hypot(dx, dy));
        double ux = dx / d, uy = dy / d, nx = -uy, ny = ux, side = uni(rng) < 0.5 ? 1 : -1;
        double edge = 1e9;
        for (const auto* set : {&truth.blue, &truth.yellow})
            for (const auto& c : *set) {
                double rx = c.x - line[k].x, ry = c.y - line[k].y;
                if (std::abs(rx * ux + ry * uy) < 3 && (rx * nx + ry * ny) * side > 0)
                    edge = std::min(edge, std::abs(rx * nx + ry * ny));
            }
        if (edge > 5) edge = 1.6;
        double off = side * (edge + 1.0 + 0.5 * uni(rng));
        for (int j = 0; j < 4; j++) {
            Point p{line[k].x + nx * off + ux * (j - 1.5), line[k].y + ny * off + uy * (j - 1.5)};
            (uni(rng) < 0.5 ? map.blue : map.yellow).push_back(p);
            fakes.push_back(p);
        }
    }
    struct Frame {
        double x, y, ux, uy, nx, ny, side, edge;
    };
    auto frame = [&]() {
        size_t k = std::min(line.size() - 2, static_cast<size_t>(uni(rng) * (line.size() - 1)));
        double dx = line[k + 1].x - line[k].x, dy = line[k + 1].y - line[k].y, d = std::max(1e-6, std::hypot(dx, dy));
        Frame f{line[k].x, line[k].y, dx / d, dy / d, -dy / d, dx / d, uni(rng) < 0.5 ? 1.0 : -1.0, 1e9};
        for (const auto* set : {&truth.blue, &truth.yellow})
            for (const auto& c : *set) {
                double rx = c.x - f.x, ry = c.y - f.y;
                if (std::abs(rx * f.ux + ry * f.uy) < 3 && (rx * f.nx + ry * f.ny) * f.side > 0)
                    f.edge = std::min(f.edge, std::abs(rx * f.nx + ry * f.ny));
            }
        if (f.edge > 5) f.edge = 1.6;
        return f;
    };
    auto add = [&](const Frame& f, double along, double out) {
        double lat = f.side * (f.edge + out);
        Point p{f.x + f.ux * along + f.nx * lat, f.y + f.uy * along + f.ny * lat};
        (uni(rng) < 0.5 ? map.blue : map.yellow).push_back(p);
        fakes.push_back(p);
    };
    std::normal_distribution<double> gauss(0, 1);
    for (int i = 0; i < e.isolated; i++) {
        Frame f = frame();
        double r = uni(rng), out = r < 0.4 ? 0.3 + 0.3 * uni(rng) : r < 0.7 ? 0.6 + 1.4 * uni(rng) : 2 + 3 * uni(rng);
        add(f, 3 * (uni(rng) - 0.5), out);
    }
    for (int i = 0; i < e.patterns; i++) {
        Frame f = frame();
        int kind = static_cast<int>(uni(rng) * 6), n = 3 + static_cast<int>(uni(rng) * 6);
        double out = 0.5 + 2 * uni(rng), gap = 0.7 + 1.8 * uni(rng);
        for (int j = 0; j < n; j++) {
            double t = j - 0.5 * (n - 1);
            switch (kind) {
                case 0:
                    add(f, 0.8 * gauss(rng), out + 0.8 * std::abs(gauss(rng)));
                    break;
                case 1:
                    add(f, gap * t, out + 0.15 * t * t);
                    break;
                case 2:
                    add(f, gap * t, out + 0.1 * gauss(rng));
                    break;
                case 3:
                    add(f, 0.2 * gauss(rng), 0.4 + gap * 0.6 * j);
                    break;
                case 4:
                    add(f, gap * t, out + 0.5 * gap * j);
                    break;
                default:
                    add(f, gap * t, out + (j % 2 ? 0.9 : 0.0));
                    break;
            }
        }
    }
    if (e.decoys > 0) {
        double pl = std::clamp(e.plausibility, 0.0, 1.0), spacing = 0, width = 0;
        int ns = 0, nw = 0;
        for (const auto* set : {&truth.blue, &truth.yellow})
            for (const auto& a : *set) {
                double best = 1e9;
                for (const auto& b : *set)
                    if (&a != &b) best = std::min(best, dist(a, b));
                if (best < 8) spacing += best, ns++;
            }
        for (const auto& b : truth.blue) {
            double best = 1e9;
            for (const auto& y : truth.yellow) best = std::min(best, dist(b, y));
            if (best < 8) width += best, nw++;
        }
        spacing = ns ? spacing / ns : 3.0;
        width = nw ? width / nw : 3.5;
        for (int i = 0; i < e.decoys; i++) {
            Frame f = frame();
            double out = (1 - pl) * (3 + 3 * uni(rng)) + pl * (0.3 + 0.4 * uni(rng));
            int n = 1 + static_cast<int>(std::round(pl * (3 + 4 * uni(rng))));
            double gap = spacing * (1 + (1 - pl) * (uni(rng) - 0.5));
            double angle = (1 - pl) * (uni(rng) - 0.5) * 3.0 + pl * (uni(rng) - 0.5) * 0.3;
            bool lane = pl > 0.6 && uni(rng) < (pl - 0.6) * 1.5;
            for (int j = 0; j < n; j++) {
                double t = gap * j, jitter = (1 - pl) * 0.8;
                double along = t * std::cos(angle) + jitter * (uni(rng) - 0.5);
                double lat = out + t * std::sin(std::abs(angle)) + jitter * (uni(rng) - 0.5);
                add(f, along, lat);
                if (lane) add(f, along, lat + width);
            }
        }
    }
    map.centreline();
    return fakes;
}

}  // namespace vehicle_dynamics_sim
