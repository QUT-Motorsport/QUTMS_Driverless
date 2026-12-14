#pragma once

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace vehicle_dynamics_sim {

struct Point {
    double x, y;
};

inline double dist(const Point& a, const Point& b) { return std::hypot(a.x - b.x, a.y - b.y); }

// csv: tag,x,y,direction,...
struct Track {
    std::vector<Point> blue, yellow, orange, line;
    std::vector<Point> big_orange;
    std::vector<double> curvature;
    Point start{0, 0};
    double start_heading = 0;
    bool has_start = false, closed = false;

    bool load(const std::string& path) {
        std::ifstream in(path);
        if (!in) return false;
        std::string row;
        std::getline(in, row);
        while (std::getline(in, row)) {
            std::stringstream ss(row);
            std::string tag, x, y, dir;
            if (!std::getline(ss, tag, ',') || !std::getline(ss, x, ',') || !std::getline(ss, y, ',')) continue;
            std::getline(ss, dir, ',');
            Point p{std::stod(x), std::stod(y)};
            if (tag == "blue") blue.push_back(p);
            if (tag == "yellow") yellow.push_back(p);
            if (tag == "orange" || tag == "big_orange") orange.push_back(p);
            if (tag == "big_orange") big_orange.push_back(p);
            if (tag == "car_start") {
                start = p;
                start_heading = dir.empty() ? 0.0 : std::stod(dir);
                has_start = true;
            }
        }
        centreline();
        return true;
    }

    void centreline() {
        if (blue.empty() || yellow.empty()) return;
        std::vector<Point> mids;
        for (const auto& b : blue) {
            auto y = *std::min_element(yellow.begin(), yellow.end(),
                                       [&](const Point& p, const Point& q) { return dist(b, p) < dist(b, q); });
            mids.push_back({0.5 * (b.x + y.x), 0.5 * (b.y + y.y)});
        }
        std::vector<Point> order;
        std::vector<bool> used(mids.size(), false);
        Point at = start;
        double hx = std::cos(start_heading), hy = std::sin(start_heading);
        for (size_t n = 0; n < mids.size(); n++) {
            int best = -1;
            double best_d = 1e18;
            for (size_t i = 0; i < mids.size(); i++) {
                if (used[i]) continue;
                double dx = mids[i].x - at.x, dy = mids[i].y - at.y, d = std::hypot(dx, dy);
                if (dx * hx + dy * hy < 0) d += 1000;
                if (d < best_d) best_d = d, best = static_cast<int>(i);
            }
            used[best] = true;
            Point next = mids[best];
            double d = dist(at, next);
            if (d > 1e-6) hx = (next.x - at.x) / d, hy = (next.y - at.y) / d;
            order.push_back(next);
            at = next;
        }
        if (order.size() < 3) return;
        double spacing = 0;
        for (size_t i = 1; i < order.size(); i++) spacing += dist(order[i - 1], order[i]);
        spacing /= order.size() - 1;
        closed = dist(order.back(), order.front()) < 2.5 * spacing;
        if (closed) order.push_back(order.front());
        line.clear();
        line.push_back(order[0]);
        double carry = 0;
        for (size_t i = 1; i < order.size(); i++) {
            Point a = order[i - 1], b = order[i];
            double seg = dist(a, b), s = 0.5 - carry;
            while (s <= seg) {
                line.push_back({a.x + (b.x - a.x) * s / seg, a.y + (b.y - a.y) * s / seg});
                s += 0.5;
            }
            carry = seg - (s - 0.5);
        }
        if (closed && dist(line.back(), line.front()) < 0.25) line.pop_back();
        int n = static_cast<int>(line.size()), k = 4;
        curvature.assign(n, 0.0);
        for (int i = 0; i < n; i++) {
            int a = closed ? (i - k + n) % n : std::max(0, i - k), c = closed ? (i + k) % n : std::min(n - 1, i + k);
            Point p = line[a], q = line[i], r = line[c];
            double cr = (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x);
            double den = dist(p, q) * dist(q, r) * dist(p, r);
            curvature[i] = den > 1e-9 ? 2 * cr / den : 0.0;
        }
        if (!has_start) {
            start = line[0];
            start_heading = std::atan2(line[1].y - line[0].y, line[1].x - line[0].x);
        }
    }
};

}  // namespace vehicle_dynamics_sim
