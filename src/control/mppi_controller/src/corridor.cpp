#include "mppi_controller/corridor.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace mppi_controller {

namespace {

const double kNan = std::numeric_limits<double>::quiet_NaN();

std::vector<double> lines(std::vector<double>& d, double tol, int support) {
    std::sort(d.begin(), d.end());
    std::vector<double> out;
    for (size_t i = 0; i < d.size();) {
        size_t j = i;
        while (j + 1 < d.size() && d[j + 1] - d[i] <= tol) j++;
        if (static_cast<int>(j - i + 1) >= support) {
            out.push_back(d[(i + j) / 2]);
            i = j + 1;
        } else {
            i++;
        }
    }
    return out;
}

struct Stations {
    std::vector<double> s;
    double length = 0, step = 0;
    bool closed = false;

    Stations(const Path& p, double station) : length(p.length()), closed(p.closed()) {
        int n = closed ? std::max(4, static_cast<int>(std::lround(length / station)))
                       : std::max(2, static_cast<int>(std::lround(length / station)) + 1);
        step = closed ? length / n : length / (n - 1);
        for (int j = 0; j < n; j++) s.push_back(j * step);
    }
    int size() const { return static_cast<int>(s.size()); }
    double gap(double a, double b) const {
        double d = b - a;
        if (closed) d -= length * std::round(d / length);
        return d;
    }
    double at(const std::vector<double>& w, double x) const {
        int n = size();
        if (closed) x = std::fmod(std::fmod(x, length) + length, length);
        double f = std::clamp(x / step, 0.0, static_cast<double>(closed ? n : n - 1));
        int i = std::min(static_cast<int>(f), closed ? n - 1 : n - 2);
        int j = closed ? (i + 1) % n : i + 1;
        return w[i] + (f - i) * (w[j] - w[i]);
    }
    void fill(std::vector<double>& w, double fallback) const {
        int n = size();
        std::vector<int> have;
        for (int j = 0; j < n; j++)
            if (std::isfinite(w[j])) have.push_back(j);
        if (have.empty()) {
            std::fill(w.begin(), w.end(), fallback);
            return;
        }
        for (int j = 0; j < n; j++) {
            if (std::isfinite(w[j])) continue;
            auto it = std::lower_bound(have.begin(), have.end(), j);
            int b = it == have.end() ? (closed ? have.front() + n : have.back()) : *it;
            int a = it == have.begin() ? (closed ? have.back() - n : have.front()) : *(it - 1);
            double wa = w[(a % n + n) % n], wb = w[(b % n + n) % n];
            w[j] = b == a ? wa : wa + (wb - wa) * (j - a) / static_cast<double>(b - a);
        }
    }
    void limit_widening(std::vector<double>& w, double rate) const {
        int n = size();
        double dw = rate * step;
        int rounds = closed ? 2 : 1;
        for (int r = 0; r < rounds; r++) {
            for (int j = 1; j <= (closed ? n : n - 1); j++) w[j % n] = std::min(w[j % n], w[j - 1] + dw);
            for (int j = (closed ? n - 1 : n - 2); j >= 0; j--) w[j] = std::min(w[j], w[(j + 1) % n] + dw);
        }
    }
};

struct Side {
    std::vector<double> s, d;
    std::vector<int> cone;
};

void fit_edges(const Path& p, const Stations& st, const Cones& cones, const CorridorOptions& o, std::vector<double>& wl,
               std::vector<double>& wr, std::vector<int>* inside, std::vector<int>* outside, bool limit) {
    Side sides[2];
    for (size_t i = 0; i < cones.size(); i++) {
        Projection pr = p.project(cones[i][0], cones[i][1]);
        if (std::abs(pr.e) > o.max_offset) continue;
        if (!p.closed() && (pr.s < -1 || pr.s > p.length() + 1)) continue;
        Side& sd = sides[pr.e >= 0 ? 0 : 1];
        sd.s.push_back(pr.s);
        sd.d.push_back(std::max(0.0, std::abs(pr.e) - o.cone_radius));
        sd.cone.push_back(static_cast<int>(i));
    }
    if (inside) inside->clear();
    if (outside) outside->clear();
    const int n = st.size();
    std::vector<double> near, ws[2] = {std::vector<double>(n, kNan), std::vector<double>(n, kNan)};
    for (int j = 0; j < n; j++) {
        std::vector<double> cand[2];
        for (int k = 0; k < 2; k++) {
            near.clear();
            for (size_t c = 0; c < sides[k].s.size(); c++)
                if (std::abs(st.gap(st.s[j], sides[k].s[c])) <= o.window) near.push_back(sides[k].d[c]);
            cand[k] = lines(near, o.line_tol, o.support);
        }
        size_t a = 0, b = 0;
        while (a < cand[0].size() && b < cand[1].size() && cand[0][a] + cand[1][b] < o.min_track)
            (cand[0][a] < cand[1][b] ? a : b)++;
        ws[0][j] = a < cand[0].size() ? cand[0][a] : kNan;
        ws[1][j] = b < cand[1].size() ? cand[1][b] : kNan;
    }
    for (int k = 0; k < 2; k++) {
        const Side& sd = sides[k];
        std::vector<double>& w = ws[k];
        st.fill(w, o.fallback_width);
        for (double& v : w) v = std::clamp(v, o.min_width, o.max_width);
        if (limit) st.limit_widening(w, o.widen_rate);
        for (size_t c = 0; c < sd.s.size(); c++) {
            double edge = st.at(w, sd.s[c]);
            if (inside && sd.d[c] < edge - o.line_tol) inside->push_back(sd.cone[c]);
            if (outside && sd.d[c] > edge + o.line_tol) outside->push_back(sd.cone[c]);
        }
        (k == 0 ? wl : wr) = w;
    }
}

double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }

}  // namespace

Corridor build_corridor(const Path& centre, const Cones& cones, const CorridorOptions& o, const ConeCov& cov) {
    Corridor out;
    if (centre.empty() || cones.empty()) return out;
    Path p = centre;
    std::vector<double> wl, wr;
    for (int it = 0; it < o.iterations; it++) {
        Stations st(p, o.station);
        fit_edges(p, st, cones, o, wl, wr, nullptr, nullptr, false);
        const int n = st.size();
        std::vector<double> cx(n), cy(n), sx(n), sy(n);
        for (int j = 0; j < n; j++) {
            double px, py, nx, ny;
            p.point(st.s[j], px, py);
            p.normal(st.s[j], nx, ny);
            double shift = 0.5 * (wl[j] - wr[j]);
            cx[j] = px + nx * shift;
            cy[j] = py + ny * shift;
        }
        for (int j = 0; j < n; j++) {
            double ax = 0, ay = 0;
            int m = 0;
            const int w = st.closed ? o.smooth : std::min({o.smooth, j, n - 1 - j});
            for (int k = -w; k <= w; k++) {
                int i = j + k;
                if (st.closed)
                    i = (i % n + n) % n;
                else if (i < 0 || i >= n)
                    continue;
                ax += cx[i], ay += cy[i], m++;
            }
            sx[j] = ax / m;
            sy[j] = ay / m;
        }
        Path next(sx, sy, o.spacing);
        if (next.empty() || next.closed() != centre.closed()) break;
        p = next;
    }

    Stations st(p, o.station);
    fit_edges(p, st, cones, o, wl, wr, &out.inside, &out.outside, true);
    if (cov.size() == cones.size() && o.edge_sigmas > 0) {
        const int n = st.size();
        const double L = p.length();
        std::vector<double> sl(n, 0.0), sr(n, 0.0);
        for (size_t i = 0; i < cones.size(); i++) {
            Projection pr = p.project(cones[i][0], cones[i][1]);
            if (std::abs(pr.e) > o.max_offset) continue;
            double nx, ny;
            p.normal(pr.s, nx, ny);
            const double sd =
                std::sqrt(std::max(0.0, nx * nx * cov[i][0] + 2 * nx * ny * cov[i][1] + ny * ny * cov[i][2]));
            auto& w = pr.e >= 0 ? wl : wr;
            auto& sg = pr.e >= 0 ? sl : sr;
            for (int j = 0; j < n; j++) {
                double ds = std::abs(st.s[j] - pr.s);
                if (st.closed) ds = std::min(ds, L - ds);
                if (ds <= o.window && std::abs(std::abs(pr.e) - o.cone_radius - w[j]) < o.line_tol)
                    sg[j] = std::max(sg[j], sd);
            }
        }
        for (int j = 0; j < n; j++) {
            wl[j] = std::max(0.0, wl[j] - o.edge_sigmas * sl[j]);
            wr[j] = std::max(0.0, wr[j] - o.edge_sigmas * sr[j]);
        }
    }
    std::vector<double> left, right;
    for (double s : p.s()) {
        left.push_back(st.at(wl, s));
        right.push_back(st.at(wr, s));
    }
    p.set_widths(left, right);
    for (int j = 0; j < st.size(); j++) {
        double px, py, nx, ny;
        p.point(st.s[j], px, py);
        p.normal(st.s[j], nx, ny);
        out.left.push_back({px + nx * wl[j], py + ny * wl[j]});
        out.right.push_back({px - nx * wr[j], py - ny * wr[j]});
    }
    out.path = p;
    out.ok = true;
    return out;
}

namespace {

// Bowyer-Watson
std::vector<std::array<int, 3>> delaunay(const Cones& p) {
    struct Tri {
        int v[3];
        double cx, cy, r2;
    };
    const int n = static_cast<int>(p.size());
    std::vector<std::array<double, 2>> q(p.begin(), p.end());
    double lo_x = 1e18, lo_y = 1e18, hi_x = -1e18, hi_y = -1e18;
    for (const auto& c : q)
        lo_x = std::min(lo_x, c[0]), lo_y = std::min(lo_y, c[1]), hi_x = std::max(hi_x, c[0]),
        hi_y = std::max(hi_y, c[1]);
    double mx = 0.5 * (lo_x + hi_x), my = 0.5 * (lo_y + hi_y), d = std::max({hi_x - lo_x, hi_y - lo_y, 1.0}) * 20;
    q.push_back({mx - d, my - d});
    q.push_back({mx + d, my - d});
    q.push_back({mx, my + d});
    auto make = [&](int a, int b, int c) {
        Tri t{{a, b, c}, 0, 0, 0};
        double ax = q[a][0], ay = q[a][1], bx = q[b][0], by = q[b][1], cx = q[c][0], cy = q[c][1];
        double D = 2 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by));
        if (std::abs(D) < 1e-12) {
            t.cx = ax, t.cy = ay, t.r2 = std::numeric_limits<double>::infinity();
            return t;
        }
        double a2 = ax * ax + ay * ay, b2 = bx * bx + by * by, c2 = cx * cx + cy * cy;
        t.cx = (a2 * (by - cy) + b2 * (cy - ay) + c2 * (ay - by)) / D;
        t.cy = (a2 * (cx - bx) + b2 * (ax - cx) + c2 * (bx - ax)) / D;
        t.r2 = (ax - t.cx) * (ax - t.cx) + (ay - t.cy) * (ay - t.cy);
        return t;
    };
    std::vector<Tri> tris{make(n, n + 1, n + 2)};
    std::vector<std::pair<int, int>> edges;
    for (int i = 0; i < n; i++) {
        edges.clear();
        std::vector<Tri> keep;
        keep.reserve(tris.size() + 4);
        for (const auto& t : tris) {
            double dx = q[i][0] - t.cx, dy = q[i][1] - t.cy;
            if (dx * dx + dy * dy < t.r2 * (1 - 1e-12)) {
                for (int k = 0; k < 3; k++) edges.push_back({t.v[k], t.v[(k + 1) % 3]});
            } else {
                keep.push_back(t);
            }
        }
        for (size_t a = 0; a < edges.size(); a++) {
            bool shared = false;
            for (size_t b = 0; b < edges.size() && !shared; b++)
                shared = a != b && ((edges[a].first == edges[b].first && edges[a].second == edges[b].second) ||
                                    (edges[a].first == edges[b].second && edges[a].second == edges[b].first));
            if (!shared) keep.push_back(make(edges[a].first, edges[a].second, i));
        }
        tris.swap(keep);
    }
    std::vector<std::array<int, 3>> out;
    for (const auto& t : tris)
        if (t.v[0] < n && t.v[1] < n && t.v[2] < n) out.push_back({t.v[0], t.v[1], t.v[2]});
    return out;
}

}  // namespace

Path trace_centre(const Cones& raw, double x0, double y0, double h0, const TraceOptions& o, double spacing) {
    Cones cones;
    for (const auto& c : raw) {
        bool dup = false;
        for (const auto& k : cones) dup = dup || std::hypot(c[0] - k[0], c[1] - k[1]) < 0.5;
        if (!dup) cones.push_back(c);
    }
    if (cones.size() < 3) return Path();
    struct Gate {
        int a, b;
        double x, y, w;
        std::vector<int> next;
    };
    std::vector<Gate> gates;
    std::vector<std::pair<long, int>> index;
    const long N = static_cast<long>(cones.size());
    auto gate_of = [&](int a, int b) {
        long key = std::min(a, b) * N + std::max(a, b);
        for (const auto& e : index)
            if (e.first == key) return e.second;
        double w = std::hypot(cones[a][0] - cones[b][0], cones[a][1] - cones[b][1]);
        int g = -1;
        if (w >= o.min_gate && w <= o.max_gate) {
            g = static_cast<int>(gates.size());
            gates.push_back({a, b, 0.5 * (cones[a][0] + cones[b][0]), 0.5 * (cones[a][1] + cones[b][1]), w, {}});
        }
        index.push_back({key, g});
        return g;
    };
    for (const auto& t : delaunay(cones)) {
        int g[3] = {gate_of(t[0], t[1]), gate_of(t[1], t[2]), gate_of(t[2], t[0])};
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                if (i != j && g[i] >= 0 && g[j] >= 0) gates[g[i]].next.push_back(g[j]);
    }
    if (gates.empty()) return Path();

    auto along_gate = [&](const Gate& g, double dx, double dy) {
        double gx = cones[g.b][0] - cones[g.a][0], gy = cones[g.b][1] - cones[g.a][1];
        double l = std::hypot(dx, dy) * g.w;
        return l > 1e-9 ? std::abs(dx * gx + dy * gy) / l : 1.0;
    };
    struct Chain {
        std::vector<int> g;
        double heading, length, cost;
        bool loop;
        std::vector<std::array<double, 2>> bend = {};
    };
    auto score = [](const Chain& c) { return c.length - c.cost; };
    std::vector<Chain> beam, done;
    for (size_t i = 0; i < gates.size(); i++) {
        double dx = gates[i].x - x0, dy = gates[i].y - y0, d = std::hypot(dx, dy);
        if (d > std::max(o.look_max, 10.0) || d < 0.2) continue;
        double off = std::abs(wrap(std::atan2(dy, dx) - h0));
        if (off > 1.0 && d > 1.0) continue;
        double sq = along_gate(gates[i], std::cos(h0), std::sin(h0));
        if (sq > 0.9) continue;
        beam.push_back({{static_cast<int>(i)}, h0, d, 2.0 * off * off + 1.0 * sq * sq + 0.1 * d, false});
    }
    const int width = 48;
    const double max_step = o.blind;
    while (!beam.empty()) {
        std::vector<Chain> grown;
        for (const auto& c : beam) {
            const Gate& g = gates[c.g.back()];
            bool any = false;
            for (int n : g.next) {
                const Gate& h = gates[n];
                double dx = h.x - g.x, dy = h.y - g.y, step = std::hypot(dx, dy);
                if (step < 0.3 || step > max_step) continue;
                double bx = g.x, by = g.y, base = step;
                for (int b = static_cast<int>(c.g.size()) - 2; b >= 0 && base < 2.0; b--) {
                    base += std::hypot(gates[c.g[b]].x - bx, gates[c.g[b]].y - by);
                    bx = gates[c.g[b]].x, by = gates[c.g[b]].y;
                }
                if (base < 2.0 && c.g.size() < 2) bx = x0, by = y0, base = std::hypot(h.x - x0, h.y - y0);
                double heading = std::atan2(h.y - by, h.x - bx), turn = wrap(heading - c.heading);
                if (std::abs(turn) > std::min(1.2, 0.3 + o.max_turn * std::max(base, step))) continue;
                bool too_tight = false;
                const double turned = (c.bend.empty() ? 0.0 : c.bend.back()[1]) + turn;
                for (int b = static_cast<int>(c.bend.size()) - 1; b >= 0 && !too_tight; b--) {
                    double run = c.length + step - c.bend[b][0];
                    if (run > 4 * o.min_radius) break;
                    too_tight = std::abs(turned - c.bend[b][1]) > run / o.min_radius + o.midpoint_wobble;
                }
                if (too_tight) continue;
                if (dx * std::cos(c.heading) + dy * std::sin(c.heading) < -0.2 * step) continue;
                double sq = along_gate(h, dx, dy);
                if (sq > 0.92) continue;
                bool back_to_start = n == c.g.front() && c.length > o.min_loop;
                if (!back_to_start && std::find(c.g.begin(), c.g.end(), n) != c.g.end()) continue;
                double dw = h.w - g.w;
                Chain k = c;
                k.cost += 1.5 * turn * turn + 0.4 * dw * dw + 1.0 * sq * sq;
                k.length += step;
                k.heading = heading;
                k.bend.push_back({k.length, turned});
                any = true;
                if (back_to_start) {
                    k.loop = true;
                    done.push_back(k);
                    continue;
                }
                k.g.push_back(n);
                if (k.length < o.max_length) grown.push_back(std::move(k));
            }
            if (!any) done.push_back(c);
        }
        std::sort(grown.begin(), grown.end(), [&](const Chain& a, const Chain& b) { return score(a) > score(b); });
        beam.clear();
        std::vector<int> per_end(gates.size(), 0);
        for (auto& k : grown) {
            if (per_end[k.g.back()]++ >= 2) continue;
            beam.push_back(std::move(k));
            if (static_cast<int>(beam.size()) >= width) break;
        }
    }
    if (done.empty()) return Path();
    const Chain* best = nullptr;
    for (const auto& c : done) {
        if (!best) {
            best = &c;
            continue;
        }
        if (c.loop != best->loop) {
            if (c.loop && c.cost / c.length < 0.5) best = &c;
            continue;
        }
        if (score(c) > score(*best)) best = &c;
    }
    std::vector<double> px, py;
    if (!best->loop) px.push_back(x0), py.push_back(y0);
    for (int i : best->g) px.push_back(gates[i].x), py.push_back(gates[i].y);
    if (px.size() > 4) {
        std::vector<double> sx = px, sy = py;
        const size_t m = px.size();
        for (size_t i = 0; i < m; i++) {
            if (!best->loop && (i == 0 || i + 1 == m)) continue;
            size_t a = (i + m - 1) % m, b = (i + 1) % m;
            sx[i] = 0.25 * px[a] + 0.5 * px[i] + 0.25 * px[b];
            sy[i] = 0.25 * py[a] + 0.5 * py[i] + 0.25 * py[b];
        }
        px.swap(sx), py.swap(sy);
    }
    if (best->loop) px.push_back(px.front()), py.push_back(py.front());
    Path p(px, py, spacing);
    if (!best->loop && p.closed()) {
        px.pop_back(), py.pop_back();
        return Path(px, py, spacing);
    }
    return p;
}

}  // namespace mppi_controller
