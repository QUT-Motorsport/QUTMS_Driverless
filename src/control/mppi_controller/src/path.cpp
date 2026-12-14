#include "mppi_controller/path.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace mppi_controller {

Path::Path(const std::vector<double>& x, const std::vector<double>& y, double spacing) {
    std::vector<double> px, py;
    for (size_t i = 0; i < std::min(x.size(), y.size()); i++) {
        if (!px.empty() && std::hypot(x[i] - px.back(), y[i] - py.back()) < 1e-6) continue;
        px.push_back(x[i]);
        py.push_back(y[i]);
    }
    if (px.size() < 2) return;
    double total = 0;
    for (size_t i = 1; i < px.size(); i++) total += std::hypot(px[i] - px[i - 1], py[i] - py[i - 1]);
    double gap = std::hypot(px.back() - px.front(), py.back() - py.front());
    closed_ = px.size() > 3 && total > 10 && gap < 1.5 * total / (px.size() - 1);
    if (closed_) {
        if (gap > 1e-6) {
            px.push_back(px.front());
            py.push_back(py.front());
        }
        total += gap;
    }

    int n = std::max(2, static_cast<int>(std::round(total / spacing)) + (closed_ ? 0 : 1));
    double step = total / (closed_ ? n : n - 1);
    size_t seg = 1;
    double seg_start = 0, seg_len = std::hypot(px[1] - px[0], py[1] - py[0]);
    for (int k = 0; k < n; k++) {
        double s = std::min(k * step, total);
        while (seg + 1 < px.size() && s > seg_start + seg_len) {
            seg_start += seg_len;
            seg++;
            seg_len = std::hypot(px[seg] - px[seg - 1], py[seg] - py[seg - 1]);
        }
        double t = seg_len > 0 ? std::clamp((s - seg_start) / seg_len, 0.0, 1.0) : 0.0;
        x_.push_back(px[seg - 1] + t * (px[seg] - px[seg - 1]));
        y_.push_back(py[seg - 1] + t * (py[seg] - py[seg - 1]));
    }

    int nseg = closed_ ? n : n - 1;
    s_.assign(n, 0.0);
    for (int i = 0; i < nseg; i++) {
        int j = (i + 1) % n;
        double dx = x_[j] - x_[i], dy = y_[j] - y_[i], l = std::max(1e-9, std::hypot(dx, dy));
        len_.push_back(l);
        ux_.push_back(dx / l);
        uy_.push_back(dy / l);
        heading_.push_back(std::atan2(dy, dx));
        if (i + 1 < n) s_[i + 1] = s_[i] + l;
        length_ += l;
    }

    // circle through points 1 m either side
    int k = std::max(1, static_cast<int>(std::round(1.0 / step)));
    auto at = [&](int i) { return closed_ ? ((i % n) + n) % n : std::clamp(i, 0, n - 1); };
    std::vector<double> raw(n, 0.0);
    for (int i = 0; i < n; i++) {
        int a = at(i - k), c = at(i + k);
        double ax = x_[a], ay = y_[a], bx = x_[i], by = y_[i], cx = x_[c], cy = y_[c];
        double cr = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
        double den = std::hypot(bx - ax, by - ay) * std::hypot(cx - bx, cy - by) * std::hypot(cx - ax, cy - ay);
        raw[i] = den > 1e-12 ? 2 * cr / den : 0.0;
    }
    curvature_.assign(n, 0.0);
    for (int i = 0; i < n; i++) {
        double sum = 0;
        for (int j = -k; j <= k; j++) sum += raw[at(i + j)];
        curvature_[i] = sum / (2 * k + 1);
    }
    speed_profile(1.2 * 9.81, 1.0 * 9.81, 30.0);
}

Projection Path::project(double x, double y, int hint, int behind, int ahead) const {
    Projection best;
    int nseg = segments();
    if (nseg == 0) return best;
    double best_d = std::numeric_limits<double>::infinity();
    int lo = hint - behind, hi = hint + ahead;
    if (!closed_) lo = std::max(lo, 0), hi = std::min(hi, nseg - 1);
    if (hi - lo + 1 > nseg) hi = lo + nseg - 1;
    for (int j = lo; j <= hi; j++) {
        int i = closed_ ? ((j % nseg) + nseg) % nseg : j;
        double rx = x - x_[i], ry = y - y_[i];
        double t = rx * ux_[i] + ry * uy_[i];
        double t_lo = (!closed_ && i == 0) ? -1e9 : 0.0, t_hi = (!closed_ && i == nseg - 1) ? 1e9 : len_[i];
        t = std::clamp(t, t_lo, t_hi);
        double dx = rx - t * ux_[i], dy = ry - t * uy_[i], d = dx * dx + dy * dy;
        if (d < best_d) {
            best_d = d;
            best.seg = i;
            best.s = s_[i] + t;
            best.e = ux_[i] * ry - uy_[i] * rx;
            best.heading = heading_[i];
        }
    }
    if (closed_) best.s = std::fmod(std::fmod(best.s, length_) + length_, length_);
    return best;
}

Projection Path::project(double x, double y) const { return project(x, y, 0, 0, segments() - 1); }

double Path::advance(double s_from, double s_to) const {
    double d = s_to - s_from;
    if (closed_) d -= length_ * std::round(d / length_);
    return d;
}

void Path::speed_profile(double lat_accel, double brake_decel, double max_speed, double end_speed) {
    int n = static_cast<int>(x_.size());
    if (n < 2) return;
    safe_.assign(n, max_speed);
    for (int i = 0; i < n; i++)
        safe_[i] = std::min(max_speed, std::sqrt(lat_accel / std::max(std::abs(curvature_[i]), 1e-6)));
    if (!closed_) safe_[n - 1] = std::min(safe_[n - 1], end_speed);
    int rounds = closed_ ? 2 : 1;
    for (int r = 0; r < rounds; r++)
        for (int i = (closed_ ? n - 1 : n - 2); i >= 0; i--) {
            int j = (i + 1) % n;
            safe_[i] = std::min(safe_[i], std::sqrt(safe_[j] * safe_[j] + 2 * brake_decel * len_[i]));
        }
}

int Path::index(double s) const {
    if (closed_) s = std::fmod(std::fmod(s, length_) + length_, length_);
    auto it = std::upper_bound(s_.begin(), s_.end(), s);
    return std::clamp(static_cast<int>(it - s_.begin()) - 1, 0, static_cast<int>(s_.size()) - 1);
}

double Path::safe_speed(double s) const {
    if (safe_.empty()) return std::numeric_limits<double>::infinity();
    int i = index(s), n = static_cast<int>(safe_.size());
    if (!closed_ && i >= n - 1) return safe_[n - 1];
    int j = (i + 1) % n;
    double ds = s - s_[i];
    if (closed_) ds = std::fmod(std::fmod(ds, length_) + length_, length_);
    double t = std::clamp(ds / len_[i], 0.0, 1.0);
    return safe_[i] + t * (safe_[j] - safe_[i]);
}

void Path::point(double s, double& x, double& y) const {
    if (empty()) {
        x = y = 0;
        return;
    }
    int i;
    double t;
    if (!closed_ && s < 0) {
        i = 0;
        t = s;
    } else if (!closed_ && s > length_) {
        i = segments() - 1;
        t = s - s_[i];
    } else {
        if (closed_) s = std::fmod(std::fmod(s, length_) + length_, length_);
        i = std::min(index(s), segments() - 1);
        t = std::clamp(s - s_[i], 0.0, len_[i]);
    }
    x = x_[i] + t * ux_[i];
    y = y_[i] + t * uy_[i];
}

void Path::normal(double s, double& nx, double& ny) const {
    if (empty()) {
        nx = 0, ny = 1;
        return;
    }
    int i = std::min(index(s), segments() - 1);
    nx = -uy_[i];
    ny = ux_[i];
}

void Path::set_widths(const std::vector<double>& left, const std::vector<double>& right) {
    if (left.size() != x_.size() || right.size() != x_.size()) {
        left_.clear(), right_.clear();
        return;
    }
    left_ = left;
    right_ = right;
}

double Path::width(const std::vector<double>& w, double s) const {
    int i = index(s), n = static_cast<int>(w.size());
    if (!closed_ && i >= n - 1) return w[n - 1];
    int j = (i + 1) % n;
    double ds = s - s_[i];
    if (closed_) ds = std::fmod(std::fmod(ds, length_) + length_, length_);
    double t = std::clamp(ds / len_[i], 0.0, 1.0);
    return w[i] + t * (w[j] - w[i]);
}

double Path::curvature(double s) const { return curvature_.empty() ? 0.0 : curvature_[index(s)]; }

}  // namespace mppi_controller
