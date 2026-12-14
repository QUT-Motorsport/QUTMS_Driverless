#pragma once

#include <limits>
#include <vector>

namespace mppi_controller {

struct Projection {
    int seg = 0;
    double s = 0;        // m
    double e = 0;        // m, + left
    double heading = 0;  // rad
};

class Path {
   public:
    Path() = default;
    Path(const std::vector<double>& x, const std::vector<double>& y, double spacing = 0.25);

    bool empty() const { return x_.size() < 2; }
    bool closed() const { return closed_; }
    double length() const { return length_; }
    int segments() const { return static_cast<int>(len_.size()); }

    Projection project(double x, double y, int hint, int behind, int ahead) const;
    Projection project(double x, double y) const;
    double advance(double s_from, double s_to) const;

    void speed_profile(double lat_accel, double brake_decel, double max_speed,
                       double end_speed = std::numeric_limits<double>::infinity());
    double safe_speed(double s) const;
    double curvature(double s) const;
    void point(double s, double& x, double& y) const;
    void normal(double s, double& nx, double& ny) const;

    // m, centre to cone
    void set_widths(const std::vector<double>& left, const std::vector<double>& right);
    bool has_widths() const { return !left_.empty(); }
    double left_width(double s) const { return width(left_, s); }
    double right_width(double s) const { return width(right_, s); }
    const std::vector<double>& s() const { return s_; }

    const std::vector<double>& x() const { return x_; }
    const std::vector<double>& y() const { return y_; }

   private:
    int index(double s) const;
    double width(const std::vector<double>& w, double s) const;
    std::vector<double> x_, y_, s_, len_, ux_, uy_, heading_, curvature_, safe_, left_, right_;
    double length_ = 0;
    bool closed_ = false;
};

}  // namespace mppi_controller
