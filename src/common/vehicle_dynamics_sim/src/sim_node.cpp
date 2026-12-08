#include <tf2_ros/transform_broadcaster.h>

#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <algorithm>
#include <cmath>
#include <deque>
#include <fstream>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sstream>
#include <std_srvs/srv/trigger.hpp>
#include <string>
#include <vector>
#include <visualization_msgs/msg/marker_array.hpp>

#include "vehicle_dynamics/simulator.hpp"
#include "vehicle_dynamics_sim/msg/vehicle_state.hpp"

namespace vd = vehicle_dynamics;
using visualization_msgs::msg::Marker;
using visualization_msgs::msg::MarkerArray;

namespace {

struct Point {
    double x, y;
};

double dist(const Point& a, const Point& b) { return std::hypot(a.x - b.x, a.y - b.y); }

geometry_msgs::msg::Quaternion quat_rpy(double roll, double pitch, double yaw) {
    double cr = std::cos(roll / 2), sr = std::sin(roll / 2), cp = std::cos(pitch / 2), sp = std::sin(pitch / 2);
    double cy = std::cos(yaw / 2), sy = std::sin(yaw / 2);
    geometry_msgs::msg::Quaternion q;
    q.w = cr * cp * cy + sr * sp * sy;
    q.x = sr * cp * cy - cr * sp * sy;
    q.y = cr * sp * cy + sr * cp * sy;
    q.z = cr * cp * sy - sr * sp * cy;
    return q;
}

geometry_msgs::msg::Quaternion quat_z_to(double nx, double ny, double nz) {
    geometry_msgs::msg::Quaternion q;
    double w = 1 + nz;
    if (w < 1e-9) {
        q.x = 1;
        return q;
    }
    double s = std::sqrt(2 * w);
    q.w = w / s;
    q.x = -ny / s;
    q.y = nx / s;
    q.z = 0;
    return q;
}

std_msgs::msg::ColorRGBA rgba(float r, float g, float b, float a = 1) {
    std_msgs::msg::ColorRGBA c;
    c.r = r;
    c.g = g;
    c.b = b;
    c.a = a;
    return c;
}

// csv: tag,x,y,direction,...
struct Track {
    std::vector<Point> blue, yellow, orange, line;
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

}

class SimNode : public rclcpp::Node {
   public:
    SimNode() : Node("vehicle_dynamics_sim") {
        std::string vehicle = declare_parameter("vehicle", std::string(""));
        std::string tyre_dir = declare_parameter("tyre_dir", std::string(""));
        dt_ = declare_parameter("dt", 0.001);
        rtf_ = declare_parameter("real_time_factor", 1.0);
        publish_hz_ = declare_parameter("publish_hz", 50.0);
        frame_ = declare_parameter("map_frame", std::string("track"));
        base_frame_ = declare_parameter("base_frame", std::string("base_footprint"));
        body_frame_ = declare_parameter("body_frame", std::string("body"));
        target_speed_ = declare_parameter("target_speed", 12.0);
        ay_target_ = declare_parameter("lateral_accel", 1.2) * vd::G;
        steer_rate_ = declare_parameter("rack_rate_limit", 0.15);
        cmd_timeout_ = declare_parameter("command_timeout", 0.5);
        invert_cmd_steer_ = declare_parameter("invert_driving_command_steering", false);
        force_scale_ = declare_parameter("force_arrow_scale", 0.0005);
        std::string track_file = declare_parameter("track_file", std::string(""));

        model_ = std::make_unique<vd::Model>(vd::load(vehicle, tyre_dir));
        sim_ = std::make_unique<vd::Simulator>(*model_, dt_);
        RCLCPP_INFO(get_logger(), "%s: %.1f kg, wheelbase %.3f m", model_->name.c_str(), model_->M, model_->wheelbase);
        if (!track_file.empty()) {
            if (!track_.load(track_file))
                RCLCPP_ERROR(get_logger(), "cannot read track %s", track_file.c_str());
            else
                RCLCPP_INFO(get_logger(), "track %s: %zu cones, %.0f m centreline%s", track_file.c_str(),
                            track_.blue.size() + track_.yellow.size() + track_.orange.size(), 0.5 * track_.line.size(),
                            track_.closed ? ", closed" : "");
        }
        reset();

        state_pub_ = create_publisher<vehicle_dynamics_sim::msg::VehicleState>("vehicle_dynamics/state", 10);
        odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("vehicle_dynamics/odometry", 10);
        marker_pub_ = create_publisher<MarkerArray>("vehicle_dynamics/markers", 10);
        track_pub_ = create_publisher<MarkerArray>("vehicle_dynamics/track", rclcpp::QoS(1).transient_local());
        tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        ackermann_sub_ = create_subscription<ackermann_msgs::msg::AckermannDriveStamped>(
            "control/driving_command", 1, [this](ackermann_msgs::msg::AckermannDriveStamped::SharedPtr m) {
                double swa = vd::rad(m->drive.steering_angle) * (invert_cmd_steer_ ? -1 : 1);
                cmd_speed_ = m->drive.speed;
                cmd_rack_ = swa * model_->rack_rp;
                last_cmd_ = now();
            });
        twist_sub_ = create_subscription<geometry_msgs::msg::Twist>(
            "control/twist_cmd", 1, [this](geometry_msgs::msg::Twist::SharedPtr m) {
                bool turn_only = m->linear.x == 0 && m->angular.z != 0;
                cmd_speed_ = turn_only ? std::max(0.0, x_[vd::U]) : m->linear.x;
                double v = std::max(2.0, std::abs(x_[vd::U]));
                cmd_rack_ = model_->rack_for_steer(std::atan(model_->wheelbase * m->angular.z / v));
                last_cmd_ = now();
            });
        reset_srv_ = create_service<std_srvs::srv::Trigger>(
            "vehicle_dynamics/reset",
            [this](const std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr res) {
                reset();
                res->success = true;
            });

        publish_track();
        last_wall_ = now();
        timer_ = create_wall_timer(std::chrono::milliseconds(5), [this] { tick(); });
    }

   private:
    void reset() {
        double psi = track_.start_heading;
        double bx = model_->wheelbase / 2 - model_->scg.x / 1000, by = -model_->scg.y / 1000;
        x_ = model_->initial_state(0.0, track_.start.x - (bx * std::cos(psi) - by * std::sin(psi)),
                                   track_.start.y - (bx * std::sin(psi) + by * std::cos(psi)), psi);
        c_ = vd::Controls{};
        integ_ = 0;
        rack_cmd_ = 0;
        near_ = 0;
        trail_.clear();
        off_track_time_ = 0;
        sim_->distance = 0;
        t_ = 0;
    }

    Point rear_axle() const {
        double psi = x_[vd::PSI], ox = -model_->scg.x / 1000, oy = -model_->scg.y / 1000;
        return {x_[vd::X] + ox * std::cos(psi) - oy * std::sin(psi),
                x_[vd::Y] + ox * std::sin(psi) + oy * std::cos(psi)};
    }

    void drive_track(double& speed, double& rack) {
        const auto& line = track_.line;
        int n = static_cast<int>(line.size());
        Point ra = rear_axle();
        double psi = x_[vd::PSI], u = std::max(0.0, x_[vd::U]);
        int best = near_;
        double best_d = 1e18;
        for (int k = -20; k <= 60; k++) {
            int i = track_.closed ? ((near_ + k) % n + n) % n : std::clamp(near_ + k, 0, n - 1);
            double d = dist(ra, line[i]);
            if (d < best_d) best_d = d, best = i;
        }
        near_ = best;
        off_track_ = best_d;
        double look = std::clamp(0.35 * u + 2.5, 3.0, 9.0);
        int i = best;
        for (int k = 0; k < n && dist(ra, line[i]) < look; k++) {
            if (!track_.closed && i == n - 1) break;
            i = (i + 1) % n;
        }
        double dx = line[i].x - ra.x, dy = line[i].y - ra.y;
        double lx = dx * std::cos(psi) + dy * std::sin(psi), ly = -dx * std::sin(psi) + dy * std::cos(psi);
        double ld = std::max(1.0, std::hypot(lx, ly));
        double delta = std::atan(2 * model_->wheelbase * ly / (ld * ld));
        rack = model_->rack_for_steer(delta);
        // braking distance
        double reach = u * u / (2 * 0.8 * vd::G) + 6, kmax = 1e-3;
        for (int k = 0, j = best; k * 0.5 < reach; k++, j = (j + 1) % n) {
            if (!track_.closed && j == n - 1) break;
            kmax = std::max(kmax, std::abs(track_.curvature[j]));
        }
        speed = std::min(target_speed_, std::sqrt(ay_target_ / kmax));
        if (!track_.closed && n - best < 10) speed = 0;
    }

    void control() {
        double speed = 0, rack = 0;
        bool commanded = last_cmd_.nanoseconds() > 0 && (now() - last_cmd_).seconds() < cmd_timeout_;
        if (commanded) {
            speed = cmd_speed_;
            rack = cmd_rack_;
        } else if (track_.line.size() > 3) {
            drive_track(speed, rack);
        }
        double lim = model_->rack_command_limit();
        rack = std::clamp(rack, -lim, lim);
        double step = std::clamp(rack - rack_cmd_, -steer_rate_ * dt_, steer_rate_ * dt_);
        rack_cmd_ += step;
        c_.rack = rack_cmd_;
        c_.rack_rate = step / dt_;
        double e = speed - x_[vd::U];
        integ_ = std::clamp(integ_ + e * dt_, -1.5, 1.5);
        double cmd = 0.6 * e + 0.8 * integ_;
        if (speed <= 0.01 && x_[vd::U] < 0.3) cmd = -1, integ_ = 0;
        c_.throttle = std::clamp(cmd, 0.0, 1.0);
        c_.brake = std::clamp(-0.3 * cmd, 0.0, 1.0);
    }

    void tick() {
        rclcpp::Time wall = now();
        double elapsed = std::min(0.05, (wall - last_wall_).seconds()) * rtf_ + carry_;
        last_wall_ = wall;
        int steps = static_cast<int>(elapsed / dt_);
        carry_ = elapsed - steps * dt_;
        for (int k = 0; k < steps; k++) {
            control();
            sim_->step(x_, c_);
            t_ += dt_;
            bool bad = false;
            for (double v : x_) bad |= !std::isfinite(v);
            if (bad) {
                RCLCPP_WARN(get_logger(), "model state went bad, resetting");
                reset();
                return;
            }
        }
        bool spun = std::abs(x_[vd::U]) > 2 && std::abs(std::atan2(x_[vd::V], x_[vd::U])) > 1.0;
        off_track_time_ = (off_track_ > 5 || spun) ? off_track_time_ + elapsed : 0;
        if (off_track_time_ > 1.5) {
            RCLCPP_INFO(get_logger(), "%s, back to the start", spun ? "spun" : "off the track");
            reset();
        }
        if (t_ - last_pub_ >= 1.0 / publish_hz_) {
            last_pub_ = std::max(last_pub_ + 1.0 / publish_hz_, t_ - 1.0 / publish_hz_);
            publish(wall);
        }
    }

    void publish(const rclcpp::Time& stamp) {
        vd::Outputs o = sim_->outputs(x_, c_);
        const vd::Model& m = *model_;
        double psi = x_[vd::PSI], cp = std::cos(psi), sp = std::sin(psi);
        double bx = m.wheelbase / 2 - m.scg.x / 1000, by = -m.scg.y / 1000;
        double px = x_[vd::X] + bx * cp - by * sp, py = x_[vd::Y] + bx * sp + by * cp;

        geometry_msgs::msg::TransformStamped base, body;
        base.header.stamp = body.header.stamp = stamp;
        base.header.frame_id = frame_;
        base.child_frame_id = base_frame_;
        base.transform.translation.x = px;
        base.transform.translation.y = py;
        base.transform.rotation = quat_rpy(0, 0, psi);
        body.header.frame_id = base_frame_;
        body.child_frame_id = body_frame_;
        body.transform.translation.z = x_[vd::Z];
        body.transform.rotation = quat_rpy(x_[vd::PHI], x_[vd::THETA], 0);
        tf_->sendTransform({base, body});

        nav_msgs::msg::Odometry od;
        od.header.stamp = stamp;
        od.header.frame_id = frame_;
        od.child_frame_id = base_frame_;
        od.pose.pose.position.x = px;
        od.pose.pose.position.y = py;
        od.pose.pose.orientation = base.transform.rotation;
        od.twist.twist.linear.x = x_[vd::U];
        od.twist.twist.linear.y = x_[vd::V] + x_[vd::R] * bx;
        od.twist.twist.angular.z = x_[vd::R];
        odom_pub_->publish(od);

        vehicle_dynamics_sim::msg::VehicleState s;
        s.header = od.header;
        s.speed = std::hypot(x_[vd::U], x_[vd::V]);
        s.ax = o.ax;
        s.ay = o.ay;
        s.yaw_rate = x_[vd::R];
        s.sideslip = o.beta;
        s.roll = x_[vd::PHI];
        s.pitch = x_[vd::THETA];
        s.heave = x_[vd::Z];
        s.steer = 0.5 * (o.steer[0] + o.steer[1]);
        s.rack = o.rack;
        s.rack_force = o.rack_force;
        s.steering_torque = o.steering_torque;
        s.throttle = c_.throttle;
        s.brake = c_.brake;
        s.power = o.power_mech;
        s.lltd_front = std::isfinite(o.lltd_front) ? o.lltd_front : 0.0;
        for (int i = 0; i < 4; i++) {
            s.fz[i] = o.Fz[i];
            s.fx[i] = o.Fx[i];
            s.fy[i] = o.Fy[i];
            s.mz[i] = o.Mz[i];
            s.slip_angle[i] = o.alpha[i];
            s.slip_ratio[i] = o.kappa[i];
            s.camber[i] = o.camber[i];
            s.travel[i] = o.travel[i];
            s.wheel_speed[i] = x_[vd::OM + i] * m.Rw[i];
        }
        state_pub_->publish(s);

        if (trail_.empty() || dist(trail_.back(), {px, py}) > 0.2) {
            trail_.push_back({px, py});
            if (trail_.size() > 3000) trail_.pop_front();
        }
        publish_markers(stamp, o);
    }

    void publish_markers(const rclcpp::Time& stamp, const vd::Outputs& o) {
        const vd::Model& m = *model_;
        MarkerArray arr;
        auto marker = [&](const std::string& ns, int id, int type, const std::string& frame) {
            Marker k;
            k.header.stamp = stamp;
            k.header.frame_id = frame;
            k.frame_locked = frame == base_frame_;
            k.ns = ns;
            k.id = id;
            k.type = type;
            k.action = Marker::ADD;
            k.pose.orientation.w = 1;
            return k;
        };
        double rack = std::clamp(x_[vd::RACK], -m.max_rack, m.max_rack);
        for (int i = 0; i < 4; i++) {
            const vd::CornerTable& t = m.tables.corners[i];
            double zmm = o.travel[i] * 1000, r = t.steered ? rack : 0.0;
            int nr = static_cast<int>(t.rack.size()), iz = vd::bracket(t.z, zmm),
                ir = nr > 1 ? vd::bracket(t.rack, r) : 0;
            double tz = (zmm - t.z[iz]) / (t.z[iz + 1] - t.z[iz]);
            double tr = nr > 1 ? std::clamp((r - t.rack[ir]) / (t.rack[ir + 1] - t.rack[ir]), 0.0, 1.0) : 0.0;
            int ir1 = nr > 1 ? ir + 1 : ir;
            auto at = [&](const std::vector<double>& a) {
                return a[iz * nr + ir] * (1 - tz) * (1 - tr) + a[iz * nr + ir1] * (1 - tz) * tr +
                       a[(iz + 1) * nr + ir] * tz * (1 - tr) + a[(iz + 1) * nr + ir1] * tz * tr;
            };
            double nx = at(t.nx), ny = at(t.ny), nz = at(t.nz), nn = std::sqrt(nx * nx + ny * ny + nz * nz);
            double wx = at(t.wcx) / 1000 - m.wheelbase / 2, wy = at(t.wcy) / 1000;
            double wz = m.Rw[i] + x_[vd::ZW + i];
            Marker w = marker("wheels", i, Marker::CYLINDER, base_frame_);
            w.pose.position.x = wx;
            w.pose.position.y = wy;
            w.pose.position.z = wz;
            w.pose.orientation = quat_z_to(nx / nn, ny / nn, nz / nn);
            w.scale.x = w.scale.y = 2 * t.radius / 1000;
            w.scale.z = 0.19;
            float load = static_cast<float>(std::clamp(o.Fz[i] / m.Fz0[i] / 2.0, 0.0, 1.0));
            w.color = rgba(0.15f + 0.85f * load, 0.15f, 0.15f, 0.95f);
            arr.markers.push_back(w);
            Marker f = marker("tyre_forces", i, Marker::ARROW, base_frame_);
            geometry_msgs::msg::Point a, b;
            a.x = at(t.cpx) / 1000 - m.wheelbase / 2;
            a.y = at(t.cpy) / 1000;
            a.z = 0.02;
            b.x = a.x + o.Fx_body[i] * force_scale_;
            b.y = a.y + o.Fy_body[i] * force_scale_;
            b.z = a.z;
            f.points = {a, b};
            f.scale.x = 0.04;
            f.scale.y = 0.09;
            f.scale.z = 0.1;
            f.color = rgba(0.1f, 0.8f, 0.3f, 0.9f);
            arr.markers.push_back(f);
        }
        Marker trail = marker("trail", 0, Marker::LINE_STRIP, frame_);
        trail.scale.x = 0.05;
        trail.color = rgba(1.0f, 0.4f, 0.0f, 0.8f);
        for (const auto& p : trail_) {
            geometry_msgs::msg::Point q;
            q.x = p.x;
            q.y = p.y;
            trail.points.push_back(q);
        }
        if (trail.points.size() > 1) arr.markers.push_back(trail);
        marker_pub_->publish(arr);
    }

    void publish_track() {
        MarkerArray arr;
        int id = 0;
        auto cones = [&](const std::vector<Point>& pts, std_msgs::msg::ColorRGBA col, double h) {
            for (const auto& p : pts) {
                Marker k;
                k.header.frame_id = frame_;
                k.ns = "cones";
                k.id = id++;
                k.type = Marker::CYLINDER;
                k.pose.position.x = p.x;
                k.pose.position.y = p.y;
                k.pose.position.z = h / 2;
                k.pose.orientation.w = 1;
                k.scale.x = k.scale.y = 0.2;
                k.scale.z = h;
                k.color = col;
                arr.markers.push_back(k);
            }
        };
        cones(track_.blue, rgba(0.1f, 0.3f, 1.0f), 0.3);
        cones(track_.yellow, rgba(1.0f, 0.85f, 0.0f), 0.3);
        cones(track_.orange, rgba(1.0f, 0.45f, 0.0f), 0.5);
        if (track_.line.size() > 1) {
            Marker l;
            l.header.frame_id = frame_;
            l.ns = "centreline";
            l.type = Marker::LINE_STRIP;
            l.pose.orientation.w = 1;
            l.scale.x = 0.03;
            l.color = rgba(0.7f, 0.7f, 0.7f, 0.6f);
            for (const auto& p : track_.line) {
                geometry_msgs::msg::Point q;
                q.x = p.x;
                q.y = p.y;
                l.points.push_back(q);
            }
            if (track_.closed) l.points.push_back(l.points.front());
            arr.markers.push_back(l);
        }
        track_pub_->publish(arr);
    }

    std::unique_ptr<vd::Model> model_;
    std::unique_ptr<vd::Simulator> sim_;
    Track track_;
    vd::State x_{};
    vd::Controls c_;
    double dt_, rtf_, publish_hz_, target_speed_, ay_target_, steer_rate_, cmd_timeout_, force_scale_;
    bool invert_cmd_steer_;
    std::string frame_, base_frame_, body_frame_;
    double integ_ = 0, rack_cmd_ = 0, cmd_speed_ = 0, cmd_rack_ = 0, carry_ = 0, t_ = 0, last_pub_ = 0;
    double off_track_ = 0, off_track_time_ = 0;
    int near_ = 0;
    std::deque<Point> trail_;
    rclcpp::Time last_cmd_{0, 0, RCL_ROS_TIME}, last_wall_;
    rclcpp::Publisher<vehicle_dynamics_sim::msg::VehicleState>::SharedPtr state_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Publisher<MarkerArray>::SharedPtr marker_pub_, track_pub_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
    rclcpp::Subscription<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr ackermann_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr twist_sub_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<SimNode>());
    } catch (const std::exception& e) {
        RCLCPP_FATAL(rclcpp::get_logger("vehicle_dynamics_sim"), "%s", e.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
