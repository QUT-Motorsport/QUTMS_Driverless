#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <cmath>
#include <driverless_msgs/msg/cone_detection_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <string>
#include <vector>
#include <visualization_msgs/msg/marker_array.hpp>

#include "mppi_controller/corridor.hpp"
#include "mppi_controller/mppi.hpp"
#include "mppi_controller/msg/mppi_stats.hpp"
#include "vehicle_dynamics/math.hpp"

namespace mppi_controller {

using visualization_msgs::msg::Marker;
using visualization_msgs::msg::MarkerArray;

namespace {
geometry_msgs::msg::Point pt(double x, double y) {
    geometry_msgs::msg::Point q;
    q.x = x;
    q.y = y;
    return q;
}

double yaw_of(const geometry_msgs::msg::Quaternion& q) {
    return std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}
}  // namespace

class MppiNode : public rclcpp::Node {
   public:
    explicit MppiNode(const rclcpp::NodeOptions& options) : Node("mppi_controller_node", options) {
        std::string vehicle = declare_parameter("vehicle", std::string(""));
        std::string tyre_dir = declare_parameter("tyre_dir", std::string(""));
        map_frame_ = declare_parameter("map_frame", std::string("track"));
        odom_frame_ = declare_parameter("odom_frame", std::string("odom"));
        base_frame_ = declare_parameter("base_frame", std::string("base_footprint"));
        double rate = declare_parameter("rate", 20.0);
        // pose from odometry in the sim, tf on the car
        std::string odometry_topic = declare_parameter("odometry_topic", std::string(""));
        std::string velocity_topic = declare_parameter("velocity_topic", std::string("imu/velocity"));
        std::string velocity_odometry_topic = declare_parameter("velocity_odometry_topic", std::string(""));
        std::string path_topic = declare_parameter("path_topic", std::string("planning/midline_path"));
        bool path_latched = declare_parameter("path_latched", false);
        std::string cones_topic = declare_parameter("cones_topic", std::string("slam/cone_detection"));
        bool cones_latched = declare_parameter("cones_latched", false);
        corridor_period_ = 1.0 / std::max(0.1, declare_parameter("corridor_rate", 1.0));
        min_corridor_ = declare_parameter("min_corridor_length", 0.0);
        trace_ = declare_parameter("corridor_centre", std::string("trace")) == "trace";
        path_spacing_ = declare_parameter("path_spacing", 0.25);
        edge_sigmas_ = declare_parameter("edge_sigmas", 2.0);
        invert_steering_ = declare_parameter("invert_steering", false);
        timeout_ = declare_parameter("measurement_timeout", 0.5);
        display_rollouts_ = declare_parameter("display_rollouts", 24);
        display_every_ = std::max(1L, declare_parameter("display_every", 2L));

        Params p;
        rcl_interfaces::msg::ParameterDescriptor any;
        any.dynamic_typing = true;
        for (const auto& name : param_names()) {
            auto v = declare_parameter(name, rclcpp::ParameterValue(get_param(p, name)), any);
            set_param(p, name,
                      v.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER ? v.get<int64_t>() : v.get<double>());
        }

        param_cb_ = add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter>& ps) {
            rcl_interfaces::msg::SetParametersResult r;
            r.successful = true;
            if (!controller_) return r;
            Params q = controller_->params();
            for (const auto& v : ps) {
                if (v.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER &&
                    v.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE)
                    continue;
                set_param(q, v.get_name(),
                          v.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER ? v.as_int() : v.as_double());
            }
            if (!controller_->set_params(q)) {
                r.successful = false;
                r.reason = "samples, threads, horizon and step sizes need a restart";
            }
            return r;
        });

        model_ = std::make_unique<vehicle_dynamics::Model>(vehicle_dynamics::load(vehicle, tyre_dir));
        controller_ = std::make_unique<Controller>(*model_, p);
        const Params& q = controller_->params();
        RCLCPP_INFO(get_logger(), "%s: %d samples, %.2f s horizon, rollout dt %.4f s, %.0f Hz", model_->name.c_str(),
                    q.samples, q.horizon, q.model_dt, rate);

        auto path_qos = path_latched ? rclcpp::QoS(1).transient_local() : rclcpp::QoS(1);
        if (!path_topic.empty())
            path_sub_ = create_subscription<nav_msgs::msg::Path>(
                path_topic, path_qos, [this](nav_msgs::msg::Path::SharedPtr m) { on_path(*m); });
        if (!odometry_topic.empty()) {
            odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(odometry_topic, 1,
                                                                     [this](nav_msgs::msg::Odometry::SharedPtr m) {
                                                                         meas_.x = m->pose.pose.position.x;
                                                                         meas_.y = m->pose.pose.position.y;
                                                                         meas_.yaw = yaw_of(m->pose.pose.orientation);
                                                                         meas_.vx = m->twist.twist.linear.x;
                                                                         meas_.vy = m->twist.twist.linear.y;
                                                                         meas_.yaw_rate = m->twist.twist.angular.z;
                                                                         pose_time_ = vel_time_ = now();
                                                                     });
        } else {
            tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
            tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
            if (!velocity_odometry_topic.empty())
                vel_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
                    velocity_odometry_topic, 1, [this](nav_msgs::msg::Odometry::SharedPtr m) {
                        meas_.vx = m->twist.twist.linear.x;
                        meas_.vy = m->twist.twist.linear.y;
                        meas_.yaw_rate = m->twist.twist.angular.z;
                        vel_time_ = now();
                    });
            else
                vel_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
                    velocity_topic, 1, [this](geometry_msgs::msg::TwistStamped::SharedPtr m) {
                        meas_.vx = m->twist.linear.x;
                        meas_.vy = m->twist.linear.y;
                        meas_.yaw_rate = m->twist.angular.z;
                        vel_time_ = now();
                    });
        }
        if (!cones_topic.empty())
            cones_sub_ = create_subscription<driverless_msgs::msg::ConeDetectionStamped>(
                cones_topic, cones_latched ? rclcpp::QoS(1).transient_local() : rclcpp::QoS(1),
                [this](driverless_msgs::msg::ConeDetectionStamped::SharedPtr m) { on_cones(*m); });
        corridor_pub_ = create_publisher<MarkerArray>("mppi/corridor", rclcpp::QoS(1).transient_local());
        drive_pub_ = create_publisher<ackermann_msgs::msg::AckermannDriveStamped>("control/driving_command", 1);
        plan_pub_ = create_publisher<nav_msgs::msg::Path>("mppi/plan", 1);
        rollout_pub_ = create_publisher<MarkerArray>("mppi/rollouts", 1);
        stats_pub_ = create_publisher<msg::MppiStats>("mppi/stats", 10);
        timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this] { tick(); });
    }

   private:
    void on_path(const nav_msgs::msg::Path& m) {
        if (m.poses.size() < 2) return;
        if (!m.header.frame_id.empty() && m.header.frame_id != map_frame_)
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "path is in %s, expected %s",
                                 m.header.frame_id.c_str(), map_frame_.c_str());
        std::vector<double> x, y;
        for (const auto& p : m.poses) x.push_back(p.pose.position.x), y.push_back(p.pose.position.y);
        reference_ = Path(x, y, path_spacing_);
        if (cones_.empty()) controller_->set_path(reference_);
        have_path_ = true;
        corridor_dirty_ = true;
    }

    void on_cones(const driverless_msgs::msg::ConeDetectionStamped& m) {
        cones_.clear();
        cone_cov_.clear();
        if (!m.cones_with_cov.empty()) {
            for (const auto& c : m.cones_with_cov) {
                cones_.push_back({c.cone.location.x, c.cone.location.y});
                cone_cov_.push_back({c.covariance[0], c.covariance[1], c.covariance[3]});
            }
        } else {
            for (const auto& c : m.cones) cones_.push_back({c.location.x, c.location.y});
        }
        corridor_dirty_ = true;
    }

    void update_corridor() {
        rclcpp::Time t = now();
        bool have_pose = pose_time_.nanoseconds() > 0;
        if (!corridor_dirty_ || cones_.empty() || (trace_ ? !have_pose : reference_.empty()) ||
            (last_corridor_.nanoseconds() > 0 && (t - last_corridor_).seconds() < corridor_period_))
            return;
        corridor_dirty_ = false;
        last_corridor_ = t;
        CorridorOptions o;
        o.spacing = path_spacing_;
        o.edge_sigmas = get_parameter("edge_sigmas").as_double();
        const Cones& all = cones_;
        Path centre = reference_;
        if (trace_ && !loop_.empty()) {
            centre = loop_;
        } else if (trace_) {
            double x = meas_.x, y = meas_.y, h = meas_.yaw;
            const Path& known = controller_->path();
            if (have_corridor_ && !known.empty()) {
                Projection pr = known.project(x, y);
                if (std::abs(pr.e) < 3.0 && std::abs(std::remainder(pr.heading - h, 2 * M_PI)) < 1.0) {
                    known.point(pr.s, x, y);
                    h = pr.heading;
                }
            }
            centre = trace_centre(all, x, y, h, {}, path_spacing_);
        }
        Corridor c = build_corridor(centre, all, o, cone_cov_);
        if (trace_ && !loop_.empty() && !(c.ok && c.path.closed())) {
            RCLCPP_WARN(get_logger(), "the loop no longer fits the cones: finding the track again");
            loop_ = Path();
            corridor_dirty_ = true;
            return;
        }
        if (trace_ && c.ok && c.path.closed()) {
            if (loop_.empty())
                RCLCPP_INFO(get_logger(), "loop closed: %.0f m, from here the whole track is known", c.path.length());
            loop_ = c.path;
        }
        if (c.ok && !have_path_ && c.path.length() < min_corridor_) {
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 3000,
                                 "holding: %.0f m of corridor from %zu cones, want %.0f m", c.path.length(),
                                 cones_.size(), min_corridor_);
            corridor_dirty_ = true;
            return;
        }
        if (!c.ok) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "no corridor from %zu cones", cones_.size());
            if (!reference_.empty()) controller_->set_path(reference_);
            return;
        }
        controller_->set_path(c.path);
        have_path_ = have_corridor_ = true;
        edge_unsure_ = 0;
        for (const auto& v : cone_cov_)
            edge_unsure_ = std::max(edge_unsure_, std::sqrt(std::max(0.0, 0.5 * (v[0] + v[2]))));
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000,
                             "corridor: %.0f m %s from %zu cones, %zu inside dropped, %zu outside ignored",
                             c.path.length(), c.path.closed() ? "loop" : "open", cones_.size(), c.inside.size(),
                             c.outside.size());
        publish_corridor(c);
    }

    void publish_corridor(const Corridor& c) {
        MarkerArray arr;
        Marker clear;
        clear.header.frame_id = map_frame_;
        clear.action = Marker::DELETEALL;
        arr.markers.push_back(clear);
        auto strip = [&](const char* ns, const std::vector<std::array<double, 2>>& pts, bool loop, float r, float g,
                         float b, double width) {
            Marker k;
            k.header.frame_id = map_frame_;
            k.ns = ns;
            k.type = Marker::LINE_STRIP;
            k.pose.orientation.w = 1;
            k.scale.x = width;
            k.color.r = r, k.color.g = g, k.color.b = b, k.color.a = 0.9f;
            for (const auto& p : pts) k.points.push_back(pt(p[0], p[1]));
            if (loop && !k.points.empty()) k.points.push_back(k.points.front());
            arr.markers.push_back(k);
        };
        bool loop = c.path.closed();
        strip("edge_left", c.left, loop, 0.3f, 0.3f, 0.35f, 0.06);
        strip("edge_right", c.right, loop, 0.3f, 0.3f, 0.35f, 0.06);
        std::vector<std::array<double, 2>> centre;
        for (size_t i = 0; i < c.path.x().size(); i++) centre.push_back({c.path.x()[i], c.path.y()[i]});
        strip("centre", centre, loop, 0.2f, 0.9f, 0.9f, 0.04);
        if (c.left.size() == c.right.size() && c.left.size() > 1) {
            Marker f;
            f.header.frame_id = map_frame_;
            f.ns = "corridor_fill";
            f.type = Marker::TRIANGLE_LIST;
            f.pose.orientation.w = 1;
            f.scale.x = f.scale.y = f.scale.z = 1;
            f.color.r = 0.3f, f.color.g = 0.85f, f.color.b = 0.6f, f.color.a = 0.12f;
            size_t n = c.left.size(), segs = loop ? n : n - 1;
            for (size_t i = 0; i < segs; i++) {
                size_t j = (i + 1) % n;
                for (const auto* q : {&c.left[i], &c.right[i], &c.left[j], &c.right[i], &c.right[j], &c.left[j]}) {
                    auto p = pt((*q)[0], (*q)[1]);
                    p.z = 0.01;
                    f.points.push_back(p);
                }
            }
            arr.markers.push_back(f);
        }
        int id = 0;
        auto mark = [&](const std::vector<int>& idx, const char* ns, float g) {
            for (int i : idx) {
                Marker k;
                k.header.frame_id = map_frame_;
                k.ns = ns;
                k.id = id++;
                k.type = Marker::CYLINDER;
                if (i < 0 || i >= static_cast<int>(cones_.size())) continue;
                k.pose.position.x = cones_[i][0];
                k.pose.position.y = cones_[i][1];
                k.pose.position.z = 0.5;
                k.pose.orientation.w = 1;
                k.scale.x = k.scale.y = 0.45;
                k.scale.z = 1.0;
                k.color.r = 1, k.color.g = g, k.color.b = 0.1f, k.color.a = 0.45f;
                arr.markers.push_back(k);
            }
        };
        mark(c.inside, "dropped_inside", 0.1f);
        mark(c.outside, "ignored_outside", 0.55f);
        for (auto& k : arr.markers) k.frame_locked = true;
        corridor_pub_->publish(arr);
    }

    geometry_msgs::msg::TransformStamped compose(const std::string& frame, const tf2::TimePoint& when) {
        auto a = tf_buffer_->lookupTransform(map_frame_, odom_frame_, tf2::TimePointZero);
        auto b = tf_buffer_->lookupTransform(odom_frame_, frame, when);
        double ya = yaw_of(a.transform.rotation), yb = yaw_of(b.transform.rotation);
        double c = std::cos(ya), s = std::sin(ya);
        geometry_msgs::msg::TransformStamped t = b;
        t.transform.translation.x =
            a.transform.translation.x + c * b.transform.translation.x - s * b.transform.translation.y;
        t.transform.translation.y =
            a.transform.translation.y + s * b.transform.translation.x + c * b.transform.translation.y;
        t.transform.rotation.x = t.transform.rotation.y = 0;
        t.transform.rotation.z = std::sin(0.5 * (ya + yb));
        t.transform.rotation.w = std::cos(0.5 * (ya + yb));
        return t;
    }

    bool pose_from_tf() {
        if (!tf_buffer_) return true;
        try {
            // the SLAM correction lags, so use the latest of each
            geometry_msgs::msg::TransformStamped t = compose(base_frame_, tf2::TimePointZero);
            meas_.x = t.transform.translation.x;
            meas_.y = t.transform.translation.y;
            meas_.yaw = yaw_of(t.transform.rotation);
            pose_time_ = rclcpp::Time(t.header.stamp, get_clock()->get_clock_type());
            return true;
        } catch (const tf2::TransformException& e) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "no pose: %s", e.what());
            return false;
        }
    }

    void tick() {
        bool posed = pose_from_tf();
        update_corridor();
        if (!have_path_ || !posed) return;
        rclcpp::Time t = now();
        bool fresh = pose_time_.nanoseconds() > 0 && vel_time_.nanoseconds() > 0 &&
                     (t - pose_time_).seconds() < timeout_ && (t - vel_time_).seconds() < timeout_;
        if (!fresh) {
            controller_->reset();
            return;
        }
        Command cmd = controller_->update(meas_, t.seconds());
        if (!cmd.valid) return;

        ackermann_msgs::msg::AckermannDriveStamped d;
        d.header.stamp = t;
        d.header.frame_id = base_frame_;
        double sign = invert_steering_ ? -1 : 1;
        // steering wheel degrees, + right
        d.drive.steering_angle = sign * vehicle_dynamics::deg(cmd.rack / model_->rack_rp);
        d.drive.steering_angle_velocity = sign * vehicle_dynamics::deg(cmd.rack_rate / model_->rack_rp);
        d.drive.speed = cmd.speed;
        d.drive.acceleration = cmd.accel;
        drive_pub_->publish(d);

        const Stats& s = controller_->stats();
        msg::MppiStats st;
        st.header = d.header;
        st.solve_time = s.solve_ms / 1000;
        st.samples = s.samples;
        st.crashed = s.crashed;
        st.culled = s.culled;
        st.effective_samples = s.effective_samples;
        st.temperature = s.temperature;
        st.min_cost = s.min_cost;
        st.mean_cost = s.mean_cost;
        st.plan_cost = s.plan_cost;
        st.lateral_offset = s.lateral;
        st.speed = meas_.vx;
        st.planned_speed = cmd.speed;
        st.steering_angle = d.drive.steering_angle;
        st.recovering = controller_->stats().recovering;
        st.emergency = controller_->stats().emergency;
        st.fallback = controller_->stats().fallback;
        st.policy_best = controller_->stats().policy_best;
        stats_pub_->publish(st);

        nav_msgs::msg::Path plan;
        plan.header.stamp = t;
        plan.header.frame_id = map_frame_;
        for (const auto& p : controller_->plan()) {
            geometry_msgs::msg::PoseStamped q;
            q.header = plan.header;
            q.pose.position.x = p.x;
            q.pose.position.y = p.y;
            q.pose.orientation.w = 1;
            plan.poses.push_back(q);
        }
        plan_pub_->publish(plan);
        if (++ticks_ % display_every_ == 0) publish_rollouts(t);
    }

    void publish_rollouts(const rclcpp::Time& t) {
        MarkerArray arr;
        auto line = [&](const std::string& ns, int id, double width) {
            Marker k;
            k.header.stamp = t;
            k.header.frame_id = map_frame_;
            k.ns = ns;
            k.id = id;
            k.type = Marker::LINE_STRIP;
            k.action = Marker::ADD;
            k.pose.orientation.w = 1;
            k.scale.x = width;
            return k;
        };
        auto point = [](double x, double y) {
            geometry_msgs::msg::Point q;
            q.x = x;
            q.y = y;
            q.z = 0.05;
            return q;
        };
        auto view = controller_->rollout_view(static_cast<int>(display_rollouts_));
        Marker hits;
        hits.header.stamp = t;
        hits.header.frame_id = map_frame_;
        hits.ns = "crash_points";
        hits.type = Marker::SPHERE_LIST;
        hits.pose.orientation.w = 1;
        hits.scale.x = hits.scale.y = hits.scale.z = 0.18;
        hits.color.r = 1, hits.color.g = 0.15f, hits.color.b = 0.1f, hits.color.a = 0.8f;
        for (size_t i = 0; i < view.size(); i++) {
            const auto& v = view[i];
            Marker k = line("rollouts", static_cast<int>(i), v.crashed ? 0.02 : 0.03);
            float w = static_cast<float>(std::sqrt(std::clamp(v.weight, 0.0, 1.0)));
            if (v.crashed > 0) {
                k.color.r = 1, k.color.g = 0.25f, k.color.b = 0.2f, k.color.a = 0.3f;
            } else if (v.crashed < 0) {
                k.color.r = k.color.g = k.color.b = 0.55f, k.color.a = 0.25f;
            } else {
                k.color.r = 0.25f + 0.15f * w, k.color.g = 0.35f + 0.65f * w, k.color.b = 0.95f;
                k.color.a = 0.15f + 0.7f * w;
            }
            for (const auto& p : v.points) k.points.push_back(point(p.x, p.y));
            if (k.points.size() < 2) continue;
            if (v.crashed > 0) hits.points.push_back(k.points.back());
            arr.markers.push_back(k);
        }
        for (size_t i = view.size(); i < shown_; i++) {
            Marker k = line("rollouts", static_cast<int>(i), 0.03);
            k.action = Marker::DELETE;
            arr.markers.push_back(k);
        }
        shown_ = view.size();
        arr.markers.push_back(hits);
        const auto& plan = controller_->plan();
        Marker k = line("plan", 0, 0.14);
        double vmax = std::max(1.0, controller_->params().max_speed);
        auto speed_colour = [&](double v, float a) {
            std_msgs::msg::ColorRGBA c;
            float f = static_cast<float>(std::clamp(v / vmax, 0.0, 1.0));
            c.r = f, c.g = 1 - f, c.b = 0.1f, c.a = a;
            return c;
        };
        k.points.push_back(point(meas_.x, meas_.y));
        k.colors.push_back(speed_colour(meas_.vx, 1));
        for (const auto& p : plan) {
            k.points.push_back(point(p.x, p.y));
            k.colors.push_back(speed_colour(p.speed, 1));
        }
        for (auto& q : k.points) q.z = 0.08;
        arr.markers.push_back(k);
        int every = std::max(1, static_cast<int>(std::lround(0.3 / controller_->params().knot_dt)));
        int id = 0;
        for (size_t i = every - 1; i + 1 < plan.size(); i += every) {
            Marker g;
            g.header.stamp = t;
            g.header.frame_id = map_frame_;
            g.ns = "ghosts";
            g.id = id++;
            g.type = Marker::CUBE;
            double yaw = std::atan2(plan[i + 1].y - plan[i].y, plan[i + 1].x - plan[i].x);
            g.pose.position.x = plan[i].x;
            g.pose.position.y = plan[i].y;
            g.pose.position.z = 0.06;
            g.pose.orientation.z = std::sin(yaw / 2);
            g.pose.orientation.w = std::cos(yaw / 2);
            g.scale.x = model_->wheelbase + 0.9;
            g.scale.y = 1.4;
            g.scale.z = 0.12;
            g.color = speed_colour(plan[i].speed,
                                   static_cast<float>(0.35 * (1.0 - static_cast<double>(i) / plan.size()) + 0.05));
            arr.markers.push_back(g);
        }
        for (int i = id; i < ghosts_; i++) {
            Marker g;
            g.header.frame_id = map_frame_;
            g.ns = "ghosts";
            g.id = i;
            g.action = Marker::DELETE;
            arr.markers.push_back(g);
        }
        ghosts_ = id;
        const auto& st = controller_->stats();
        auto ema = [](double& a, double v, double k) { a = a == 0 ? v : a + k * (v - a); };
        ema(hud_speed_, meas_.vx, 0.25);
        ema(hud_samples_, st.samples, 0.15);
        ema(hud_culled_, st.culled, 0.15);
        ema(hud_solve_, st.solve_ms, 0.15);
        if (hud_text_.empty() || ++hud_tick_ % 5 == 0) {
            char buf[160];
            std::snprintf(buf, sizeof(buf), "%.1f m/s  |  Mppi Count: %d, Culled Count: %d  |  Latency: %.0f ms",
                          hud_speed_, static_cast<int>(std::lround(hud_samples_ / 5) * 5),
                          static_cast<int>(std::lround(hud_culled_ / 5) * 5), hud_solve_);
            hud_text_ = buf;
            if (have_corridor_) {
                const Path& path = controller_->path();
                char more[96];
                std::snprintf(more, sizeof(more), "\nLoop: %s  |  Cone Accuracy: %.0f cm",
                              path.closed() ? "Closed" : "Unclosed", 100 * edge_unsure_);
                hud_text_ += more;
            }
        }
        Marker text;
        text.header.frame_id = base_frame_;
        text.frame_locked = true;
        text.ns = "hud";
        text.type = Marker::TEXT_VIEW_FACING;
        text.pose.position.z = 2.6;
        text.pose.orientation.w = 1;
        text.scale.z = 0.32;
        text.color.r = text.color.g = text.color.b = 1, text.color.a = 0.95f;
        text.text = hud_text_ + (st.emergency ? "  |  EMERGENCY STOP" : st.recovering ? "  |  recovering" : "");
        arr.markers.push_back(text);
        for (auto& k : arr.markers) k.frame_locked = true;
        rollout_pub_->publish(arr);
    }

    std::unique_ptr<vehicle_dynamics::Model> model_;
    std::unique_ptr<Controller> controller_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    Path loop_;
    ConeCov cone_cov_;
    bool have_corridor_ = false;
    double edge_sigmas_ = 2.0;
    double edge_unsure_ = 0;  // m
    std::string odom_frame_;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
    rclcpp::Subscription<driverless_msgs::msg::ConeDetectionStamped>::SharedPtr cones_sub_;
    rclcpp::Publisher<MarkerArray>::SharedPtr corridor_pub_;
    Path reference_;
    std::vector<std::array<double, 2>> cones_;
    bool corridor_dirty_ = false, trace_ = true;
    double corridor_period_ = 1.0, min_corridor_ = 0;
    rclcpp::Time last_corridor_{0, 0, RCL_ROS_TIME};
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr vel_odom_sub_;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr vel_sub_;
    rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr drive_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr plan_pub_;
    rclcpp::Publisher<MarkerArray>::SharedPtr rollout_pub_;
    rclcpp::Publisher<msg::MppiStats>::SharedPtr stats_pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    std::string map_frame_, base_frame_;
    Measurement meas_;
    rclcpp::Time pose_time_{0, 0, RCL_ROS_TIME}, vel_time_{0, 0, RCL_ROS_TIME};
    double path_spacing_ = 0.25, timeout_ = 0.5;
    int64_t display_rollouts_ = 24, display_every_ = 2, ticks_ = 0;
    size_t shown_ = 0;
    double hud_speed_ = 0, hud_samples_ = 0, hud_culled_ = 0, hud_solve_ = 0;
    int hud_tick_ = 0;
    std::string hud_text_;
    int ghosts_ = 0;
    bool invert_steering_ = false, have_path_ = false;
};

}  // namespace mppi_controller

RCLCPP_COMPONENTS_REGISTER_NODE(mppi_controller::MppiNode)
