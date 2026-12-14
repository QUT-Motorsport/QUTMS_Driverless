#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>

#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <algorithm>
#include <cmath>
#include <deque>
#include <driverless_msgs/msg/cone_detection_stamped.hpp>
#include <fstream>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <random>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sstream>
#include <std_srvs/srv/trigger.hpp>
#include <string>
#include <vector>
#include <visualization_msgs/msg/marker_array.hpp>

#include "vehicle_dynamics/simulator.hpp"
#include "vehicle_dynamics_sim/lidar/fairy.hpp"
#include "vehicle_dynamics_sim/map_errors.hpp"
#include "vehicle_dynamics_sim/msg/perturb.hpp"
#include "vehicle_dynamics_sim/msg/vehicle_state.hpp"
#include "vehicle_dynamics_sim/track.hpp"

namespace vd = vehicle_dynamics;
using vehicle_dynamics_sim::dist;
using vehicle_dynamics_sim::Point;
using vehicle_dynamics_sim::Track;
namespace lidar = vehicle_dynamics_sim::lidar;
using vehicle_dynamics_sim::corrupt;
using vehicle_dynamics_sim::MapErrors;
using visualization_msgs::msg::Marker;
using visualization_msgs::msg::MarkerArray;

namespace {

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

}  // namespace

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
        shown_body_frame_ = declare_parameter("shown_body_frame", std::string("shown/body"));
        target_speed_ = declare_parameter("target_speed", 12.0);
        ay_target_ = declare_parameter("lateral_accel", 1.2) * vd::G;
        steer_rate_ = declare_parameter("rack_rate_limit", 0.15);
        cmd_timeout_ = declare_parameter("command_timeout", 0.5);
        invert_cmd_steer_ = declare_parameter("invert_driving_command_steering", false);
        force_scale_ = declare_parameter("force_arrow_scale", 0.0005);
        std::string track_file = declare_parameter("track_file", std::string(""));
        int false_cones = declare_parameter("map_false_cones", 0);
        int swapped = declare_parameter("map_swapped_colours", 0);
        int outside = declare_parameter("map_outside_clusters", 0);
        int isolated = declare_parameter("map_outside_isolated", 0);
        int patterns = declare_parameter("map_outside_patterns", 0);
        int decoys = declare_parameter("map_decoys", 0);
        double plausibility = declare_parameter("map_plausibility", 0.5);
        int seed = declare_parameter("map_seed", 1);
        cmd_delay_ = declare_parameter("command_delay", 0.0);
        auto_reset_ = declare_parameter("auto_reset", true);
        self_drive_ = declare_parameter("self_drive", true);
        publish_map_ = declare_parameter("publish_map", true);
        bool lidar = declare_parameter("lidar", false);
        lidar_frame_ = declare_parameter("lidar_frame", std::string("rslidar"));
        auto lidar_xyz = declare_parameter("lidar_xyz", std::vector<double>{-0.3, 0.0, 0.85});
        auto lidar_rpy = declare_parameter("lidar_rpy", std::vector<double>{0.0, 0.0, 0.0});
        double chassis_height = declare_parameter("lidar_chassis_height", 0.204);
        lidar::FairyOptions lo;
        lo.host = declare_parameter("lidar_host", std::string("127.0.0.1"));
        lo.msop_port = static_cast<int>(declare_parameter("lidar_msop_port", 6699));
        lo.difop_port = static_cast<int>(declare_parameter("lidar_difop_port", 7788));
        lo.noise_rate = declare_parameter("lidar_noise_rate", lo.noise_rate);
        lo.blind_gap = declare_parameter("lidar_blind_gap", lo.blind_gap);
        lo.threads = static_cast<int>(declare_parameter("lidar_threads", lo.threads));
        double undulation = declare_parameter("lidar_ground_undulation", 1.0);
        ins_ = declare_parameter("ins", false);
        ins_rate_ = declare_parameter("ins_rate", 50.0);
        // from the car's bags
        ins_scenario_ = declare_parameter("ins_scenario", std::string("dual_heading"));
        ins_rng_.seed(static_cast<unsigned>(declare_parameter("ins_seed", 7)));
        ins_hdt_ = ins_scenario_ == "dual_heading" || ins_scenario_ == "intermittent";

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
        map_ = track_;
        corrupt_map({false_cones, swapped, outside, isolated, patterns, decoys, plausibility}, seed);
        reset();
        if (lidar && lidar_xyz.size() == 3 && lidar_rpy.size() == 3) {
            scene_ =
                std::make_unique<lidar::Scene>(track_, lidar::Scene::Options{undulation, static_cast<unsigned>(seed)});
            lo.xyz = {lidar_xyz[0], lidar_xyz[1], lidar_xyz[2] + chassis_height};
            lo.rpy = {lidar_rpy[0], lidar_rpy[1], lidar_rpy[2]};
            lo.seed = static_cast<unsigned>(seed);
            lidar_ = std::make_unique<lidar::FairyLidar>(*scene_, lo);
            static_tf_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
            geometry_msgs::msg::TransformStamped m;
            m.header.stamp = now();
            m.header.frame_id = "chassis";
            m.child_frame_id = lidar_frame_;
            m.transform.translation.x = lidar_xyz[0];
            m.transform.translation.y = lidar_xyz[1];
            m.transform.translation.z = lidar_xyz[2];
            m.transform.rotation = quat_rpy(lidar_rpy[0], lidar_rpy[1], lidar_rpy[2]);
            static_tf_->sendTransform(m);
            RCLCPP_INFO(get_logger(), "Fairy lidar: %zu cones, packets to %s:%d, device info to :%d",
                        scene_->cones().size(), lo.host.c_str(), lo.msop_port, lo.difop_port);
            lidar_log_ = create_wall_timer(std::chrono::seconds(10), [this] {
                auto s = lidar_->stats();
                RCLCPP_INFO(get_logger(), "lidar: %lu packets, %.0f points/s, %.0f ms compute per s%s",
                            static_cast<unsigned long>(s.packets - lidar_last_.packets),
                            (s.points - lidar_last_.points) / 10.0, s.render_ms_per_s,
                            s.skipped > lidar_last_.skipped ? ", FELL BEHIND" : "");
                lidar_last_ = s;
            });
        }

        state_pub_ = create_publisher<vehicle_dynamics_sim::msg::VehicleState>("vehicle_dynamics/state", 10);
        odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("vehicle_dynamics/odometry", 10);
        if (ins_) {
            ins_odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("imu/odometry", 10);
            car_pose_sub_ = create_subscription<nav_msgs::msg::Odometry>(
                "odometry/filtered", 10, [this](nav_msgs::msg::Odometry::SharedPtr m) { send_truth(m->header.stamp); });
            ins_imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("imu/data", 10);
            ins_vel_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("imu/velocity", 10);
        }
        marker_pub_ = create_publisher<MarkerArray>("vehicle_dynamics/markers", 10);
        track_pub_ = create_publisher<MarkerArray>("vehicle_dynamics/track", rclcpp::QoS(1).transient_local());
        centreline_pub_ =
            create_publisher<nav_msgs::msg::Path>("vehicle_dynamics/centreline", rclcpp::QoS(1).transient_local());
        cones_pub_ = create_publisher<driverless_msgs::msg::ConeDetectionStamped>("vehicle_dynamics/cones",
                                                                                  rclcpp::QoS(1).transient_local());
        tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        ackermann_sub_ = create_subscription<ackermann_msgs::msg::AckermannDriveStamped>(
            "control/driving_command", 1, [this](ackermann_msgs::msg::AckermannDriveStamped::SharedPtr m) {
                double swa = vd::rad(m->drive.steering_angle) * (invert_cmd_steer_ ? -1 : 1);
                queue_command(m->drive.speed, swa * model_->rack_rp);
            });
        twist_sub_ = create_subscription<geometry_msgs::msg::Twist>(
            "control/twist_cmd", 1, [this](geometry_msgs::msg::Twist::SharedPtr m) {
                bool turn_only = m->linear.x == 0 && m->angular.z != 0;
                double v = std::max(2.0, std::abs(x_[vd::U]));
                queue_command(turn_only ? std::max(0.0, x_[vd::U]) : m->linear.x,
                              model_->rack_for_steer(std::atan(model_->wheelbase * m->angular.z / v)));
            });
        perturb_sub_ = create_subscription<vehicle_dynamics_sim::msg::Perturb>(
            "vehicle_dynamics/perturb", 10, [this](vehicle_dynamics_sim::msg::Perturb::SharedPtr m) { perturb(*m); });
        param_cb_ = add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter>& ps) {
            for (const auto& p : ps) {
                const auto& n = p.get_name();
                if (n == "command_delay")
                    cmd_delay_ = std::max(0.0, p.as_double());
                else if (n == "auto_reset")
                    auto_reset_ = p.as_bool();
                else if (n == "target_speed")
                    target_speed_ = p.as_double();
                else if (n == "lateral_accel")
                    ay_target_ = p.as_double() * vd::G;
                else if (n == "real_time_factor")
                    rtf_ = std::max(0.01, p.as_double());
            }
            rcl_interfaces::msg::SetParametersResult r;
            r.successful = true;
            return r;
        });
        reset_srv_ = create_service<std_srvs::srv::Trigger>(
            "vehicle_dynamics/reset",
            [this](const std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr res) {
                reset();
                res->success = true;
            });

        if (publish_map_) publish_track();
        last_wall_ = now();
        timer_ = create_wall_timer(std::chrono::milliseconds(5), [this] { tick(); });
    }

   private:
    // actuator delay
    void queue_command(double speed, double rack) {
        pending_.push_back({t_ + cmd_delay_, speed, rack});
        last_cmd_ = now();
    }

    void perturb(const vehicle_dynamics_sim::msg::Perturb& m) {
        double psi = x_[vd::PSI];
        x_[vd::X] -= m.lateral * std::sin(psi);
        x_[vd::Y] += m.lateral * std::cos(psi);
        x_[vd::PSI] += m.heading;
        x_[vd::R] += m.yaw_rate;
        x_[vd::V] += m.side_speed;
        if (m.speed != 0) {
            double u = std::max(0.0, x_[vd::U] + m.speed);
            double k = x_[vd::U] > 0.5 ? u / x_[vd::U] : 1;
            for (int i = 0; i < 4; i++) x_[vd::OM + i] = x_[vd::U] > 0.5 ? x_[vd::OM + i] * k : u / model_->Rw[i];
            x_[vd::U] = u;
        }
        RCLCPP_INFO(get_logger(), "perturbed: %.2f m left, %.1f deg, %.2f rad/s yaw, %.1f m/s side, %+.1f m/s",
                    m.lateral, vd::deg(m.heading), m.yaw_rate, m.side_speed, m.speed);
    }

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
        pending_.clear();
        off_track_time_ = 0;
        sim_->distance = 0;
        t_ = 0;
        ins_east_ = ins_north_ = ins_yaw_err_ = 0;
        ins_hdt_ = ins_scenario_ == "dual_heading" || ins_scenario_ == "intermittent";
        last_ins_ = -1;
        // SBG local frame starts at the first fix
        ins_origin_x_ = track_.start.x, ins_origin_y_ = track_.start.y;
    }

    // from the car's bags
    void ins_wander() {
        std::normal_distribution<double> n(0, 1);
        std::uniform_real_distribution<double> u(0, 1);
        const double deg = M_PI / 180;
        bool poor = ins_scenario_ == "poor_gnss";
        if (ins_scenario_ == "intermittent" && u(ins_rng_) < dt_ / (ins_hdt_ ? 9.0 : 3.0)) ins_hdt_ = !ins_hdt_;
        if (std::hypot(x_[vd::U], x_[vd::V]) < 0.05 && !poor) return;
        auto gm = [&](double& e, double sigma, double tau) {
            double a = std::exp(-dt_ / tau);
            e = e * a + sigma * std::sqrt(1 - a * a) * n(ins_rng_);
        };
        if (ins_hdt_)
            gm(ins_yaw_err_, 0.38 * deg, 9.0);
        else
            ins_yaw_err_ += 0.3 * deg * std::sqrt(dt_) * n(ins_rng_) - ins_yaw_err_ * dt_ / 300.0;
        double ps = poor ? 1.5 : ins_hdt_ ? 0.26 : 0.6, pt = poor ? 100.0 : ins_hdt_ ? 57.0 : 60.0;
        gm(ins_east_, ps, pt);
        gm(ins_north_, ps, pt);
    }

    void publish_ins(const rclcpp::Time& stamp) {
        std::normal_distribution<double> n(0, 1);
        vd::Outputs o = sim_->outputs(x_, c_);
        const vd::Model& m = *model_;
        double psi = x_[vd::PSI], cp = std::cos(psi), sp = std::sin(psi);
        double bx = m.wheelbase / 2 - m.scg.x / 1000, by = -m.scg.y / 1000;
        double roll = x_[vd::PHI] + 0.0013 * n(ins_rng_), pitch = x_[vd::THETA] + 0.0013 * n(ins_rng_);
        double yaw = psi + ins_yaw_err_ + 0.0003 * n(ins_rng_);
        auto q = quat_rpy(roll, pitch, yaw);
        nav_msgs::msg::Odometry od;
        od.header.stamp = stamp;
        od.header.frame_id = "odom";
        od.child_frame_id = "chassis";
        od.pose.pose.position.x = x_[vd::X] + bx * cp - by * sp - ins_origin_x_ + ins_east_ + 0.01 * n(ins_rng_);
        od.pose.pose.position.y = x_[vd::Y] + bx * sp + by * cp - ins_origin_y_ + ins_north_ + 0.01 * n(ins_rng_);
        od.pose.pose.position.z = x_[vd::Z];
        od.pose.pose.orientation = q;
        const double deg = M_PI / 180;
        bool poor = ins_scenario_ == "poor_gnss";
        double pa = poor ? 0.87 : 0.74, ya = (poor ? 1.8 : ins_hdt_ ? 0.1 : 1.1) * deg;
        double pv = pa * pa, av = 1.7e-6, yv = ya * ya;
        od.pose.covariance[0] = od.pose.covariance[7] = pv;
        od.pose.covariance[14] = 0.23;
        od.pose.covariance[21] = od.pose.covariance[28] = av;
        od.pose.covariance[35] = yv;
        double u = x_[vd::U], v = x_[vd::V] + x_[vd::R] * bx;
        od.twist.twist.linear.x = u * cp - v * sp + 0.03 * n(ins_rng_);
        od.twist.twist.linear.y = u * sp + v * cp + 0.03 * n(ins_rng_);
        od.twist.twist.angular.z = x_[vd::R];
        for (int i : {0, 7, 14}) od.twist.covariance[i] = 9e-4;
        ins_odom_pub_->publish(od);

        sensor_msgs::msg::Imu imu;
        imu.header.stamp = stamp;
        imu.header.frame_id = "chassis";
        imu.orientation = q;
        imu.orientation_covariance[0] = imu.orientation_covariance[4] = av;
        imu.orientation_covariance[8] = yv;
        imu.angular_velocity.z = x_[vd::R] + 0.002 * n(ins_rng_);
        imu.linear_acceleration.x = o.ax + 0.05 * n(ins_rng_);
        imu.linear_acceleration.y = o.ay + 0.05 * n(ins_rng_);
        imu.linear_acceleration.z = 9.81 + 0.05 * n(ins_rng_);
        ins_imu_pub_->publish(imu);

        geometry_msgs::msg::TwistStamped vel;
        vel.header = imu.header;
        const double cy = std::cos(yaw), sy = std::sin(yaw);
        const double we = od.twist.twist.linear.x, wn = od.twist.twist.linear.y;
        vel.twist.linear.x = cy * we + sy * wn;
        vel.twist.linear.y = -sy * we + cy * wn;
        vel.twist.angular.z = imu.angular_velocity.z;
        ins_vel_pub_->publish(vel);
    }

    void send_truth(const rclcpp::Time& stamp) {
        const double t = stamp.seconds();
        if (true_poses_.size() < 2 || t < true_poses_.front()[0]) return;
        size_t i = true_poses_.size() - 1;
        while (i > 1 && true_poses_[i - 1][0] > t) i--;
        const auto &a = true_poses_[i - 1], &b = true_poses_[i];
        const double f = std::clamp((t - a[0]) / std::max(b[0] - a[0], 1e-6), 0.0, 1.0);
        const double px = a[1] + f * (b[1] - a[1]), py = a[2] + f * (b[2] - a[2]);
        const double psi = a[3] + f * std::remainder(b[3] - a[3], 2 * M_PI), cp = std::cos(psi), sp = std::sin(psi);
        geometry_msgs::msg::TransformStamped truth;
        truth.header.stamp = stamp;
        truth.header.frame_id = base_frame_;
        truth.child_frame_id = frame_;
        truth.transform.translation.x = -(cp * px + sp * py);
        truth.transform.translation.y = -(-sp * px + cp * py);
        truth.transform.rotation = quat_rpy(0, 0, -psi);
        tf_->sendTransform(truth);
    }

    Point rear_axle() const {
        double psi = x_[vd::PSI], ox = -model_->scg.x / 1000, oy = -model_->scg.y / 1000;
        return {x_[vd::X] + ox * std::cos(psi) - oy * std::sin(psi),
                x_[vd::Y] + ox * std::sin(psi) + oy * std::cos(psi)};
    }

    void locate() {
        const auto& line = track_.line;
        int n = static_cast<int>(line.size());
        if (n < 4) return;
        Point ra = rear_axle();
        int best = near_;
        double best_d = 1e18;
        for (int k = -20; k <= 60; k++) {
            int i = track_.closed ? ((near_ + k) % n + n) % n : std::clamp(near_ + k, 0, n - 1);
            double d = dist(ra, line[i]);
            if (d < best_d) best_d = d, best = i;
        }
        if (best_d > 8)
            for (int i = 0; i < n; i++)
                if (dist(ra, line[i]) < best_d) best_d = dist(ra, line[i]), best = i;
        near_ = best;
        off_track_ = best_d;
    }

    void drive_track(double& speed, double& rack) {
        const auto& line = track_.line;
        int n = static_cast<int>(line.size());
        Point ra = rear_axle();
        double psi = x_[vd::PSI], u = std::max(0.0, x_[vd::U]);
        int best = near_;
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
        locate();
        while (!pending_.empty() && pending_.front()[0] <= t_) {
            cmd_speed_ = pending_.front()[1];
            cmd_rack_ = pending_.front()[2];
            pending_.pop_front();
        }
        bool commanded = last_cmd_.nanoseconds() > 0 && (now() - last_cmd_).seconds() < cmd_timeout_;
        if (commanded) {
            speed = cmd_speed_;
            rack = cmd_rack_;
        } else if (self_drive_ && track_.line.size() > 3) {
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
            if (ins_) {
                ins_wander();
                if (t_ - last_ins_ >= 1.0 / ins_rate_) {
                    last_ins_ = std::max(last_ins_ + 1.0 / ins_rate_, t_ - 1.0 / ins_rate_);
                    publish_ins(
                        rclcpp::Time(wall.nanoseconds() - static_cast<int64_t>((steps - 1 - k) * dt_ / rtf_ * 1e9)));
                }
            }
            if (lidar_) {
                const vd::Model& m = *model_;
                double psi = x_[vd::PSI], bx = m.wheelbase / 2 - m.scg.x / 1000, by = -m.scg.y / 1000;
                lidar::BodyPose p;
                p.stamp_ns = wall.nanoseconds() - static_cast<int64_t>((steps - 1 - k) * dt_ / rtf_ * 1e9);
                p.x = x_[vd::X] + bx * std::cos(psi) - by * std::sin(psi);
                p.y = x_[vd::Y] + bx * std::sin(psi) + by * std::cos(psi);
                p.z = scene_->ground(p.x, p.y) + x_[vd::Z];
                p.roll = x_[vd::PHI], p.pitch = x_[vd::THETA], p.yaw = psi;
                lidar_->push(p);
            }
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
        // the INS cannot follow a teleport
        if (auto_reset_ && !ins_ && off_track_time_ > 1.5) {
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
        body.transform.rotation = quat_rpy(0, 0, 0);
        if (ins_) {
            geometry_msgs::msg::TransformStamped shown = body;
            shown.child_frame_id = shown_body_frame_;
            shown.transform.translation.z = x_[vd::Z];
            shown.transform.rotation = quat_rpy(x_[vd::PHI], x_[vd::THETA], 0);
            tf_->sendTransform({body, shown});
            true_poses_.push_back({stamp.seconds(), px, py, psi});
            while (true_poses_.size() > 200) true_poses_.pop_front();
        } else {
            body.transform.translation.z = x_[vd::Z];
            body.transform.rotation = quat_rpy(x_[vd::PHI], x_[vd::THETA], 0);
            tf_->sendTransform({base, body});
        }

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

    void corrupt_map(const MapErrors& e, int seed) {
        if (!e.any()) return;
        false_ = corrupt(map_, track_, e, static_cast<unsigned>(seed));
        RCLCPP_WARN(get_logger(),
                    "map errors: %d false cones inside the track, %d clusters of 4, %d lone and %d shapes outside, "
                    "%d decoys at plausibility %.2f, %d colours swapped",
                    e.false_cones, e.clusters, e.isolated, e.patterns, e.decoys, e.plausibility, e.swapped);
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
        cones(map_.blue, rgba(0.1f, 0.3f, 1.0f), 0.3);
        cones(map_.yellow, rgba(1.0f, 0.85f, 0.0f), 0.3);
        cones(map_.orange, rgba(1.0f, 0.45f, 0.0f), 0.5);
        for (auto& m : arr.markers) m.ns = "cones";
        size_t first_false = arr.markers.size();
        cones(false_, rgba(1.0f, 0.0f, 1.0f, 0.5f), 0.6);
        for (size_t i = first_false; i < arr.markers.size(); i++) {
            arr.markers[i].ns = "false_cones";
            arr.markers[i].scale.x = arr.markers[i].scale.y = 0.4;
        }
        if (map_.line.size() > 1) {
            Marker l;
            l.header.frame_id = frame_;
            l.ns = "centreline";
            l.type = Marker::LINE_STRIP;
            l.pose.orientation.w = 1;
            l.scale.x = 0.03;
            l.color = rgba(0.7f, 0.7f, 0.7f, 0.6f);
            for (const auto& p : map_.line) {
                geometry_msgs::msg::Point q;
                q.x = p.x;
                q.y = p.y;
                l.points.push_back(q);
            }
            if (map_.closed) l.points.push_back(l.points.front());
            arr.markers.push_back(l);
        }
        track_pub_->publish(arr);
        nav_msgs::msg::Path path;
        path.header.frame_id = frame_;
        path.header.stamp = now();
        for (const auto& p : map_.line) {
            geometry_msgs::msg::PoseStamped q;
            q.header = path.header;
            q.pose.position.x = p.x;
            q.pose.position.y = p.y;
            q.pose.orientation.w = 1;
            path.poses.push_back(q);
        }
        if (map_.closed && !path.poses.empty()) path.poses.push_back(path.poses.front());
        centreline_pub_->publish(path);
        driverless_msgs::msg::ConeDetectionStamped cm;
        cm.header = path.header;
        auto add = [&](const std::vector<Point>& pts, uint8_t colour) {
            for (const auto& p : pts) {
                driverless_msgs::msg::Cone c;
                c.location.x = p.x;
                c.location.y = p.y;
                c.color = colour;
                cm.cones.push_back(c);
            }
        };
        add(map_.blue, driverless_msgs::msg::Cone::BLUE);
        add(map_.yellow, driverless_msgs::msg::Cone::YELLOW);
        add(map_.orange, driverless_msgs::msg::Cone::ORANGE_SMALL);
        cones_pub_->publish(cm);
    }

    std::unique_ptr<vd::Model> model_;
    std::unique_ptr<vd::Simulator> sim_;
    Track track_, map_;
    std::vector<Point> false_;
    rclcpp::Publisher<driverless_msgs::msg::ConeDetectionStamped>::SharedPtr cones_pub_;
    vd::State x_{};
    vd::Controls c_;
    double dt_, rtf_, publish_hz_, target_speed_, ay_target_, steer_rate_, cmd_timeout_, force_scale_;
    bool invert_cmd_steer_;
    std::string frame_, base_frame_, body_frame_, shown_body_frame_;
    double integ_ = 0, rack_cmd_ = 0, cmd_speed_ = 0, cmd_rack_ = 0, carry_ = 0, t_ = 0, last_pub_ = 0;
    double off_track_ = 0, off_track_time_ = 0, cmd_delay_ = 0;
    bool auto_reset_ = true, self_drive_ = true, publish_map_ = true;
    std::deque<std::array<double, 3>> pending_;  // time, speed, rack
    rclcpp::Subscription<vehicle_dynamics_sim::msg::Perturb>::SharedPtr perturb_sub_;
    OnSetParametersCallbackHandle::SharedPtr param_cb_;
    int near_ = 0;
    std::deque<Point> trail_;
    rclcpp::Time last_cmd_{0, 0, RCL_ROS_TIME}, last_wall_;
    rclcpp::Publisher<vehicle_dynamics_sim::msg::VehicleState>::SharedPtr state_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Publisher<MarkerArray>::SharedPtr marker_pub_, track_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr centreline_pub_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
    std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_;
    std::unique_ptr<lidar::Scene> scene_;
    std::unique_ptr<lidar::FairyLidar> lidar_;
    lidar::FairyLidar::Stats lidar_last_;
    rclcpp::TimerBase::SharedPtr lidar_log_;
    std::string lidar_frame_;
    bool ins_ = false;
    double ins_rate_ = 50, last_ins_ = -1;
    std::string ins_scenario_ = "dual_heading";
    bool ins_hdt_ = true;
    double ins_east_ = 0, ins_north_ = 0, ins_yaw_err_ = 0, ins_origin_x_ = 0, ins_origin_y_ = 0;
    std::mt19937 ins_rng_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr ins_odom_pub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr car_pose_sub_;
    std::deque<std::array<double, 4>> true_poses_;  // time, x, y, heading
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr ins_imu_pub_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr ins_vel_pub_;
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
