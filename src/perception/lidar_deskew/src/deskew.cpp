// moves each lidar point to where it was at the cloud's stamp
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <vector>

namespace lidar_deskew {

using sensor_msgs::msg::PointCloud2;

class Deskew : public rclcpp::Node {
   public:
    explicit Deskew(const rclcpp::NodeOptions& options) : Node("lidar_deskew_node", options) {
        fixed_ = declare_parameter("fixed_frame", std::string("odom"));
        target_ = declare_parameter("target_frame", std::string("velodyne"));
        period_ = declare_parameter("sample_period", 0.005);
        max_range_ = declare_parameter("max_range", 60.0);
        tf_ = std::make_unique<tf2_ros::Buffer>(get_clock());
        listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_);
        pub_ = create_publisher<PointCloud2>("points_out", rclcpp::SensorDataQoS());
        sub_ = create_subscription<PointCloud2>("points_in", rclcpp::SensorDataQoS(),
                                                [this](PointCloud2::UniquePtr m) { on_cloud(*m); });
    }

   private:
    Eigen::Isometry3d lookup(const std::string& to, const std::string& from, double t) {
        auto ts =
            tf_->lookupTransform(to, from, tf2::TimePoint(std::chrono::nanoseconds(static_cast<int64_t>(t * 1e9))));
        return tf2::transformToEigen(ts);
    }

    bool sensor_pose(const std::string& sensor, double t, Eigen::Isometry3d& out) {
        auto tp = tf2::TimePoint(std::chrono::nanoseconds(static_cast<int64_t>(t * 1e9)));
        std::string err;
        if (tf_->canTransform(fixed_, sensor, tp, tf2::durationFromSec(0.05), &err)) {
            out = tf2::transformToEigen(tf_->lookupTransform(fixed_, sensor, tp));
            return true;
        }
        try {
            out = tf2::transformToEigen(tf_->lookupTransform(fixed_, sensor, tf2::TimePointZero));
            return true;
        } catch (const tf2::TransformException& e) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "no odometry: %s", e.what());
            return false;
        }
    }

    void on_cloud(const PointCloud2& in) {
        bool timed = false;
        for (auto& f : in.fields) timed |= f.name == "timestamp";
        double t0 = rclcpp::Time(in.header.stamp).seconds();
        size_t n = static_cast<size_t>(in.width) * in.height;

        double t_min = t0, t_max = t0;
        if (timed && n > 0) {
            sensor_msgs::PointCloud2ConstIterator<double> it(in, "timestamp");
            t_min = t_max = *it;
            for (size_t i = 0; i < n; ++i, ++it) t_min = std::min(t_min, *it), t_max = std::max(t_max, *it);
            if (t_max - t_min > 0.5 || std::abs(t_min - t0) > 0.5) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "point times look wrong, not correcting");
                timed = false;
            }
        }

        Eigen::Isometry3d target_from_fixed;
        std::vector<Eigen::Isometry3d> poses;
        int k = timed ? std::max(1, static_cast<int>(std::ceil((t_max - t_min) / period_))) : 0;
        try {
            Eigen::Isometry3d fixed_from_target;
            if (!sensor_pose(target_, t0, fixed_from_target)) return;
            target_from_fixed = fixed_from_target.inverse();
            poses.resize(k + 1);
            for (int j = 0; j <= k; ++j)
                if (!sensor_pose(in.header.frame_id, t_min + j * (t_max - t_min) / std::max(1, k), poses[j])) return;
            if (!timed) {
                poses.resize(1);
                if (!sensor_pose(in.header.frame_id, t0, poses[0])) return;
            }
        } catch (const tf2::TransformException& e) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "%s", e.what());
            return;
        }
        std::vector<Eigen::Isometry3d> to_target(poses.size());
        for (size_t j = 0; j < poses.size(); ++j) to_target[j] = target_from_fixed * poses[j];

        PointCloud2 out;
        out.header.stamp = in.header.stamp;
        out.header.frame_id = target_;
        sensor_msgs::PointCloud2Modifier mod(out);
        mod.setPointCloud2Fields(4, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1,
                                 sensor_msgs::msg::PointField::FLOAT32, "z", 1, sensor_msgs::msg::PointField::FLOAT32,
                                 "intensity", 1, sensor_msgs::msg::PointField::FLOAT32);
        mod.resize(n);
        sensor_msgs::PointCloud2ConstIterator<float> ix(in, "x"), iy(in, "y"), iz(in, "z"), ii(in, "intensity");
        std::unique_ptr<sensor_msgs::PointCloud2ConstIterator<double>> it;
        if (timed) it = std::make_unique<sensor_msgs::PointCloud2ConstIterator<double>>(in, "timestamp");
        sensor_msgs::PointCloud2Iterator<float> ox(out, "x"), oy(out, "y"), oz(out, "z"), oi(out, "intensity");
        size_t m = 0;
        double span = std::max(1e-9, t_max - t_min);
        for (size_t i = 0; i < n; ++i, ++ix, ++iy, ++iz, ++ii) {
            double t = timed ? **it : t0;
            if (timed) ++*it;
            if (!std::isfinite(*ix) || std::hypot(*ix, *iy) > max_range_) continue;
            Eigen::Vector3d p(*ix, *iy, *iz), q;
            if (timed) {
                double s = std::clamp((t - t_min) / span * k, 0.0, static_cast<double>(k));
                int j = std::min(static_cast<int>(s), k - 1);
                double f = s - j;
                q = (1 - f) * (to_target[j] * p) + f * (to_target[j + 1] * p);
            } else {
                q = to_target[0] * p;
            }
            *ox = static_cast<float>(q.x()), *oy = static_cast<float>(q.y()), *oz = static_cast<float>(q.z());
            *oi = *ii;
            ++ox, ++oy, ++oz, ++oi, ++m;
        }
        mod.resize(m);
        out.is_dense = true;
        pub_->publish(out);
    }

    std::string fixed_, target_;
    double period_ = 0.005, max_range_ = 60;
    std::unique_ptr<tf2_ros::Buffer> tf_;
    std::unique_ptr<tf2_ros::TransformListener> listener_;
    rclcpp::Publisher<PointCloud2>::SharedPtr pub_;
    rclcpp::Subscription<PointCloud2>::SharedPtr sub_;
};

}  // namespace lidar_deskew

RCLCPP_COMPONENTS_REGISTER_NODE(lidar_deskew::Deskew)
