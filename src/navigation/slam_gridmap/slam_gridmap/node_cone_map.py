"""cone map from the lidar detections and INS odometry"""
from collections import deque
import math

import numpy as np
from tf2_ros import Buffer, TransformBroadcaster, TransformListener

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time

from driverless_msgs.msg import Cone, ConeDetectionStamped, ConeWithCovariance
from geometry_msgs.msg import Point, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker, MarkerArray

from slam_gridmap.cone_map_core import ConeMapCore, ins_model


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class ConeMap(Node):
    def __init__(self):
        super().__init__("cone_map_node")
        p = self.declare_parameter
        self.map_frame = p("map_frame", "cone_map").value
        self.odom_frame = p("odom_frame", "odom").value
        self.base_frame = p("base_frame", "base_footprint").value
        m = self.core = ConeMapCore()
        m.sigma0 = p("sigma_base", m.sigma0).value  # m
        m.sigma_r = p("sigma_per_m", m.sigma_r).value  # m per m
        m.view_min = p("view_min_range", m.view_min).value
        m.view_max = p("view_max_range", m.view_max).value
        m.view_half = math.radians(p("view_half_angle", math.degrees(m.view_half)).value)
        m.p_false = p("false_detection_rate", m.p_false).value
        self.frames = 0
        self.skipped = 0
        self.waiting = deque()
        self.waited = 0.0
        # s
        self.pose_wait = self.declare_parameter("pose_wait", 1.0).value
        self.corr = (0.0, 0.0, 0.0)
        self.create_timer(0.05, self.send_frame)
        self.create_timer(0.01, self.work)

        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.br = TransformBroadcaster(self)
        self.create_subscription(
            ConeDetectionStamped, "lidar/cone_detection", self.on_detection, qos_profile_sensor_data
        )
        self.create_subscription(Odometry, "imu/odometry", self.on_ins, qos_profile_sensor_data)
        self.pub = self.create_publisher(ConeDetectionStamped, "slam/cone_map", 1)
        self.pub_all = self.create_publisher(ConeDetectionStamped, "slam/cone_map_unconfirmed", 1)
        self.pub_pose = self.create_publisher(PoseWithCovarianceStamped, "slam/cone_map_pose", 1)
        self.pub_markers = self.create_publisher(MarkerArray, "slam/cone_map_markers", 1)

    def on_ins(self, msg):
        c = msg.pose.covariance
        self.core.ins = ins_model(math.sqrt(max(c[0], 0.0)), math.sqrt(max(c[35], 0.0)))

    def odom_pose(self, frame, stamp):
        b = self.tf.lookup_transform(self.odom_frame, frame, Time.from_msg(stamp))
        return b.transform.translation.x, b.transform.translation.y, yaw_of(b.transform.rotation)

    def on_detection(self, msg):
        self.waiting.append(msg)
        self.work()

    def work(self):
        while self.waiting:
            msg = self.waiting[0]
            try:
                lidar = self.odom_pose(msg.header.frame_id, msg.header.stamp)
                car = self.odom_pose(self.base_frame, msg.header.stamp)
            except Exception as e:
                age = (self.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds * 1e-9
                if age < self.pose_wait:
                    return
                self.waiting.popleft()
                self.skipped += 1
                self.get_logger().warn(
                    f"frame left out, no pose for it after {age:.1f} s ({self.skipped} so far): {e}",
                    throttle_duration_sec=2.0,
                )
                continue
            self.waiting.popleft()
            self.waited = max(
                self.waited, (self.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds * 1e-9
            )
            self.use(msg, lidar, car)

    def use(self, msg, lidar, car):
        d = np.array([[k.location.x, k.location.y] for k in msg.cones]).reshape(-1, 2)
        m = self.core
        m.update(Time.from_msg(msg.header.stamp).nanoseconds * 1e-9, d, lidar, car[:2])
        self.corr = m.correction(car[:2])
        self.send_frame()
        self.publish(msg.header.stamp, car)
        self.frames += 1
        if self.frames % 50 == 0:
            e, P = m.x[:3], m.P
            self.get_logger().info(
                f"INS error {e[0]:+.2f} {e[1]:+.2f} m {-math.degrees(e[2]):+.2f} deg, known to "
                f"{math.sqrt(P[0, 0]):.2f} m {math.degrees(math.sqrt(P[2, 2])):.2f} deg, pose {1000 * m.x[3]:+.0f} ms off the lidar; "
                f"{int(m.confirmed().sum())} cones and {int((~m.confirmed()).sum())} unconfirmed; "
                f"oldest frame used {1000 * self.waited:.0f} ms, {self.skipped} left out"
            )
            self.waited = 0.0

    def send_frame(self):
        cx, cy, ct = self.corr
        c, s = math.cos(ct), math.sin(ct)
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.odom_frame
        t.child_frame_id = self.map_frame
        t.transform.translation.x = -(c * cx + s * cy)
        t.transform.translation.y = -(-s * cx + c * cy)
        t.transform.rotation.z = math.sin(-ct / 2)
        t.transform.rotation.w = math.cos(-ct / 2)
        self.br.sendTransform(t)

    def publish(self, stamp, car):
        m = self.core
        c, ok, rel = m.cones, m.confirmed(), m.relative_cov()
        for pub, pick in ((self.pub, ok), (self.pub_all, ~ok)):
            out = ConeDetectionStamped()
            out.header.stamp = stamp
            out.header.frame_id = self.map_frame
            for (x, y), cov in zip(c[pick], rel[pick]):
                cone = Cone(location=Point(x=float(x), y=float(y), z=0.0), color=Cone.UNKNOWN)
                out.cones.append(cone)
                out.cones_with_cov.append(ConeWithCovariance(cone=cone, covariance=[float(v) for v in cov.reshape(-1)]))
            pub.publish(out)
        x, y, h = m.to_map(car[0], car[1], car[2], car[:2])
        pose = PoseWithCovarianceStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = self.map_frame
        pose.pose.pose.position.x, pose.pose.pose.position.y = x, y
        pose.pose.pose.orientation.z, pose.pose.pose.orientation.w = math.sin(h / 2), math.cos(h / 2)
        cov = np.zeros((6, 6))
        cov[np.ix_([0, 1, 5], [0, 1, 5])] = m.P[:3, :3]
        pose.pose.covariance = [float(v) for v in cov.reshape(-1)]
        self.pub_pose.publish(pose)
        arr = MarkerArray()
        arr.markers.append(Marker(action=Marker.DELETEALL))
        for i, (x, y) in enumerate(c):
            mk = Marker(ns="confirmed" if ok[i] else "unconfirmed", id=i, type=Marker.CYLINDER)
            mk.header.frame_id = self.map_frame
            mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = float(x), float(y), 0.15
            mk.pose.orientation.w = 1.0
            mk.scale.x = mk.scale.y = 0.25 if ok[i] else 0.12
            mk.scale.z = 0.3
            mk.color.r, mk.color.g, mk.color.b, mk.color.a = (0.9, 0.35, 0.0, 1.0) if ok[i] else (0.5, 0.5, 0.5, 0.5)
            arr.markers.append(mk)
            if ok[i]:
                un = Marker(ns="unsure", id=i, type=Marker.CYLINDER)
                un.header.frame_id = self.map_frame
                un.pose.position.x, un.pose.position.y, un.pose.position.z = float(x), float(y), 0.01
                un.pose.orientation.w = 1.0
                un.scale.x = un.scale.y = 4 * math.sqrt(max(0.5 * (rel[i, 0, 0] + rel[i, 1, 1]), 0.0))
                un.scale.z = 0.01
                un.color.r, un.color.g, un.color.b, un.color.a = 0.9, 0.35, 0.0, 0.25
                arr.markers.append(un)
        for mk in arr.markers:
            mk.frame_locked = True
        self.pub_markers.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(ConeMap())
    rclpy.shutdown()


if __name__ == "__main__":
    main()
