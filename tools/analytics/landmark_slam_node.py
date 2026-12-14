#!/usr/bin/env python3
"""landmark slam running live on cone detections

    python3 tools/analytics/landmark_slam_node.py --ros-args -p use_sim_time:=true
"""

from collections import deque
from dataclasses import fields
import math
import os
import sys
import time

import numpy as np
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformBroadcaster, TransformException, TransformListener

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time

from driverless_msgs.msg import Cone, ConeDetectionStamped
from geometry_msgs.msg import Point, PoseStamped, TransformStamped, Vector3Stamped
from nav_msgs.msg import Odometry, Path
from sbg_driver.msg import SbgEkfNav
from visualization_msgs.msg import Marker

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from analytics.geometry import compose, wrap  # noqa: E402
from analytics.gtsam_slam import GtsamConfig  # noqa: E402
from analytics.landmark_slam import LandmarkSlamConfig, _inverse, heading_gate, make_slam  # noqa: E402
from analytics.msgs import quat_yaw, stamp  # noqa: E402

MAP_FRAME = "landmark_map"
BASE_FRAME = "landmark_base"


def yaw_quat(yaw):
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


def to_msg_time(t):
    sec = int(math.floor(t))
    return Time(seconds=sec, nanoseconds=int((t - sec) * 1e9)).to_msg()


class LandmarkSlamNode(Node):
    def __init__(self):
        super().__init__("landmark_slam_node")
        self.declare_parameter("cones_topic", "/lidar/cone_detection")
        self.declare_parameter("odom_topic", "/imu/odometry")
        self.declare_parameter("ekf_nav_topic", "/sbg/ekf_nav")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("compare_frame", "track")  # slam_toolbox map frame
        self.declare_parameter("backend", "ekf")
        self.backend = self.get_parameter("backend").value
        self.declare_parameter("map_frame", MAP_FRAME)
        self.declare_parameter("child_frame", BASE_FRAME)
        self.declare_parameter("output_prefix", "landmark_slam")
        self.map_frame = self.get_parameter("map_frame").value
        self.child_frame = self.get_parameter("child_frame").value
        prefix = self.get_parameter("output_prefix").value.rstrip("/")
        self.declare_parameter("gtsam_huber_k", 0.0)
        self.graph_cfg = GtsamConfig(huber_k=self.get_parameter("gtsam_huber_k").value)
        # slam settings
        defaults = LandmarkSlamConfig()
        for f in fields(LandmarkSlamConfig):
            self.declare_parameter(f.name, getattr(defaults, f.name))
        self.cfg = LandmarkSlamConfig(**{f.name: self.get_parameter(f.name).value for f in fields(LandmarkSlamConfig)})

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_pub = TransformBroadcaster(self)
        self.static_tf_pub = StaticTransformBroadcaster(self)

        self.pose_pub = self.create_publisher(PoseStamped, f"{prefix}/pose", 10)
        self.path_pub = self.create_publisher(Path, f"{prefix}/path", 1)
        self.optimised_path_pub = (
            self.create_publisher(Path, f"{prefix}/optimised_path", 1) if self.backend == "gtsam" else None
        )
        self.map_pub = self.create_publisher(Marker, f"{prefix}/cones", 1)
        self.detection_pub = self.create_publisher(ConeDetectionStamped, f"{prefix}/cone_detection", 1)
        self.corr_pub = self.create_publisher(Vector3Stamped, f"{prefix}/correction", 10)
        self.toolbox_corr_pub = self.create_publisher(Vector3Stamped, f"{prefix}/toolbox_correction", 10)

        self.create_subscription(Odometry, self.get_parameter("odom_topic").value, self.odom_callback, 50)
        self.create_subscription(SbgEkfNav, self.get_parameter("ekf_nav_topic").value, self.ekf_nav_callback, 10)
        self.create_subscription(ConeDetectionStamped, self.get_parameter("cones_topic").value, self.cones_callback, 10)
        self.create_timer(1.0, self.slow_publish)

        self.reset()
        self.get_logger().info(f"Landmark SLAM ready with {self.backend}")

    def reset(self):
        self.slam = make_slam(self.cfg, self.backend, self.graph_cfg)
        self.last_detection_t = None
        self.odom = deque(maxlen=2000)
        self.pending = deque()
        self.first = None
        self.prev = None
        self.mount = None
        self.aligned = False
        self.path = []
        self.last_corr = None
        self.toolbox_first = None
        self.toolbox_last = None
        self.update_ms = deque(maxlen=200)
        self.heading_status = deque(maxlen=2000)

    def odom_callback(self, msg: Odometry):
        t = stamp(msg.header)
        if self.odom and t < self.odom[-1][0] - 1.0:
            self.get_logger().warn("time went backwards, resetting")
            self.reset()
        p = msg.pose.pose.position
        self.odom.append((t, p.x, p.y, quat_yaw(msg.pose.pose.orientation)))
        self.process_pending()

    def ekf_nav_callback(self, msg: SbgEkfNav):
        self.heading_status.append((stamp(msg.header), bool(msg.status.gps1_hdt_used and msg.status.heading_valid)))

    def cones_callback(self, msg: ConeDetectionStamped):
        self.pending.append(msg)
        self.process_pending()

    def odom_at(self, t):
        o = np.array(self.odom)
        if t < o[0, 0] or t > o[-1, 0]:
            return None
        return np.interp(t, o[:, 0], o[:, 1]), np.interp(t, o[:, 0], o[:, 2]), np.interp(t, o[:, 0], np.unwrap(o[:, 3]))

    def process_pending(self):
        # wait until odometry covers the detection time
        while self.pending and self.odom:
            t = stamp(self.pending[0].header)
            if t > self.odom[-1][0]:
                if self.odom[-1][0] - t < -1.0:
                    self.pending.popleft()  # odometry stopped
                    continue
                return
            self.process(self.pending.popleft())

    def lidar_mount(self, frame):
        if self.mount is None:
            try:
                tr = self.tf_buffer.lookup_transform(self.get_parameter("base_frame").value, frame, Time())
            except TransformException:
                return None
            p = tr.transform.translation
            self.mount = (p.x, p.y, quat_yaw(tr.transform.rotation))
        return self.mount

    def process(self, msg: ConeDetectionStamped):
        t = stamp(msg.header)
        p = self.odom_at(t)
        mount = self.lidar_mount(msg.header.frame_id)
        if p is None or mount is None:
            return
        if self.last_detection_t is not None and t <= self.last_detection_t:
            self.get_logger().warn("ignoring duplicate or out-of-order cone frame", throttle_duration_sec=5)
            return
        self.last_detection_t = t
        t0 = time.perf_counter()
        if self.first is None:
            self.first = p
        if self.prev is not None:
            self.slam.predict(compose(_inverse(self.prev), p))
        self.prev = p
        status = np.asarray(self.heading_status).reshape(-1, 2)
        heading_valid = heading_gate(status[:, 0], status[:, 1], self.cfg.heading_max_age)(t)
        if self.cfg.heading_sigma > 0 and heading_valid:
            self.slam.update_heading(p[2] - self.first[2], self.cfg.heading_sigma)

        lx = np.array([c.location.x for c in msg.cones])
        ly = np.array([c.location.y for c in msg.cones])
        bx, by, _ = compose(mount, (lx, ly, 0.0))
        self.slam.update(np.c_[bx, by], t)
        self.update_ms.append((time.perf_counter() - t0) * 1e3)

        pose = compose(self.first, tuple(self.slam.mu[:3]))
        corr = compose(pose, _inverse(p))
        self.path.append((t, *pose))
        self.align(t, pose)
        self.publish_pose(t, pose)
        self.publish_correction(t, corr)
        self.publish_toolbox_correction(t)
        self.publish_map(t)

    def align(self, t, pose):
        """place the landmark map on the slam_toolbox map so both show together"""
        if self.aligned:
            return
        try:
            tr = self.tf_buffer.lookup_transform(
                self.get_parameter("compare_frame").value,
                self.get_parameter("base_frame").value,
                Time.from_msg(to_msg_time(t)),
            )
            q = tr.transform.rotation
            ref = (tr.transform.translation.x, tr.transform.translation.y, quat_yaw(q))
            offset = compose(ref, _inverse(pose))
            parent = self.get_parameter("compare_frame").value
        except TransformException:
            offset, parent = (0.0, 0.0, 0.0), None
        if parent is None:
            return  # no slam_toolbox map, landmark_map is its own root
        msg = TransformStamped()
        msg.header.stamp = to_msg_time(t)
        msg.header.frame_id = parent
        msg.child_frame_id = self.map_frame
        msg.transform.translation.x, msg.transform.translation.y = offset[0], offset[1]
        q = msg.transform.rotation
        q.x, q.y, q.z, q.w = yaw_quat(offset[2])
        self.static_tf_pub.sendTransform(msg)
        self.aligned = True
        self.get_logger().info(f"landmark map aligned to {parent}")

    def publish_pose(self, t, pose):
        msg = PoseStamped()
        msg.header.stamp = to_msg_time(t)
        msg.header.frame_id = self.map_frame
        msg.pose.position.x, msg.pose.position.y = pose[0], pose[1]
        q = msg.pose.orientation
        q.x, q.y, q.z, q.w = yaw_quat(pose[2])
        self.pose_pub.publish(msg)

        tr = TransformStamped()
        tr.header = msg.header
        tr.child_frame_id = self.child_frame
        tr.transform.translation.x, tr.transform.translation.y = pose[0], pose[1]
        tr.transform.rotation = msg.pose.orientation
        self.tf_pub.sendTransform(tr)

    def _correction_msg(self, t, corr, first, last, odom_pose=None):
        """offset and yaw from the start, and the change since the last update"""
        msg = Vector3Stamped()
        msg.header.stamp = to_msg_time(t)
        msg.vector.x = math.hypot(corr[0] - first[0], corr[1] - first[1])
        msg.vector.y = math.degrees(wrap(corr[2] - first[2]))
        msg.vector.z = 0.0
        if last is not None:
            p = odom_pose if odom_pose is not None else self.odom_at(t)
            if p is not None:
                before, after = compose(last, p), compose(corr, p)
                msg.vector.z = math.hypot(after[0] - before[0], after[1] - before[1])
        return msg

    def publish_correction(self, t, corr):
        self.corr_pub.publish(self._correction_msg(t, corr, (0.0, 0.0, 0.0), self.last_corr))
        self.last_corr = corr

    def publish_toolbox_correction(self, t):
        try:
            tr = self.tf_buffer.lookup_transform(self.get_parameter("compare_frame").value, "odom", Time())
        except TransformException:
            return
        corr = (tr.transform.translation.x, tr.transform.translation.y, quat_yaw(tr.transform.rotation))
        if self.toolbox_first is None:
            self.toolbox_first = corr
        try:
            base = self.tf_buffer.lookup_transform("odom", self.get_parameter("base_frame").value, Time())
        except TransformException:
            return
        p = (base.transform.translation.x, base.transform.translation.y, quat_yaw(base.transform.rotation))
        self.toolbox_corr_pub.publish(self._correction_msg(t, corr, self.toolbox_first, self.toolbox_last, p))
        self.toolbox_last = corr

    def publish_map(self, t):
        lm = self.slam.landmarks()
        if not len(lm):
            return
        wx, wy, _ = compose(self.first, (lm[:, 0], lm[:, 1], 0.0))
        m = Marker()
        m.header.stamp = to_msg_time(t)
        m.header.frame_id = self.map_frame
        m.ns = "landmark_slam"
        m.type = Marker.SPHERE_LIST
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.3
        m.color.r, m.color.g, m.color.b, m.color.a = 0x4A / 255, 0x3A / 255, 0xA7 / 255, 1.0
        m.points = [Point(x=float(x), y=float(y), z=0.15) for x, y in zip(wx, wy)]
        self.map_pub.publish(m)

        det = ConeDetectionStamped()
        det.header = m.header
        det.cones = [Cone(location=Point(x=float(x), y=float(y)), color=Cone.UNKNOWN) for x, y in zip(wx, wy)]
        self.detection_pub.publish(det)

    def slow_publish(self):
        if not self.path:
            return
        self.path_pub.publish(self.path_message(self.path))
        if self.optimised_path_pub is not None:
            poses = self.slam.trajectory()
            world = np.column_stack(compose(self.first, tuple(poses.T)))
            path = np.column_stack((self.slam.timestamps, world))
            self.optimised_path_pub.publish(self.path_message(path))
        if self.update_ms:
            self.get_logger().info(
                f"{self.slam.n_landmarks} cones, update {np.mean(self.update_ms):.1f} ms avg "
                f"{np.max(self.update_ms):.1f} ms max",
                throttle_duration_sec=5,
            )

    def path_message(self, path):
        msg = Path()
        msg.header.stamp = to_msg_time(path[-1][0])
        msg.header.frame_id = self.map_frame
        for t, x, y, yaw in path[::2]:
            ps = PoseStamped()
            ps.header.stamp = to_msg_time(t)
            ps.header.frame_id = self.map_frame
            ps.pose.position.x, ps.pose.position.y = x, y
            q = ps.pose.orientation
            q.x, q.y, q.z, q.w = yaw_quat(yaw)
            msg.poses.append(ps)
        return msg


def main(args=None):
    rclpy.init(args=args)
    node = LandmarkSlamNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
