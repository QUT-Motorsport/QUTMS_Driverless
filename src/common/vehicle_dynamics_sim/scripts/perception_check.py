#!/usr/bin/env python3
"""lidar cone detections against the real cones"""
import csv
import math

from tf2_ros import Buffer, TransformListener

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time

from driverless_msgs.msg import ConeDetectionStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

BANDS = [0, 5, 10, 15, 20, 25, 40]


def quat_rotate(q, v):
    x, y, z, w = q.x, q.y, q.z, q.w
    vx, vy, vz = v
    cx, cy, cz = y * vz - z * vy, z * vx - x * vz, x * vy - y * vx
    ccx, ccy, ccz = y * cz - z * cy, z * cx - x * cz, x * cy - y * cx
    return vx + 2 * (w * cx + ccx), vy + 2 * (w * cy + ccy), vz + 2 * (w * cz + ccz)


class PerceptionCheck(Node):
    def __init__(self):
        super().__init__("perception_check")
        self.frame = self.declare_parameter("map_frame", "track").value
        self.radius = self.declare_parameter("match_radius", 0.5).value
        self.max_range = self.declare_parameter("max_range", 25.0).value
        self.min_range = self.declare_parameter("min_range", 3.0).value
        self.truth = []
        with open(self.declare_parameter("track_file", "").value) as f:
            for row in csv.DictReader(f):
                if row["tag"] in ("blue", "yellow", "orange", "big_orange"):
                    self.truth.append((float(row["x"]), float(row["y"])))
        self.tf = Buffer(cache_time=Duration(seconds=5))
        TransformListener(self.tf, self)
        self.base_frame = self.declare_parameter("base_frame", "base_footprint").value
        self.truth_pose = []
        self.create_subscription(Odometry, "vehicle_dynamics/odometry", self.on_odom, 50)
        self.pub = self.create_publisher(MarkerArray, "vehicle_dynamics_sim/perception_check/markers", 1)
        self.summary_pub = self.create_publisher(String, "vehicle_dynamics_sim/perception_check/summary", 1)
        self.create_subscription(
            ConeDetectionStamped, self.declare_parameter("detections", "lidar/cone_detection").value, self.on_frame, 5
        )
        n = len(BANDS) - 1
        self.found, self.visible, self.false, self.err = [0] * n, [0] * n, [0] * n, [0.0] * n
        self.frames = 0
        self.create_timer(5.0, self.report)
        self.get_logger().info(f"{len(self.truth)} cones to check against")

    def band(self, r):
        for i in range(len(BANDS) - 1):
            if BANDS[i] <= r < BANDS[i + 1]:
                return i
        return None

    def on_odom(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.truth_pose.append(
            (Time.from_msg(m.header.stamp).nanoseconds, m.pose.pose.position.x, m.pose.pose.position.y, yaw)
        )
        del self.truth_pose[:-500]

    def truth_at(self, ns):
        v = self.truth_pose
        if len(v) < 2 or ns < v[0][0] or ns > v[-1][0] + 50_000_000:
            return None
        for a, b in zip(v, v[1:]):
            if a[0] <= ns <= b[0]:
                f = (ns - a[0]) / max(1, b[0] - a[0])
                return (
                    a[1] + f * (b[1] - a[1]),
                    a[2] + f * (b[2] - a[2]),
                    a[3] + f * math.remainder(b[3] - a[3], 2 * math.pi),
                )
        return v[-1][1:]

    def on_frame(self, msg):
        stamp = Time.from_msg(msg.header.stamp)
        truth = self.truth_at(stamp.nanoseconds)
        try:
            t = self.tf.lookup_transform(self.base_frame, msg.header.frame_id, stamp, Duration(seconds=0.2))
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f"no transform: {e}", throttle_duration_sec=5)
            return
        if truth is None:
            return
        bx, by, byaw = truth
        cy, sy = math.cos(byaw), math.sin(byaw)
        q, s = t.transform.rotation, t.transform.translation

        def to_track(v):
            x, y, _ = quat_rotate(q, v)
            x, y = x + s.x, y + s.y
            return bx + cy * x - sy * y, by + sy * x + cy * y

        class P:
            pass

        p = P()
        p.x, p.y = to_track((0.0, 0.0, 0.0))
        dets = [to_track((c.location.x, c.location.y, c.location.z)) for c in msg.cones]
        in_range = [
            i for i, (x, y) in enumerate(self.truth) if self.min_range <= math.hypot(x - p.x, y - p.y) <= self.max_range
        ]
        taken, matched = set(), {}
        pairs = sorted(
            (
                (math.hypot(dx - self.truth[i][0], dy - self.truth[i][1]), d, i)
                for d, (dx, dy) in enumerate(dets)
                for i in in_range
            ),
            key=lambda e: e[0],
        )
        for dist, d, i in pairs:
            if dist > self.radius:
                break
            if d in matched or i in taken:
                continue
            matched[d] = (i, dist)
            taken.add(i)
        self.frames += 1
        for i in in_range:
            b = self.band(math.hypot(self.truth[i][0] - p.x, self.truth[i][1] - p.y))
            if b is not None:
                self.visible[b] += 1
                if i in taken:
                    self.found[b] += 1
        for d, (dx, dy) in enumerate(dets):
            b = self.band(math.hypot(dx - p.x, dy - p.y))
            if b is None:
                continue
            if d in matched:
                self.err[b] += matched[d][1]
            else:
                self.false[b] += 1

        arr = MarkerArray()
        clear = Marker(action=Marker.DELETEALL)
        clear.header.frame_id = self.frame
        arr.markers.append(clear)

        def sphere(ns, pts, rgb, size):
            m = Marker(ns=ns, type=Marker.SPHERE_LIST, action=Marker.ADD)
            m.header.frame_id = self.frame
            m.header.stamp = msg.header.stamp
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = size
            m.color.r, m.color.g, m.color.b = rgb
            m.color.a = 0.9
            from geometry_msgs.msg import Point

            m.points = [Point(x=x, y=y, z=z) for x, y, z in pts]
            return m

        for ns, pts, rgb, size in (
            ("found", [(dets[d][0], dets[d][1], 0.55) for d in matched], (0.1, 0.8, 0.2), 0.18),
            ("false", [(x, y, 0.55) for d, (x, y) in enumerate(dets) if d not in matched], (0.95, 0.1, 0.1), 0.22),
            (
                "missed",
                [(self.truth[i][0], self.truth[i][1], 0.55) for i in in_range if i not in taken],
                (1.0, 0.55, 0.0),
                0.14,
            ),
        ):
            if pts:
                arr.markers.append(sphere(ns, pts, rgb, size))
        self.pub.publish(arr)

    def report(self):
        if not self.frames:
            return
        lines = [f"{self.frames} frames"]
        for b in range(len(BANDS) - 1):
            if not self.visible[b] and not self.false[b]:
                continue
            rec = self.found[b] / self.visible[b] if self.visible[b] else float("nan")
            err = self.err[b] / self.found[b] if self.found[b] else float("nan")
            lines.append(
                f"{BANDS[b]:>2}-{BANDS[b + 1]:<2} m: found {100 * rec:5.1f}%  error {100 * err:4.1f} cm  "
                f"false {self.false[b] / self.frames:.2f}/frame"
            )
        text = "\n".join(lines)
        self.summary_pub.publish(String(data=text))
        self.get_logger().info("\n" + text)


def main():
    rclpy.init()
    rclpy.spin(PerceptionCheck())


if __name__ == "__main__":
    main()
