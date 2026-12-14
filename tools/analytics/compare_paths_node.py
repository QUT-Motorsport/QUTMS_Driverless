#!/usr/bin/env python3
"""traced position from the bag vs the live stack, for foxglove

    python3 tools/analytics/compare_paths_node.py --ros-args -p use_sim_time:=true
"""

import math
import os
import sys

from tf2_ros import Buffer, TransformException, TransformListener

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time

from geometry_msgs.msg import PoseStamped, Vector3Stamped
from nav_msgs.msg import Path
from tf2_msgs.msg import TFMessage

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from analytics.geometry import compose  # noqa: E402
from analytics.landmark_slam import _inverse  # noqa: E402
from analytics.msgs import quat_yaw  # noqa: E402

FRAME = "track"


def yaw_quat(yaw):
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


class ComparePaths(Node):
    def __init__(self):
        super().__init__("compare_paths_node")
        self.declare_parameter("recorded_tf", "/recorded/tf")
        self.declare_parameter("min_step", 0.05)  # metres between path points
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(TFMessage, self.get_parameter("recorded_tf").value, self.recorded_callback, 100)
        self.track_odom = None
        self.original = None  # latest pose the car had on the day
        self.align = None  # recorded track frame into the live one
        self.paths = {"original": [], "toolbox": [], "landmark": []}
        self.path_pubs = {k: self.create_publisher(Path, f"/compare/{k}_path", 1) for k in self.paths}
        self.pose_pubs = {k: self.create_publisher(PoseStamped, f"/compare/{k}_pose", 10) for k in self.paths}
        self.offset_pub = self.create_publisher(Vector3Stamped, "/compare/offset", 10)
        self.create_timer(0.1, self.sample)
        self.create_timer(1.0, self.publish_paths)
        self.get_logger().info("---Compare paths node initialised---")

    def recorded_callback(self, msg: TFMessage):
        for tr in msg.transforms:
            p = tr.transform.translation
            pose = (p.x, p.y, quat_yaw(tr.transform.rotation))
            if tr.header.frame_id == "track" and tr.child_frame_id == "odom":
                self.track_odom = pose
            elif tr.header.frame_id == "odom" and tr.child_frame_id == "base_footprint" and self.track_odom:
                self.original = compose(self.track_odom, pose)

    def live(self, child):
        try:
            tr = self.tf_buffer.lookup_transform(FRAME, child, Time())
        except TransformException:
            return None
        p = tr.transform.translation
        return (p.x, p.y, quat_yaw(tr.transform.rotation))

    def sample(self):
        now = self.get_clock().now().to_msg()
        toolbox, landmark = self.live("base_footprint"), self.live("landmark_base")
        original = self.original
        if original and toolbox and self.align is None:
            self.align = compose(toolbox, _inverse(original))
            self.get_logger().info("recorded path lined up with the live one")
        if original and self.align:
            original = compose(self.align, original)
        poses = {"original": original if self.align else None, "toolbox": toolbox, "landmark": landmark}
        for name, pose in poses.items():
            if pose is None:
                continue
            path = self.paths[name]
            if (
                not path
                or math.hypot(pose[0] - path[-1][0], pose[1] - path[-1][1]) > self.get_parameter("min_step").value
            ):
                path.append(pose)
            self.pose_pubs[name].publish(self.pose_msg(pose, now))
        if poses["original"] and toolbox:
            off = Vector3Stamped()
            off.header.stamp = now
            off.vector.x = math.dist(toolbox[:2], poses["original"][:2])
            off.vector.y = math.dist(landmark[:2], poses["original"][:2]) if landmark else 0.0
            off.vector.z = math.dist(landmark[:2], toolbox[:2]) if landmark else 0.0
            self.offset_pub.publish(off)

    def pose_msg(self, pose, stamp):
        msg = PoseStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = FRAME
        msg.pose.position.x, msg.pose.position.y = float(pose[0]), float(pose[1])
        q = msg.pose.orientation
        q.x, q.y, q.z, q.w = yaw_quat(pose[2])
        return msg

    def publish_paths(self):
        now = self.get_clock().now().to_msg()
        for name, path in self.paths.items():
            msg = Path()
            msg.header.stamp = now
            msg.header.frame_id = FRAME
            msg.poses = [self.pose_msg(p, now) for p in path]
            self.path_pubs[name].publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ComparePaths()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
