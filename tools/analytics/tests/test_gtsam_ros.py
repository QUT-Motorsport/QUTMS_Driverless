"""check live and offline landmark estimates agree"""

import importlib.util
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


@unittest.skipUnless(
    all(importlib.util.find_spec(p) for p in ("gtsam", "rclpy", "driverless_msgs")), "source ROS and install GTSAM"
)
class LiveGtsam(unittest.TestCase):
    def test_live_callbacks_match_offline_and_reset_on_rewind(self):
        from analytics.cone_map import Cones
        from analytics.geometry import PoseSource
        from analytics.landmark_slam import run
        from landmark_slam_node import LandmarkSlamNode, to_msg_time

        import rclpy

        from driverless_msgs.msg import Cone, ConeDetectionStamped
        from geometry_msgs.msg import Point
        from nav_msgs.msg import Odometry

        rclpy.init(
            args=[
                "--ros-args",
                "-p",
                "backend:=gtsam",
                "-p",
                "heading_sigma:=0.0",
                "-p",
                "map_frame:=test_map",
                "-p",
                "child_frame:=test_base",
                "-p",
                "output_prefix:=test_gtsam",
            ]
        )
        node = LandmarkSlamNode()
        try:
            node.mount = (0.5, 0.1, 0.02)
            node.align = lambda *args: None
            node.publish_toolbox_correction = lambda *args: None
            ts = 10 + np.arange(10) * 0.125
            xy = np.array([[5.0, 2.0], [5.0, -2.0], [9.0, 3.0], [9.0, -3.0]])
            x, y, yaw = np.arange(10) * 0.1, np.arange(10) * 0.02, np.arange(10) * 0.01
            for k, t in enumerate(ts):
                odom = Odometry()
                odom.header.stamp = to_msg_time(t)
                odom.pose.pose.position.x = float(x[k])
                odom.pose.pose.position.y = float(y[k])
                odom.pose.pose.orientation.z = float(np.sin(yaw[k] / 2))
                odom.pose.pose.orientation.w = float(np.cos(yaw[k] / 2))
                node.odom_callback(odom)
                msg = ConeDetectionStamped()
                msg.header.stamp = to_msg_time(t)
                msg.header.frame_id = "velodyne"
                msg.cones = [Cone(location=Point(x=float(a), y=float(b))) for a, b in xy]
                node.cones_callback(msg)
            cones = Cones(np.repeat(ts, len(xy)), np.tile(xy[:, 0], len(ts)), np.tile(xy[:, 1], len(ts)), node.mount)
            source = PoseSource("test", "", ts, x, y, yaw)
            result = run(cones, source, node.cfg, backend="gtsam")
            np.testing.assert_allclose(np.array(node.path)[:, 1:], result.pose, atol=1e-8)
            np.testing.assert_allclose(node.slam.landmarks(), result.landmarks, atol=1e-8)
            node.slow_publish()
            self.assertEqual(node.path_message(node.path).header.frame_id, "test_map")
            node.cones_callback(msg)
            self.assertEqual(node.slam.pose_count, len(ts))
            odom.header.stamp = to_msg_time(1.0)
            node.odom_callback(odom)
            self.assertEqual(node.slam.pose_count, 0)
            self.assertEqual(node.path, [])
        finally:
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    unittest.main()
