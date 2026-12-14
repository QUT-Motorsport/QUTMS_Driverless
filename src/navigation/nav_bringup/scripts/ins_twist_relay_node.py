#!/usr/bin/env python3
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from geometry_msgs.msg import TwistWithCovarianceStamped
from nav_msgs.msg import Odometry


def rotate_covariance(cov, c, s):
    """rotate linear velocity and its cross covariances"""
    matrix = [list(cov[6 * i : 6 * i + 6]) for i in range(6)]
    row0, row1 = matrix[0][:], matrix[1][:]
    matrix[0] = [c * a + s * b for a, b in zip(row0, row1)]
    matrix[1] = [-s * a + c * b for a, b in zip(row0, row1)]
    for row in matrix:
        a, b = row[0], row[1]
        row[0], row[1] = c * a + s * b, -s * a + c * b
    return [value for row in matrix for value in row]


class InsTwistRelay(Node):
    """ins velocity in the car frame, in the type robot_localization takes"""

    def __init__(self):
        super().__init__("ins_twist_relay_node")
        self.declare_parameter("input", "imu/odometry")
        self.declare_parameter("output", "imu/body_twist")
        # sbg odometry twist is in the world frame, rotate it into the car frame
        self.declare_parameter("rotate_to_body", True)
        self.pub = self.create_publisher(TwistWithCovarianceStamped, self.get_parameter("output").value, 10)
        self.create_subscription(Odometry, self.get_parameter("input").value, self.callback, 10)
        self.get_logger().info("---INS twist relay initialised---")

    def callback(self, msg: Odometry):
        tw = msg.twist.twist
        vx, vy = tw.linear.x, tw.linear.y
        cov = list(msg.twist.covariance)
        if self.get_parameter("rotate_to_body").value:
            q = msg.pose.pose.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            c, s = math.cos(yaw), math.sin(yaw)
            vx, vy = c * tw.linear.x + s * tw.linear.y, -s * tw.linear.x + c * tw.linear.y
            cov = rotate_covariance(cov, c, s)
        out = TwistWithCovarianceStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = msg.child_frame_id or "chassis"
        out.twist.twist.linear.x, out.twist.twist.linear.y = vx, vy
        out.twist.twist.linear.z = tw.linear.z
        out.twist.twist.angular.x = tw.angular.x
        out.twist.twist.angular.y = tw.angular.y
        out.twist.twist.angular.z = tw.angular.z
        out.twist.covariance = cov
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = InsTwistRelay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
