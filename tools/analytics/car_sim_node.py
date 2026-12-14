#!/usr/bin/env python3
"""stands in for the car so the real stack can drive a recorded track

    python3 tools/analytics/sim_track.py <bag> bags/sims/<name>.npz
    python3 tools/analytics/car_sim_node.py --ros-args -p track:=bags/sims/<name>.npz
"""

from dataclasses import fields
import math
import os
import sys
import time

import numpy as np
from tf2_ros import TransformBroadcaster

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from ackermann_msgs.msg import AckermannDriveStamped
from driverless_msgs.msg import Cone, ConeDetectionStamped
from geometry_msgs.msg import Point, TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from analytics.steering import Actuator, SteeringModel  # noqa: E402

DT = 0.01


def yaw_quat(yaw):
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


class CarSim(Node):
    def __init__(self):
        super().__init__("car_sim_node")
        self.declare_parameter("track", "")
        self.declare_parameter("speed_scale", 1.0)  # multiply the recorded speed
        self.declare_parameter("realtime", 1.0)  # sim seconds per wall second
        self.declare_parameter("map_range", 15.0)  # cones join the map once this close
        self.declare_parameter("jump_rate", 0.0)  # slam jumps per second
        self.declare_parameter("jump_size", 0.3)  # metres per slam jump
        self.declare_parameter("wait_for_command", True)  # stay still until the stack steers
        for f in fields(SteeringModel):
            self.declare_parameter(f"steering.{f.name}", float("nan"))

        d = np.load(self.get_parameter("track").value)
        self.cones = d["cones"]
        self.profile_s, self.profile_v = d["speed_distance"], d["speed"]
        model = SteeringModel(**{k: float(v) for k, v in zip(d["steering_names"], d["steering_values"])})
        for f in fields(SteeringModel):
            v = self.get_parameter(f"steering.{f.name}").value
            if not math.isnan(v):
                setattr(model, f.name, v)
        self.model = model
        self.get_logger().info(f"steering model {model}")

        # car starts at the origin of track and odom
        self.t = float(d["start_time"])
        self.x = self.y = self.yaw = 0.0
        self.travelled = 0.0
        self.command = model.centre
        self.actuator = Actuator(model, start=model.centre)
        self.seen = np.zeros(len(self.cones), bool)
        self.jump = np.zeros(3)
        self.rng = np.random.default_rng(0)
        self.steps = 0
        self.released = not self.get_parameter("wait_for_command").value

        self.clock_pub = self.create_publisher(Clock, "/clock", 10)
        self.odom_pub = self.create_publisher(Odometry, "/imu/odometry", 10)
        self.vel_pub = self.create_publisher(TwistStamped, "/imu/velocity", 10)
        self.truth_pub = self.create_publisher(Odometry, "/sim/truth", 10)
        self.map_pub = self.create_publisher(ConeDetectionStamped, "/slam/cone_detection", 1)
        self.tf_pub = TransformBroadcaster(self)
        self.create_subscription(AckermannDriveStamped, "/control/driving_command", self.command_callback, 10)
        self.create_timer(DT / self.get_parameter("realtime").value, self.step)
        self.get_logger().info("---Car sim initialised---")

    def command_callback(self, msg):
        self.command = msg.drive.steering_angle
        if not self.released:
            self.get_logger().info("first steering command, driving")
        self.released = True

    def stamp(self):
        sec = int(self.t)
        return rclpy.time.Time(seconds=sec, nanoseconds=int((self.t - sec) * 1e9)).to_msg()

    def step(self):
        v = (
            float(np.interp(self.travelled, self.profile_s, self.profile_v, right=0.0))
            * self.get_parameter("speed_scale").value
        )
        if not self.released:
            v = 0.0
        kappa = self.actuator.step(self.t, self.command, DT)
        self.x += v * math.cos(self.yaw) * DT
        self.y += v * math.sin(self.yaw) * DT
        self.yaw += v * kappa * DT
        self.travelled += v * DT
        self.t += DT
        self.steps += 1

        stamp = self.stamp()
        self.clock_pub.publish(Clock(clock=stamp))
        if self.steps % 2 == 0:
            self.publish_odometry(stamp, v, v * kappa)
        if self.steps % 5 == 0:
            self.publish_track_tf(stamp)
        if self.steps % 10 == 0:
            self.publish_map(stamp)

    def publish_odometry(self, stamp, v, wz):
        for pub, frame in ((self.odom_pub, "odom"), (self.truth_pub, "track")):
            o = Odometry()
            o.header.stamp = stamp
            o.header.frame_id = frame
            o.child_frame_id = "chassis"
            o.pose.pose.position.x, o.pose.pose.position.y = self.x, self.y
            q = o.pose.pose.orientation
            q.x, q.y, q.z, q.w = yaw_quat(self.yaw)
            o.twist.twist.linear.x = v
            o.twist.twist.angular.z = wz
            o.pose.covariance[0] = o.pose.covariance[7] = 0.25
            o.pose.covariance[35] = 1e-5
            o.twist.covariance[0] = o.twist.covariance[7] = 0.01
            o.twist.covariance[35] = 1e-4
            pub.publish(o)
        tw = TwistStamped()
        tw.header.stamp = stamp
        tw.header.frame_id = "chassis"
        tw.twist.linear.x = v
        tw.twist.angular.z = wz
        self.vel_pub.publish(tw)

    def publish_track_tf(self, stamp):
        """what slam would publish, perfect unless jumps are turned on"""
        rate = self.get_parameter("jump_rate").value
        if rate > 0 and self.rng.random() < rate * DT * 5:
            size = self.get_parameter("jump_size").value
            angle = self.rng.uniform(0, 2 * math.pi)
            self.jump[:2] = [size * math.cos(angle), size * math.sin(angle)]
        tr = TransformStamped()
        tr.header.stamp = stamp
        tr.header.frame_id = "track"
        tr.child_frame_id = "odom"
        tr.transform.translation.x, tr.transform.translation.y = float(self.jump[0]), float(self.jump[1])
        tr.transform.rotation.w = 1.0
        self.tf_pub.sendTransform(tr)

    def publish_map(self, stamp):
        """cones join the map once the car has been near them, like slam"""
        d = np.hypot(self.cones[:, 0] - self.x, self.cones[:, 1] - self.y)
        self.seen |= d < self.get_parameter("map_range").value
        msg = ConeDetectionStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = "track"
        msg.cones = [Cone(location=Point(x=float(x), y=float(y)), color=Cone.UNKNOWN) for x, y in self.cones[self.seen]]
        self.map_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CarSim()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
