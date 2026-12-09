"""adds a covariance to the INS velocity, the EKF needs one"""
import rclpy
from rclpy.node import Node

from geometry_msgs.msg import TwistStamped, TwistWithCovarianceStamped


class VelocityRelay(Node):
    def __init__(self):
        super().__init__("velocity_relay_node")
        # from the SBG's reported accuracy
        self.lin_var = self.declare_parameter("velocity_sigma", 0.03).value ** 2
        self.ang_var = self.declare_parameter("rate_sigma", 0.002).value ** 2
        self.pub = self.create_publisher(TwistWithCovarianceStamped, "imu/velocity_with_covariance", 10)
        self.create_subscription(TwistStamped, "imu/velocity", self.on_velocity, 10)

    def on_velocity(self, msg):
        out = TwistWithCovarianceStamped()
        out.header = msg.header
        out.twist.twist = msg.twist
        for i in (0, 7, 14):
            out.twist.covariance[i] = self.lin_var
        for i in (21, 28, 35):
            out.twist.covariance[i] = self.ang_var
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(VelocityRelay())
    rclpy.shutdown()


if __name__ == "__main__":
    main()
