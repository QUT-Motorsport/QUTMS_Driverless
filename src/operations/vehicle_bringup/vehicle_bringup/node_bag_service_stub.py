import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from driverless_msgs.srv import TriggerBagRecord
from std_srvs.srv import Trigger


class BagServiceStub(Node):
    """answers bag record requests without recording, for bag replay"""

    def __init__(self):
        super().__init__("bag_service_stub")
        self.create_service(TriggerBagRecord, "bag/start", self.start_callback)
        self.create_service(Trigger, "bag/stop", self.stop_callback)
        self.get_logger().info("---Bag service stub initialised, not recording---")

    def start_callback(self, request, response):
        self.get_logger().info(f"Not recording '{request.filename}'")
        response.success = True
        return response

    def stop_callback(self, request, response):
        response.success = True
        return response


def main(args=None):
    rclpy.init(args=args)
    node = BagServiceStub()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()
