from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch_ros.actions import Node

from vehicle_config.launch_utils import VehicleParams, vehicle_arg


def generate_launch_description():
    return LaunchDescription(
        [
            vehicle_arg(),
            Node(
                package="steering_actuator",
                executable="steering_actuator_node",
                parameters=[
                    get_package_share_path("steering_actuator") / "config" / "steering.yaml",
                    VehicleParams("steering_actuator_node"),
                ],
            ),
        ]
    )
