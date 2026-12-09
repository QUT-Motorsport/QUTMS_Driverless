from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="mppi_controller",
                executable="mppi_node",
                name="mppi_controller_node",
                parameters=[get_package_share_path("mppi_controller") / "config" / "mppi.yaml"],
                output="both",
            )
        ]
    )
