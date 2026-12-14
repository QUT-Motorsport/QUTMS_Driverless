"""ros2 launch mppi_controller mppi_sim.launch.py track:=small_track"""

import os

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(get_package_share_path("vehicle_dynamics_sim") / "launch" / "sim.launch.py")),
        launch_arguments={
            "track": LaunchConfiguration("track"),
            "tyre_dir": LaunchConfiguration("tyre_dir"),
            "real_time_factor": LaunchConfiguration("real_time_factor"),
            "foxglove": LaunchConfiguration("foxglove"),
            "map_false_cones": LaunchConfiguration("map_false_cones"),
            "map_swapped_colours": LaunchConfiguration("map_swapped_colours"),
            "map_outside_clusters": LaunchConfiguration("map_outside_clusters"),
            "map_outside_isolated": LaunchConfiguration("map_outside_isolated"),
            "map_outside_patterns": LaunchConfiguration("map_outside_patterns"),
            "map_decoys": LaunchConfiguration("map_decoys"),
            "map_plausibility": LaunchConfiguration("map_plausibility"),
            "map_seed": LaunchConfiguration("map_seed"),
            "command_delay": LaunchConfiguration("command_delay"),
            "lidar": LaunchConfiguration("lidar"),
        }.items(),
    )

    def mppi(context):
        lidar = LaunchConfiguration("lidar").perform(context).lower() in ("true", "1", "fairy")
        if lidar:
            inputs = {
                "odometry_topic": "",
                "velocity_odometry_topic": "",
                "velocity_topic": "imu/velocity",
                "path_topic": "",
                "cones_topic": "slam/cone_map",
                "map_frame": "cone_map",
                "cones_latched": False,
                "corridor_rate": 5.0,
                "stop_beyond": 3.0,
            }
        else:
            inputs = {
                "odometry_topic": "vehicle_dynamics/odometry",
                "path_topic": "vehicle_dynamics/centreline",
                "path_latched": True,
                "cones_topic": LaunchConfiguration("cones_topic"),
                "cones_latched": True,
            }
        return [
            Node(
                package="mppi_controller",
                executable="mppi_node",
                name="mppi_controller_node",
                parameters=[
                    get_package_share_path("mppi_controller") / "config" / "mppi.yaml",
                    {
                        "tyre_dir": LaunchConfiguration("tyre_dir"),
                        **inputs,
                        "half_width": LaunchConfiguration("half_width"),
                        "max_speed": LaunchConfiguration("max_speed"),
                        "threads": LaunchConfiguration("threads"),
                        "corridor_centre": LaunchConfiguration("corridor_centre"),
                        "display_rollouts": LaunchConfiguration("display_rollouts"),
                        "display_every": 1,
                    },
                ],
                output="both",
                prefix=LaunchConfiguration("prefix"),
            )
        ]

    return LaunchDescription(
        [
            DeclareLaunchArgument("track", default_value="small_track"),
            DeclareLaunchArgument("tyre_dir", default_value=os.environ.get("QUTMS_TYRE_DIR", "")),
            DeclareLaunchArgument("real_time_factor", default_value="1.0"),
            DeclareLaunchArgument("foxglove", default_value="true"),
            DeclareLaunchArgument(
                "half_width", default_value="1.5", description="m, centreline to the cones, without a corridor"
            ),
            DeclareLaunchArgument(
                "cones_topic",
                default_value="vehicle_dynamics/cones",
                description="cone map for the corridor, empty for none",
            ),
            DeclareLaunchArgument(
                "map_false_cones", default_value="0", description="cones misregistered inside the track"
            ),
            DeclareLaunchArgument("map_swapped_colours", default_value="0", description="cones given the other colour"),
            DeclareLaunchArgument(
                "map_outside_clusters", default_value="0", description="clusters of 4 fake cones outside"
            ),
            DeclareLaunchArgument(
                "map_outside_isolated", default_value="0", description="lone fake cones outside, some hugging the edge"
            ),
            DeclareLaunchArgument(
                "map_outside_patterns",
                default_value="0",
                description="fake cone shapes outside: blobs, arcs, lines, spokes",
            ),
            DeclareLaunchArgument(
                "map_decoys", default_value="0", description="fake cone groups, as believable as map_plausibility"
            ),
            DeclareLaunchArgument(
                "map_plausibility",
                default_value="0.5",
                description="0 scattered far out, 1 lines and lanes along the edge",
            ),
            DeclareLaunchArgument("map_seed", default_value="1"),
            DeclareLaunchArgument("max_speed", default_value="20.0", description="m/s"),
            DeclareLaunchArgument(
                "threads", default_value="0", description="rollout threads, 0 for every core but one"
            ),
            DeclareLaunchArgument("display_rollouts", default_value="120", description="sampled rollouts drawn"),
            DeclareLaunchArgument(
                "corridor_centre", default_value="trace", description="trace from the cones, or path"
            ),
            DeclareLaunchArgument("command_delay", default_value="0.0", description="s, sim actuator delay"),
            DeclareLaunchArgument("lidar", default_value="false", description="simulated Fairy lidar and perception"),
            DeclareLaunchArgument("prefix", default_value="", description="command the controller runs under"),
            sim,
            OpaqueFunction(function=mppi),
        ]
    )
