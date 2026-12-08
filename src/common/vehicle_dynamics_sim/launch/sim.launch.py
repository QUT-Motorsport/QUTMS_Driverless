"""ros2 launch vehicle_dynamics_sim sim.launch.py track:=small_track"""

import os
from pathlib import Path

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from vehicle_config.launch_utils import vehicle_arg, vehicle_name


def track_path(name):
    if name.lower() in ("", "none"):
        return ""
    if os.path.isfile(name):
        return name
    dirs = []
    try:
        dirs.append(Path(get_package_share_directory("qutms_sim")) / "worlds")
    except PackageNotFoundError:
        pass
    dirs.append(Path(os.path.realpath(__file__)).parents[3] / "QUTMS_AV_Sim" / "qutms_sim" / "worlds")
    for d in dirs:
        p = d / (name if name.endswith(".csv") else name + ".csv")
        if p.is_file():
            return str(p)
    raise RuntimeError(f"track {name} not found in {[str(d) for d in dirs]}")


def nodes(context):
    get = lambda k: LaunchConfiguration(k).perform(context)  # noqa: E731
    vehicle = vehicle_name(context)
    sim = Node(
        package="vehicle_dynamics_sim",
        executable="sim_node",
        output="screen",
        parameters=[
            {
                "vehicle": vehicle,
                "tyre_dir": get("tyre_dir"),
                "track_file": track_path(get("track")),
                "target_speed": float(get("target_speed")),
                "real_time_factor": float(get("real_time_factor")),
            }
        ],
    )
    car = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("vehicle_urdf"), "launch", "robot_description.launch.py")
        ),
        launch_arguments={"vehicle": vehicle, "base_frame": "body", "display_wheels": "false"}.items(),
    )
    return [sim, car]


def generate_launch_description():
    return LaunchDescription(
        [
            vehicle_arg(),
            DeclareLaunchArgument("track", default_value="small_track", description="track csv, a qutms_sim world, or none"),
            DeclareLaunchArgument("tyre_dir", default_value=os.environ.get("QUTMS_TYRE_DIR", "")),
            DeclareLaunchArgument("target_speed", default_value="12.0", description="m/s on the straights"),
            DeclareLaunchArgument("real_time_factor", default_value="1.0"),
            DeclareLaunchArgument("foxglove", default_value="true"),
            OpaqueFunction(function=nodes),
            Node(
                package="foxglove_bridge",
                executable="foxglove_bridge",
                condition=IfCondition(LaunchConfiguration("foxglove")),
                parameters=[{"port": 8765, "address": "0.0.0.0"}],
            ),
        ]
    )
