"""ros2 launch vehicle_dynamics_sim sim.launch.py track:=small_track"""

import math
import os
from pathlib import Path

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro

from vehicle_config.launch_utils import vehicle_arg, vehicle_name, xacro_args


def track_path(name):
    if name.lower() in ("", "none"):
        return ""
    if os.path.isfile(name):
        return name
    dirs = [Path(get_package_share_directory("vehicle_dynamics_sim")) / "tracks"]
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
    lidar = get("lidar").lower() in ("true", "1", "fairy")
    urdf = xacro_args(context)
    floats = lambda s: [float(v) for v in s.split()]  # noqa: E731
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
                "map_false_cones": int(get("map_false_cones")),
                "map_swapped_colours": int(get("map_swapped_colours")),
                "map_outside_clusters": int(get("map_outside_clusters")),
                "map_outside_isolated": int(get("map_outside_isolated")),
                "map_outside_patterns": int(get("map_outside_patterns")),
                "map_decoys": int(get("map_decoys")),
                "map_plausibility": float(get("map_plausibility")),
                "map_seed": int(get("map_seed")),
                "command_delay": float(get("command_delay")),
                "lidar": lidar,
                "ins": lidar,
                "map_frame": "truth" if lidar else "track",
                "self_drive": not lidar,
                "publish_map": not lidar,
                "auto_reset": not lidar,
                "lidar_xyz": floats(urdf.get("lidar_xyz", "-0.3 0 0.85")),
                "lidar_rpy": [
                    a + b
                    for a, b in zip(
                        floats(urdf.get("lidar_rpy", "0 0 0")), [0.0, math.radians(float(get("lidar_pitch"))), 0.0]
                    )
                ],
                "lidar_chassis_height": float(urdf.get("wheel_radius", "0.204")),
                "ins_scenario": get("ins_scenario"),
            }
        ],
    )
    car = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("vehicle_urdf"), "launch", "robot_description.launch.py")
        ),
        launch_arguments={"vehicle": vehicle, "base_frame": "body", "display_wheels": "false"}.items(),
    )
    out = [sim, car]
    if lidar:
        doc = xacro.process_file(
            os.path.join(get_package_share_directory("vehicle_urdf"), "urdf", "qev-3d.urdf.xacro"),
            mappings={**urdf, "base_frame": "body", "display_car": "true", "display_wheels": "false"},
        )
        for tag, attrs in (("link", ["name"]), ("parent", ["link"]), ("child", ["link"])):
            for e in doc.getElementsByTagName(tag):
                for a in attrs:
                    e.setAttribute(a, "shown/" + e.getAttribute(a))
        out.append(
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="shown_state_publisher",
                parameters=[{"robot_description": doc.toxml()}],
                remappings=[("robot_description", "shown/robot_description"), ("joint_states", "shown/joint_states")],
            )
        )
        profile = os.path.join(
            get_package_share_directory("perception_bringup"), "config", "fastdds_large_messages.xml"
        )
        # Fast DDS 2.x ignores FASTDDS_DEFAULT_PROFILES_FILE
        out.insert(0, SetEnvironmentVariable("FASTRTPS_DEFAULT_PROFILES_FILE", profile))
        out.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(get_package_share_directory("perception_bringup"), "launch", "perception.launch.py")
                ),
                launch_arguments={"lidar": "fairy"}.items(),
            )
        )
        out.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(get_package_share_directory("nav_bringup"), "launch", "localisation.launch.py")
                ),
                launch_arguments={"use_sim_time": "false"}.items(),
            )
        )
        out += [
            Node(
                package="slam_gridmap",
                executable="gridmap_to_cone_detection_node",
                output="screen",
                parameters=[os.path.join(get_package_share_directory("slam_gridmap"), "config", "gridmap.yaml")],
            ),
        ]
        out.append(Node(package="slam_gridmap", executable="cone_map_node", output="screen"))
        out.append(Node(package="driverless_common", executable="display", output="screen"))
        out.append(
            Node(
                package="vehicle_dynamics_sim",
                executable="perception_check.py",
                output="screen",
                parameters=[{"track_file": track_path(get("track")), "map_frame": "truth"}],
            )
        )
    return out


def generate_launch_description():
    return LaunchDescription(
        [
            vehicle_arg(),
            DeclareLaunchArgument(
                "track", default_value="small_track", description="track csv, a qutms_sim world, or none"
            ),
            DeclareLaunchArgument("tyre_dir", default_value=os.environ.get("QUTMS_TYRE_DIR", "")),
            DeclareLaunchArgument("target_speed", default_value="12.0", description="m/s on the straights"),
            DeclareLaunchArgument("real_time_factor", default_value="1.0"),
            DeclareLaunchArgument("foxglove", default_value="true"),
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
            DeclareLaunchArgument(
                "command_delay", default_value="0.0", description="s from a command arriving to it acting"
            ),
            DeclareLaunchArgument(
                "ins_scenario",
                default_value="dual_heading",
                description="how the INS behaves: dual_heading, intermittent, no_dual_heading or poor_gnss",
            ),
            DeclareLaunchArgument(
                "lidar_pitch",
                default_value="4.0",
                description="degrees the Fairy is angled down on the roll hoop",
            ),
            DeclareLaunchArgument(
                "lidar",
                default_value="false",
                description="simulate the roll hoop Fairy lidar and run perception on it",
            ),
            OpaqueFunction(function=nodes),
            Node(
                package="foxglove_bridge",
                executable="foxglove_bridge",
                condition=IfCondition(LaunchConfiguration("foxglove")),
                # a slow viewer holds up the lidar if this is reliable
                parameters=[
                    {"port": 8765, "address": "0.0.0.0", "best_effort_qos_topic_whitelist": [".*points.*", "/lidar/.*"]}
                ],
            ),
        ]
    )
