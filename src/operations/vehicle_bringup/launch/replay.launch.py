"""run the car stack on a bag instead of the sensors

    ros2 launch vehicle_bringup replay.launch.py bag:=bags/trackdrive-2026-01-16-02-15-04_0.mcap
    ros2 launch vehicle_bringup replay.launch.py bag:=<bag> topics:="/velodyne_points /imu/odometry"
"""

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter
import rosbag2_py

# sensor topics from the car
DEFAULT_TOPICS = " ".join(
    [
        "/velodyne_packets",
        "/imu/data",
        "/imu/odometry",
        "/imu/nav_sat_fix",
        "/imu/velocity",
        "/sbg/ekf_euler",
        "/sbg/ekf_nav",
        "/sbg/ekf_quat",
        "/sbg/gps_hdt",
        "/sbg/gps_pos",
        "/sbg/gps_vel",
        "/sbg/imu_data",
        "/sbg/status",
    ]
)


def include(package, *path, args=()):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(get_package_share_path(package).joinpath(*path))),
        launch_arguments=list(args),
    )


def bag_play(context, *args, **kwargs):
    bag = LaunchConfiguration("bag").perform(context)
    topics = LaunchConfiguration("topics").perform(context).replace(",", " ").split()
    remaps = []
    if LaunchConfiguration("recorded").perform(context).lower() == "true":
        storage_id = "mcap" if bag.endswith(".mcap") else ""
        metadata = rosbag2_py.Info().read_metadata(bag, storage_id)
        recorded = [t.topic_metadata.name for t in metadata.topics_with_message_count]
        recorded = [t for t in recorded if t not in topics]
        remaps = [f"{t}:=/recorded{t}" for t in recorded]
        topics += recorded
    cmd = [
        "ros2",
        "bag",
        "play",
        bag,
        "--clock",
        "200",
        "--rate",
        LaunchConfiguration("rate").perform(context),
        "--start-offset",
        LaunchConfiguration("start_offset").perform(context),
        "--topics",
        *topics,
    ]
    if remaps:
        cmd += ["--remap", *remaps]
    # wait for nav2 and slam to start
    return [
        TimerAction(
            period=float(LaunchConfiguration("play_delay").perform(context)),
            actions=[ExecuteProcess(cmd=cmd, output="screen")],
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("bag", description="bag to play"),
            DeclareLaunchArgument(
                "topics", default_value=DEFAULT_TOPICS, description="topics to play from the bag"
            ),
            DeclareLaunchArgument(
                "recorded", default_value="true", description="play other topics under /recorded"
            ),
            DeclareLaunchArgument("rate", default_value="1.0", description="playback rate"),
            DeclareLaunchArgument("start_offset", default_value="0.0", description="start time in the bag"),
            DeclareLaunchArgument("play_delay", default_value="5.0", description="delay before playing"),
            # all nodes use bag time
            SetParameter(name="use_sim_time", value=True),
            # same as system.launch.py without hardware
            include("vehicle_bringup", "launch", "displays.launch.py", args=[("use_zenoh_bridge", "false")]),
            include(
                "vehicle_urdf",
                "launch",
                "robot_description.launch.py",
                args=[("urdf_model", "qev-3d.urdf.xacro"), ("base_frame", "base_footprint"), ("display_car", "false")],
            ),
            include("perception_bringup", "launch", "perception.launch.py"),
            include("vehicle_bringup", "mission_launch", "trackdrive.launch.py"),
            # sends paths to nav2
            Node(
                package="vehicle_bringup",
                executable="trackdrive_handler_node",
                parameters=[{"debug": True, "launch_mission": False}],
                output="both",
            ),
            OpaqueFunction(function=bag_play),
        ]
    )
