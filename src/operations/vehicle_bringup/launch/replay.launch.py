"""run the car stack on a bag instead of the sensors

    ros2 launch vehicle_bringup replay.launch.py bag:=bags/trackdrive-2026-01-16-02-15-04_0.mcap
    ros2 launch vehicle_bringup replay.launch.py bag:=<bag> topics:="/velodyne_points /imu/odometry"
"""

import datetime
import os
import re

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter
import rosbag2_py

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "..", "..", ".."))
ANALYTICS = os.path.join(REPO, "tools", "analytics")

# big clouds and costmap layers, left out of replay recordings
RECORD_EXCLUDE = ".*(velodyne_points|velodyne_packets|ground_plane|lidar/objects|voxel_grid|voxel_layer|costmap_raw).*"
# also left out of /recorded, replaying them slows the live stack down
RECORDED_EXCLUDE = re.compile(RECORD_EXCLUDE[:-3] + "|occupancy_grid|markers|graph_visualisation|costmap).*")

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
        recorded = [t for t in recorded if t not in topics and not RECORDED_EXCLUDE.match(t)]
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
    actions = [ExecuteProcess(cmd=cmd, output="screen")]
    if LaunchConfiguration("record").perform(context).lower() == "true":
        stem = os.path.splitext(os.path.basename(bag.rstrip("/")))[0]
        out = os.path.join("bags", f"replay-{stem}-{datetime.datetime.now():%Y-%m-%d-%H-%M-%S}")
        record = [
            "ros2",
            "bag",
            "record",
            "-a",
            "--use-sim-time",
            "-s",
            "mcap",
            "-o",
            out,
            "--exclude-regex",
            RECORD_EXCLUDE,
        ]
        actions.append(ExecuteProcess(cmd=record, output="screen"))
    # let perception start first
    return [TimerAction(period=float(LaunchConfiguration("play_delay").perform(context)), actions=actions)]


def analytics_nodes(context, *args, **kwargs):
    """landmark slam next to slam_toolbox, and the bag's traced position vs the live ones"""
    if LaunchConfiguration("analytics").perform(context).lower() != "true":
        return []
    sim = ["--ros-args", "-p", "use_sim_time:=true"]
    python = LaunchConfiguration("analytics_python").perform(context)
    backend = LaunchConfiguration("landmark_backend").perform(context)
    return [
        ExecuteProcess(
            cmd=[python, os.path.join(ANALYTICS, "landmark_slam_node.py"), *sim, "-p", f"backend:={backend}"],
            output="screen",
        ),
        ExecuteProcess(cmd=["python3", os.path.join(ANALYTICS, "compare_paths_node.py"), *sim], output="screen"),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("bag", description="bag to play"),
            DeclareLaunchArgument("topics", default_value=DEFAULT_TOPICS, description="topics to play from the bag"),
            DeclareLaunchArgument("recorded", default_value="true", description="play other topics under /recorded"),
            DeclareLaunchArgument("rate", default_value="1.0", description="playback rate"),
            DeclareLaunchArgument("start_offset", default_value="0.0", description="start time in the bag"),
            DeclareLaunchArgument("play_delay", default_value="1.0", description="delay before playing"),
            DeclareLaunchArgument(
                "stack_delay", default_value="4.0", description="delay before the mission stack starts"
            ),
            DeclareLaunchArgument("record", default_value="false", description="record the replay to bags/replay-*"),
            DeclareLaunchArgument(
                "analytics", default_value="false", description="run landmark slam and path comparison"
            ),
            DeclareLaunchArgument(
                "landmark_backend", default_value="ekf", choices=["ekf", "gtsam"], description="landmark estimator"
            ),
            DeclareLaunchArgument(
                "analytics_python", default_value="python3", description="Python environment for landmark SLAM"
            ),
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
            # mission starts once data is flowing, like on the car
            TimerAction(
                period=LaunchConfiguration("stack_delay"),
                actions=[
                    include(
                        "vehicle_bringup", "mission_launch", "trackdrive.launch.py", args=[("use_sim_time", "true")]
                    ),
                    # sends paths to nav2
                    Node(
                        package="vehicle_bringup",
                        executable="trackdrive_handler_node",
                        parameters=[{"debug": True}],
                        output="both",
                    ),
                ],
            ),
            # the handler waits for bag/start, recording is done separately
            Node(package="vehicle_bringup", executable="bag_service_stub_node"),
            OpaqueFunction(function=bag_play),
            OpaqueFunction(function=analytics_nodes),
        ]
    )
