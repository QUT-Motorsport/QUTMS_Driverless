"""drive the car stack around a recorded track with a simulated car

    python3 tools/analytics/sim_track.py <bag> bags/sims/<name>.npz
    ros2 launch vehicle_bringup sim.launch.py track:=bags/sims/<name>.npz
"""

import datetime
import os

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "..", "..", ".."))
SIM_NODE = os.path.join(REPO, "tools", "analytics", "car_sim_node.py")
RECORD_TOPICS = [
    "/sim/truth",
    "/control/driving_command",
    "/control/nav_cmd_vel",
    "/planning/midline_path",
    "/planning/blue_bounds",
    "/planning/yellow_bounds",
    "/slam/cone_detection",
    "/imu/odometry",
    "/odometry/filtered",
    "/tf",
    "/tf_static",
]


def include(package, *path, args=()):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(get_package_share_path(package).joinpath(*path))),
        launch_arguments=list(args),
    )


def sim(context, *args, **kwargs):
    track = os.path.abspath(LaunchConfiguration("track").perform(context))
    params = ["track:=" + track]
    for name in ("realtime", "speed_scale", "jump_rate", "jump_size"):
        params.append(f"{name}:={LaunchConfiguration(name).perform(context)}")
    for name in ("delay", "rate", "slack", "gain", "centre"):
        value = LaunchConfiguration("steering_" + name).perform(context)
        if value:
            params.append(f"steering.{name}:={value}")
    cmd = ["python3", SIM_NODE, "--ros-args", "-p", "use_sim_time:=false"]
    for p in params:
        cmd += ["-p", p]
    actions = [ExecuteProcess(cmd=cmd, output="screen")]
    if LaunchConfiguration("record").perform(context).lower() == "true":
        stem = os.path.splitext(os.path.basename(track))[0]
        out = os.path.join(
            "bags", "sims", f"{stem}-{LaunchConfiguration('label').perform(context)}-{datetime.datetime.now():%H-%M-%S}"
        )
        actions.append(
            ExecuteProcess(
                cmd=["ros2", "bag", "record", "--use-sim-time", "-s", "mcap", "-o", out, *RECORD_TOPICS],
                output="screen",
            )
        )
    return actions


def generate_launch_description():
    args = [
        DeclareLaunchArgument("track", description="sim track made by sim_track.py"),
        DeclareLaunchArgument("realtime", default_value="1.0", description="sim seconds per wall second"),
        DeclareLaunchArgument("speed_scale", default_value="1.0", description="multiply the recorded speed"),
        DeclareLaunchArgument("jump_rate", default_value="0.0", description="slam jumps per second"),
        DeclareLaunchArgument("jump_size", default_value="0.3", description="metres per slam jump"),
        DeclareLaunchArgument("record", default_value="false", description="record to bags/sims"),
        DeclareLaunchArgument("label", default_value="run", description="name for the recording"),
        DeclareLaunchArgument("stack_delay", default_value="2.0", description="delay before the mission stack starts"),
    ]
    args += [
        DeclareLaunchArgument("steering_" + n, default_value="", description=f"override steering {n}")
        for n in ("delay", "rate", "slack", "gain", "centre")
    ]
    return LaunchDescription(
        args
        + [
            # all nodes use sim time
            SetParameter(name="use_sim_time", value=True),
            include(
                "vehicle_urdf",
                "launch",
                "robot_description.launch.py",
                args=[("urdf_model", "qev-3d.urdf.xacro"), ("base_frame", "base_footprint"), ("display_car", "false")],
            ),
            include("vehicle_bringup", "launch", "displays.launch.py", args=[("use_zenoh_bridge", "false")]),
            Node(package="vehicle_bringup", executable="bag_service_stub_node"),
            OpaqueFunction(function=sim),
            TimerAction(
                period=LaunchConfiguration("stack_delay"),
                actions=[
                    include(
                        "vehicle_bringup", "mission_launch", "trackdrive.launch.py", args=[("use_sim_time", "true")]
                    ),
                    Node(
                        package="vehicle_bringup",
                        executable="trackdrive_handler_node",
                        parameters=[{"debug": True}],
                        output="both",
                    ),
                ],
            ),
        ]
    )
