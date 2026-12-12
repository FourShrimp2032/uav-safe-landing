"""Record the camera and the ultrasonic rangefinder on the Pi into one rosbag (mcap).

    ros2 launch safe_landing record.launch.py                     # camera + rangefinder
    ros2 launch safe_landing record.launch.py with_mavros:=true   # + attitude, pose, state
    ros2 launch safe_landing record.launch.py fps:=30 compress:=false   # everything, raw

Stop with Ctrl-C: the bag is closed properly. Bags go to ~/landing_bags/<time>/.

Starts:
  camera_ros (OV5647) -> /landing/camera/image (+ /landing/camera/camera_info)
  ultrasonic_node      -> /landing/range_down/range and /landing/range_down/scan
  MAVROS (optional)    -> /mavros/imu/data, /mavros/local_position/pose, /mavros/state
  ros2 bag record      -> all of the above, plus /landing/status if landing_node runs

Size: left to itself camera_ros picks XRGB8888 at 30 frames/s, which measured 1.3 GB in 36 s
(~36 MB/s, a 64 GB card full in ~20 minutes). So by default the camera sends BGR888 (3 bytes a
pixel instead of 4) at 15 frames/s and the bag is zstd-compressed. Check the result with
`ros2 bag info`.
Set the Pi's clock first (it has no internet): the bag uses it for every timestamp.
"""
import os
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CAMERA_TOPICS = ["/landing/camera/image", "/landing/camera/camera_info"]
RANGE_TOPICS = ["/landing/range_down/range", "/landing/range_down/scan"]
MAVROS_TOPICS = ["/mavros/imu/data", "/mavros/local_position/pose", "/mavros/state"]
NODE_TOPICS = ["/landing/status"]


def recorder(context):
    out_dir = os.path.expanduser(LaunchConfiguration("out_dir").perform(context))
    os.makedirs(out_dir, exist_ok=True)
    bag = os.path.join(out_dir, time.strftime("%Y%m%d_%H%M%S"))
    topics = CAMERA_TOPICS + RANGE_TOPICS + NODE_TOPICS
    if LaunchConfiguration("with_mavros").perform(context).lower() == "true":
        topics += MAVROS_TOPICS
    cmd = ["ros2", "bag", "record", "-s", "mcap", "-o", bag]
    if LaunchConfiguration("compress").perform(context).lower() == "true":
        cmd += ["--storage-preset-profile", "zstd_fast"]
    cmd += ["--topics"] + topics
    # The recorder needs a few seconds after Ctrl-C to write its cache; 5 s (the default)
    # was not enough for raw frames.
    return [ExecuteProcess(cmd=cmd, output="screen", sigterm_timeout="30", sigkill_timeout="10")]


def camera(context):
    fps = float(LaunchConfiguration("fps").perform(context))
    frame_us = int(round(1e6 / fps))
    params = {"width": int(LaunchConfiguration("width").perform(context)),
              "height": int(LaunchConfiguration("height").perform(context)),
              "format": LaunchConfiguration("format").perform(context),
              # libcamera control, exposed by camera_ros as a parameter: [min, max] in us.
              "FrameDurationLimits": [frame_us, frame_us]}
    return [Node(package="camera_ros", executable="camera_node", name="camera",
                 parameters=[params],
                 remappings=[("/camera/image_raw", "/landing/camera/image"),
                             ("/camera/camera_info", "/landing/camera/camera_info")],
                 additional_env=camera_env(), output="screen")]


def camera_env():
    # The Pi's camera stack (libcamera for the Pi 5) is built into ~/.local/rpi-camera.
    env = {}
    local_libcamera = os.path.join(os.path.expanduser("~"), ".local", "rpi-camera", "lib")
    if os.path.isdir(local_libcamera):
        env["LD_LIBRARY_PATH"] = local_libcamera + (
            ":" + os.environ["LD_LIBRARY_PATH"] if os.environ.get("LD_LIBRARY_PATH") else "")
    return env


def generate_launch_description():

    return LaunchDescription([
        DeclareLaunchArgument("width", default_value="640"),
        DeclareLaunchArgument("height", default_value="480"),
        DeclareLaunchArgument("port", default_value="/dev/ttyUSB0"),
        DeclareLaunchArgument("out_dir", default_value="~/landing_bags"),
        DeclareLaunchArgument("format", default_value="BGR888"),
        DeclareLaunchArgument("fps", default_value="15"),
        DeclareLaunchArgument("compress", default_value="true"),
        DeclareLaunchArgument("with_mavros", default_value="false"),
        DeclareLaunchArgument("fcu_url", default_value="/dev/ttyACM0:57600"),
        OpaqueFunction(function=camera),
        Node(package="safe_landing", executable="ultrasonic_node", name="ultrasonic",
             parameters=[{"port": LaunchConfiguration("port")}], output="screen"),
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(
                os.path.join(get_package_share_directory("mavros"), "launch", "apm.launch")),
            launch_arguments={"fcu_url": LaunchConfiguration("fcu_url")}.items(),
            condition=IfCondition(LaunchConfiguration("with_mavros"))),
        OpaqueFunction(function=recorder),
    ])
