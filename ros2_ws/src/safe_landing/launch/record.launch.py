"""Record the camera and the ultrasonic rangefinder on the Pi into one rosbag (mcap).

    ros2 launch safe_landing record.launch.py                 # camera + rangefinder
    ros2 launch safe_landing record.launch.py with_mavros:=true   # + attitude, pose, state
    ros2 launch safe_landing record.launch.py compress:=true      # zstd: smaller, more CPU

Stop with Ctrl-C: the bag is closed properly. Bags go to ~/landing_bags/<time>/.

Starts:
  camera_ros (OV5647) -> /landing/camera/image (+ /landing/camera/camera_info)
  ultrasonic_node      -> /landing/range_down/range and /landing/range_down/scan
  MAVROS (optional)    -> /mavros/imu/data, /mavros/local_position/pose, /mavros/state
  ros2 bag record      -> all of the above, plus /landing/status if landing_node runs

Raw 640 x 480 frames are about 0.9 MB each, ~11 MB/s at 12 frames/s: about 40 GB an hour.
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
from launch_ros.parameter_descriptions import ParameterValue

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
    cmd += topics
    return [ExecuteProcess(cmd=cmd, output="screen")]


def generate_launch_description():
    home = os.path.expanduser("~")
    # The Pi's camera stack (libcamera for the Pi 5) is built into ~/.local/rpi-camera.
    camera_env = {}
    local_libcamera = os.path.join(home, ".local", "rpi-camera", "lib")
    if os.path.isdir(local_libcamera):
        camera_env["LD_LIBRARY_PATH"] = local_libcamera + (
            ":" + os.environ["LD_LIBRARY_PATH"] if os.environ.get("LD_LIBRARY_PATH") else "")

    return LaunchDescription([
        DeclareLaunchArgument("width", default_value="640"),
        DeclareLaunchArgument("height", default_value="480"),
        DeclareLaunchArgument("port", default_value="/dev/ttyUSB0"),
        DeclareLaunchArgument("out_dir", default_value="~/landing_bags"),
        DeclareLaunchArgument("compress", default_value="false"),
        DeclareLaunchArgument("with_mavros", default_value="false"),
        DeclareLaunchArgument("fcu_url", default_value="/dev/ttyACM0:57600"),
        Node(package="camera_ros", executable="camera_node", name="camera",
             parameters=[{"width": ParameterValue(LaunchConfiguration("width"), value_type=int),
                          "height": ParameterValue(LaunchConfiguration("height"), value_type=int)}],
             remappings=[("/camera/image_raw", "/landing/camera/image"),
                         ("/camera/camera_info", "/landing/camera/camera_info")],
             additional_env=camera_env, output="screen"),
        Node(package="safe_landing", executable="ultrasonic_node", name="ultrasonic",
             parameters=[{"port": LaunchConfiguration("port")}], output="screen"),
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(
                os.path.join(get_package_share_directory("mavros"), "launch", "apm.launch")),
            launch_arguments={"fcu_url": LaunchConfiguration("fcu_url")}.items(),
            condition=IfCondition(LaunchConfiguration("with_mavros"))),
        OpaqueFunction(function=recorder),
    ])
