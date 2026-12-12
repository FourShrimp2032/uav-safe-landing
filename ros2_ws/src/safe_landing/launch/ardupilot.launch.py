"""Everything on the real drone: Raspberry Pi 5 + ArduPilot (Stellar H7 V2).

    ros2 launch safe_landing ardupilot.launch.py

Starts MAVROS, the landing node, the camera (OV5647, 640 x 480), the ultrasonic
rangefinder and fc_failsafe, which makes the flight controller's own failsafes land
(FS_GCS_ENABLE=5, FS_GCS_TIMEOUT, FS_THR_ENABLE=3, FS_OPTIONS bits 2+3). The boot
service (scripts/install_service.sh) runs exactly this.

Losing the ground station or the joystick while armed makes the drone land, and it
keeps landing even if the link comes back (docs/ARDUPILOT_FAILSAFE.md). The pilot
can also switch to GUIDED to start the landing algorithm by hand.

fcu_url: /dev/ttyACM0 is the flight controller's USB port, /dev/ttyUSB0 the CP2102.
with_camera / with_rangefinder / set_fc_failsafe:=false leave those parts out.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def camera_env():
    # The Pi's camera stack (libcamera for the Pi 5) is built into ~/.local/rpi-camera.
    env = {}
    local_libcamera = os.path.join(os.path.expanduser("~"), ".local", "rpi-camera", "lib")
    if os.path.isdir(local_libcamera):
        env["LD_LIBRARY_PATH"] = local_libcamera + (
            ":" + os.environ["LD_LIBRARY_PATH"] if os.environ.get("LD_LIBRARY_PATH") else "")
    return env


def generate_launch_description():
    share = get_package_share_directory("safe_landing")
    return LaunchDescription([
        DeclareLaunchArgument("fcu_url", default_value="/dev/ttyACM0:921600"),
        DeclareLaunchArgument("log_dir", default_value="~/landing_logs"),
        DeclareLaunchArgument("feel_enabled", default_value="false"),
        DeclareLaunchArgument("with_camera", default_value="true"),
        DeclareLaunchArgument("with_rangefinder", default_value="true"),
        DeclareLaunchArgument("rangefinder_port", default_value="/dev/ttyUSB0"),
        DeclareLaunchArgument("set_fc_failsafe", default_value="true"),
        DeclareLaunchArgument("fc_gcs_timeout_s", default_value="40.0"),
        # false: FS_GCS_ENABLE = 0, for a ground station the flight controller cannot hear.
        DeclareLaunchArgument("fc_gcs_failsafe", default_value="true"),
        # Site overrides (ground model, look height, landing radius, close look).
        DeclareLaunchArgument("site_config",
                              default_value=os.path.join(share, "config", "site_bare_indoor.yaml")),
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(
                os.path.join(get_package_share_directory("mavros"), "launch", "apm.launch")),
            launch_arguments={"fcu_url": LaunchConfiguration("fcu_url")}.items()),
        # 640 x 480 must match camera_width / camera_height in the site config.
        Node(package="camera_ros", executable="camera_node", name="camera",
             parameters=[{"width": 640, "height": 480, "format": "BGR888",
                          "FrameDurationLimits": [66667, 66667]}],
             remappings=[("/camera/image_raw", "/landing/camera/image"),
                         ("/camera/camera_info", "/landing/camera/camera_info")],
             additional_env=camera_env(), respawn=True, respawn_delay=3.0,
             condition=IfCondition(LaunchConfiguration("with_camera")), output="screen"),
        Node(package="safe_landing", executable="ultrasonic_node", name="ultrasonic",
             parameters=[{"port": LaunchConfiguration("rangefinder_port")}],
             respawn=True, respawn_delay=3.0,
             condition=IfCondition(LaunchConfiguration("with_rangefinder")), output="screen"),
        Node(package="safe_landing", executable="fc_failsafe_node", name="fc_failsafe",
             parameters=[{"gcs_timeout_s": ParameterValue(LaunchConfiguration("fc_gcs_timeout_s"),
                                                          value_type=float),
                          "gcs_failsafe": ParameterValue(LaunchConfiguration("fc_gcs_failsafe"),
                                                         value_type=bool)}],
             condition=IfCondition(LaunchConfiguration("set_fc_failsafe")), output="screen"),
        Node(package="safe_landing", executable="landing_node", name="safe_landing",
             parameters=[os.path.join(share, "config", "params.yaml"),
                         LaunchConfiguration("site_config"),
                         {"autopilot": "ardupilot", "auto_takeoff": False,
                          "use_mission_point": False, "world": "real",
                          "log_dir": LaunchConfiguration("log_dir"),
                          "feel_enabled": ParameterValue(LaunchConfiguration("feel_enabled"),
                                                        value_type=bool)}],
             respawn=True, respawn_delay=2.0, output="screen"),
    ])
