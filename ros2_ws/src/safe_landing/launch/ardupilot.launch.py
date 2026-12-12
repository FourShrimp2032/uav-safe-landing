"""The landing node on the real drone: Raspberry Pi 5 + ArduPilot (Stellar H7 V2).

    ros2 launch safe_landing ardupilot.launch.py fcu_url:=/dev/ttyACM0:921600

fcu_url is the serial port the flight controller shows up on: /dev/ttyACM0 for its
USB port, /dev/ttyUSB0 for the CP2102 adapter, /dev/ttyAMA0 for the Pi's own UART.
This starts MAVROS and the landing node. The camera and the rangefinder drivers
are separate nodes that publish /landing/camera/image and /landing/range_*/scan.
The pilot flies to the area and switches to GUIDED to hand over (auto_takeoff is
off). Losing the ground station or the joystick does that hand-over by itself and
lands, see docs/ARDUPILOT_FAILSAFE.md.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory("safe_landing")
    return LaunchDescription([
        DeclareLaunchArgument("fcu_url", default_value="/dev/ttyACM0:921600"),
        DeclareLaunchArgument("log_dir", default_value="~/landing_logs"),
        DeclareLaunchArgument("feel_enabled", default_value="false"),
        # Site overrides (ground model, look height, landing radius, close look).
        # Pass site_config:=<another yaml> for a different site.
        DeclareLaunchArgument("site_config",
                              default_value=os.path.join(share, "config", "site_bare_indoor.yaml")),
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(
                os.path.join(get_package_share_directory("mavros"), "launch", "apm.launch")),
            launch_arguments={"fcu_url": LaunchConfiguration("fcu_url")}.items()),
        Node(package="safe_landing", executable="landing_node", name="safe_landing",
             parameters=[os.path.join(share, "config", "params.yaml"),
                         LaunchConfiguration("site_config"),
                         {"autopilot": "ardupilot", "auto_takeoff": False,
                          "use_mission_point": False, "world": "real",
                          "log_dir": LaunchConfiguration("log_dir"),
                          "feel_enabled": ParameterValue(LaunchConfiguration("feel_enabled"),
                                                        value_type=bool)}],
             output="screen"),
    ])
