"""Everything on the ROS 2 side of the real drone (runs on the Raspberry Pi).

    ros2 launch safe_landing real.launch.py

Starts MAVROS on the serial link to the ArduPilot flight controller (with
the distance_sensor plugin forwarding the rangefinder), the Pi camera
(camera_ros), range_driver (DYP-A01 ultrasonic rangefinder), the landing
node and a rosbag recording. The landing node waits until the pilot switches
to GUIDED; switching out of GUIDED takes control back at any moment.

The camera image goes to the node as it comes from camera_ros, without
undistortion. The wide lens bends lines near the edges, so set
camera_hfov_deg from a calibration and add undistortion before trusting
LOOK near the image edges.

Bench test without flying: the same launch with the propellers off. The
node stays in WAIT_OFFBOARD, and every topic can be checked (see README).
"""
import os
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    share = get_package_share_directory("safe_landing")
    mavros_share = os.path.join(get_package_share_directory("mavros"), "launch")
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    params = [os.path.join(share, "config", "params.yaml"),
              os.path.join(share, "config", "params_real.yaml")]
    log_dir = os.path.join(os.path.expanduser(arg("log_dir")), "real")
    os.makedirs(log_dir, exist_ok=True)

    actions = [
        Node(package="mavros", executable="mavros_node", namespace="mavros", output="screen",
             parameters=[os.path.join(mavros_share, "apm_pluginlists.yaml"),
                         os.path.join(mavros_share, "apm_config.yaml"),
                         os.path.join(share, "config", "mavros_dyp.yaml"),
                         {"fcu_url": arg("fcu_url")}]),
        Node(package="camera_ros", executable="camera_node", name="camera",
             parameters=[{"width": int(arg("camera_width")), "height": int(arg("camera_height")),
                          "format": "RGB888"}],
             output="screen"),
        Node(package="safe_landing", executable="range_driver", name="range_driver",
             parameters=params, output="screen"),
        Node(package="safe_landing", executable="landing_node", name="safe_landing",
             parameters=params + [{"world": "real", "log_dir": log_dir}],
             remappings=[("/landing/camera/image", "/camera/image_raw")],
             output="screen"),
    ]
    if arg("record").lower() == "true":
        topics = ["/mavros/state", "/mavros/extended_state", "/mavros/local_position/pose",
                  "/mavros/setpoint_position/local", "/landing/status",
                  "/landing/range_down/scan", "/mavros/distance_sensor/rangefinder_sub",
                  "/landing/debug/look", "/landing/debug/feel_points"]
        # Camera frames are big, but they are the training data for plan B,
        # so they can be switched on for data-collection flights.
        if arg("record_camera").lower() == "true":
            topics.append("/camera/image_raw")
        bag = os.path.join(log_dir, "bag_" + time.strftime("%Y%m%d_%H%M%S"))
        actions.append(ExecuteProcess(cmd=["ros2", "bag", "record", "-o", bag, *topics],
                                      output="log"))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("fcu_url", default_value="/dev/ttyAMA0:921600"),
        DeclareLaunchArgument("camera_width", default_value="1280"),   # = camera_width in params.yaml
        DeclareLaunchArgument("camera_height", default_value="720"),
        DeclareLaunchArgument("log_dir", default_value="~/landing_logs"),
        DeclareLaunchArgument("record", default_value="true"),
        DeclareLaunchArgument("record_camera", default_value="false"),
        OpaqueFunction(function=setup),
    ])
