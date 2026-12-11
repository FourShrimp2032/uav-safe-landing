"""Simulation only: turns the Gazebo ray grid into one ultrasonic reading.

Gazebo has no ultrasonic sensor, so model.sdf gives the drone a small
gpu_lidar that casts a grid of rays over the DYP-A01's cone. Its point cloud
comes over the bridge; this node keeps the rays inside the cone and
publishes the nearest hit (geometry.nearest_echo), like the real sensor's
first echo, as a one-range LaserScan on /landing/range_down/scan. That is
the same message range_driver publishes on the real drone.

(A LaserScan straight from the bridge would not do: ros_gz_bridge copies
only the middle row of a multi-row scan.)
"""
from __future__ import annotations

import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2

from .geometry import nearest_echo


class SonarSim(Node):
    def __init__(self):
        super().__init__("sonar_sim")
        d = self.declare_parameter
        self.half_angle = math.radians(d("cone_deg", 40.0).value / 2)
        self.range_min = d("range_min", 0.28).value
        self.range_max = d("range_max", 7.5).value
        self.pub = self.create_publisher(LaserScan, "/landing/range_down/scan",
                                         qos_profile_sensor_data)
        self.create_subscription(PointCloud2, "/landing/sonar/points", self.on_points,
                                 qos_profile_sensor_data)

    def on_points(self, msg: PointCloud2) -> None:
        pts = point_cloud2.read_points_numpy(msg, field_names=("x", "y", "z"))
        r = nearest_echo(np.asarray(pts, float), self.half_angle, self.range_min, self.range_max)
        out = LaserScan()
        out.header = msg.header
        out.header.frame_id = "range_down"
        out.range_min, out.range_max = float(self.range_min), float(self.range_max)
        out.ranges = [float(r)]
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = SonarSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
