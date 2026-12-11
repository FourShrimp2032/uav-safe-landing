"""Real drone: DYP-A01 ultrasonic rangefinder on a Raspberry Pi UART.

One sensor, pointing straight down under the centre of the frame. Every
frame it sends goes two ways:

  * /landing/range_down/scan (sensor_msgs/LaserScan), the topic the landing
    node reads; in the simulation sonar_sim publishes the same topic.
    A reading that is not usable (no echo, out of range) goes out as +inf,
    so the node knows the sensor is alive but sees nothing. A sensor that
    stops talking publishes nothing, and the node aborts on that (FR-11).
  * /mavros/distance_sensor/rangefinder_sub (sensor_msgs/Range): MAVROS
    sends it to the flight controller as a DISTANCE_SENSOR message, which
    ArduPilot reads as a MAVLink rangefinder (RNGFND1_TYPE = 10). Only
    usable readings are forwarded; with none for 0.5 s ArduPilot marks the
    rangefinder as having no data and falls back to the barometer.

The forwarding needs the MAVROS distance_sensor plugin set up as a
subscriber (config/mavros_dyp.yaml, loaded by real.launch.py).

The flight controller depends on the Pi for its rangefinder now. If the Pi
stops, ArduPilot still lands, on the barometer alone.
"""
from __future__ import annotations

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Range

from .dyp_a01 import BAUD, MAX_RANGE_M, MIN_RANGE_M, FrameParser, Reading, fcu_range


class SerialDYP:
    def __init__(self, port: str, baud: int):
        import serial  # python3-serial; imported here so tests don't need it
        self.port = serial.Serial(port, baud, timeout=0)
        self.parser = FrameParser()

    def read(self) -> list[Reading]:
        n = self.port.in_waiting
        return self.parser.feed(self.port.read(n)) if n else []


class RangeDriver(Node):
    def __init__(self):
        super().__init__("range_driver")
        d = self.declare_parameter
        self.sensor = SerialDYP(d("port", "/dev/ttyAMA3").value, d("baud", BAUD).value)
        self.frame_id = d("frame_id", "range_down").value
        self.fov = math.radians(d("field_of_view_deg", 40.0).value)
        fcu_topic = d("fcu_topic", "/mavros/distance_sensor/rangefinder_sub").value
        self.scan_pub = self.create_publisher(LaserScan, "/landing/range_down/scan",
                                              qos_profile_sensor_data)
        self.fcu_pub = self.create_publisher(Range, fcu_topic, 10)
        self.count = {"frames": 0, "usable": 0}
        self.bad_frames = 0
        # The sensor sends at most ~10 frames/s; poll faster so none waits long.
        self.create_timer(1.0 / 50.0, self.poll)
        self.create_timer(5.0, self.report)
        self.get_logger().info(f"DYP-A01 -> /landing/range_down/scan and {fcu_topic}")

    def poll(self) -> None:
        # Publish every frame as it comes: a sensor that stops sending must
        # stop the messages too.
        for r in self.sensor.read():
            stamp = self.get_clock().now().to_msg()
            self.scan_pub.publish(self.scan(r.distance_m if r.valid else math.inf, stamp))
            self.count["frames"] += 1
            fwd = fcu_range(r)
            if fwd is not None:
                self.fcu_pub.publish(self.range_msg(fwd, stamp))
                self.count["usable"] += 1

    def scan(self, r: float, stamp) -> LaserScan:
        m = LaserScan()
        m.header.stamp = stamp
        m.header.frame_id = self.frame_id
        m.angle_min = m.angle_max = 0.0
        m.angle_increment = 0.0
        m.range_min, m.range_max = MIN_RANGE_M, MAX_RANGE_M
        m.ranges = [float(r)]
        return m

    def range_msg(self, r: float, stamp) -> Range:
        m = Range()
        m.header.stamp = stamp
        m.header.frame_id = self.frame_id
        m.radiation_type = Range.ULTRASOUND
        m.field_of_view = self.fov
        m.min_range, m.max_range = MIN_RANGE_M, MAX_RANGE_M
        m.range = float(r)
        return m

    def report(self) -> None:
        bad = self.sensor.parser.bad_frames - self.bad_frames
        self.bad_frames = self.sensor.parser.bad_frames
        self.get_logger().info(f"DYP-A01 in the last 5 s: {self.count['frames']} frames, "
                               f"{self.count['usable']} usable, {bad} bad checksums")
        self.count = {"frames": 0, "usable": 0}


def main(args=None):
    rclpy.init(args=args)
    node = RangeDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
