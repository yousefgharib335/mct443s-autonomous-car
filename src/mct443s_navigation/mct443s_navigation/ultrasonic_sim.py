import math
import random

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Range


class UltrasonicSim(Node):
    """Simulation only: turn a fan of rays into one HC-SR04 style distance.

    Like the real sensor, it reports the nearest echo and not its direction.
    The range is infinite when nothing echoes.
    """

    def __init__(self):
        super().__init__('ultrasonic_sim')
        self.noise = self.declare_parameter('noise_stddev', 0.003).value
        self.missed = self.declare_parameter('missed_echo_rate', 0.02).value
        seed = self.declare_parameter('seed', 0).value  # 0 means different on each run.
        if seed:
            random.seed(seed)
        if self.noise < 0.0 or not 0.0 <= self.missed < 1.0:
            raise ValueError('noise_stddev must be nonnegative and missed_echo_rate within [0, 1)')
        self.ranges = self.create_publisher(Range, 'ultrasonic/range', qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'ultrasonic/rays', self.on_rays, qos_profile_sensor_data)

    def on_rays(self, scan):
        echoes = [r for r in scan.ranges if math.isfinite(r) and scan.range_min <= r < scan.range_max]
        message = Range()
        message.header = scan.header
        message.radiation_type = Range.ULTRASOUND
        message.field_of_view = scan.angle_max - scan.angle_min
        message.min_range = scan.range_min
        message.max_range = scan.range_max
        message.range = math.inf
        if echoes and random.random() >= self.missed:
            message.range = max(scan.range_min, min(echoes) + random.gauss(0.0, self.noise))
        self.ranges.publish(message)


def main():
    rclpy.init()
    node = UltrasonicSim()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
