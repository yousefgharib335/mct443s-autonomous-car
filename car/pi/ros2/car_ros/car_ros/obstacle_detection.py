"""Obstacle detection node: turns the raw ultrasonic readings into a steady distance.

/ultrasonic/range -> /obstacle/ahead (m, inf = nothing in range)
The median of the last 3 readings drops single false echoes. If the ultrasonic goes
quiet, nothing is published, and the controller stops on the stale data.
"""
import math
from collections import deque
from statistics import median

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Range
from std_msgs.msg import Float32


class ObstacleDetection(Node):
    def __init__(self):
        super().__init__("obstacle_detection")
        self.readings = deque(maxlen=3)
        self.publisher = self.create_publisher(Float32, "obstacle/ahead", 10)
        self.create_subscription(Range, "ultrasonic/range", self.on_range, 10)

    def on_range(self, message):
        value = message.range
        self.readings.append(value if math.isfinite(value) and value >= message.min_range else math.inf)
        self.publisher.publish(Float32(data=float(median(self.readings))))


def main():
    rclpy.init()
    node = ObstacleDetection()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
