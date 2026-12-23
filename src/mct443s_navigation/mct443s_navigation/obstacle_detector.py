import math
from statistics import median

import rclpy
from geometry_msgs.msg import Pose, PoseArray
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Range


def scan_clusters(scan):
    """Yield clusters of adjacent, range-consistent returns in the LiDAR frame."""
    cluster = []
    previous_range = None
    for index, distance in enumerate(scan.ranges):
        valid = math.isfinite(distance) and scan.range_min <= distance < scan.range_max
        if not valid or (previous_range is not None and abs(distance - previous_range) > 0.12):
            if len(cluster) >= 3:
                yield cluster
            cluster = []
        if valid:
            angle = scan.angle_min + index * scan.angle_increment
            cluster.append((distance * math.cos(angle), distance * math.sin(angle)))
        previous_range = distance if valid else None
    if len(cluster) >= 3:
        yield cluster


class ObstacleDetector(Node):
    def __init__(self):
        super().__init__('obstacle_detector')
        self.obstacles = self.create_publisher(PoseArray, 'obstacles/detected', 1)
        # Only the sensor in use publishes, either the LiDAR or the ultrasonic.
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Range, 'ultrasonic/range', self.on_range, qos_profile_sensor_data)

    def on_range(self, message):
        result = PoseArray()
        result.header = message.header
        if math.isfinite(message.range) and message.min_range <= message.range < message.max_range:
            # The echo has no direction, so place it straight ahead.
            obstacle = Pose()
            obstacle.position.x = message.range
            obstacle.orientation.w = 1.0
            result.poses.append(obstacle)
        self.obstacles.publish(result)

    def on_scan(self, scan):
        angles = (scan.angle_min, scan.angle_increment)
        if not scan.ranges or not all(map(math.isfinite, angles)) or scan.angle_increment == 0.0:
            return
        result = PoseArray()
        result.header = scan.header
        for cluster in scan_clusters(scan):
            x, y = zip(*cluster)
            obstacle = Pose()
            obstacle.position.x = median(x)
            obstacle.position.y = median(y)
            obstacle.orientation.w = 1.0
            result.poses.append(obstacle)
        # An empty message is a clear scan, distinct from a missing scan.
        self.obstacles.publish(result)


def main():
    rclpy.init()
    node = ObstacleDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
