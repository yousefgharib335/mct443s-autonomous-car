import rclpy
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import PointStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from .lane_math import tape_center


class LaneDetector(Node):
    def __init__(self):
        super().__init__('lane_detector')
        self.threshold = self.declare_parameter('dark_threshold', 70).value
        self.row_start = self.declare_parameter('row_start', 0.65).value
        self.row_end = self.declare_parameter('row_end', 0.90).value
        self.min_width = self.declare_parameter('min_lane_width_fraction', 0.20).value
        self.max_width = self.declare_parameter('max_lane_width_fraction', 0.85).value
        if not 0 <= self.threshold <= 255:
            raise ValueError('dark_threshold must be between 0 and 255')
        if not 0 <= self.row_start < self.row_end <= 1:
            raise ValueError('row_start and row_end must be an increasing fraction of image height')
        if not 0 < self.min_width < self.max_width <= 1:
            raise ValueError('lane width fractions must be increasing and within (0, 1]')

        self.bridge = CvBridge()
        self.center = self.create_publisher(PointStamped, 'lane/center', 1)
        self.create_subscription(Image, 'camera/image_raw', self.on_image, qos_profile_sensor_data)

    def on_image(self, image):
        try:
            gray = self.bridge.imgmsg_to_cv2(image, desired_encoding='mono8')
        except CvBridgeError as error:
            self.get_logger().warning(str(error), throttle_duration_sec=2.0)
            return

        center = tape_center(
            gray, self.threshold, self.row_start, self.row_end, self.min_width, self.max_width,
        )
        if center is None:
            return

        point = PointStamped()
        point.header = image.header
        point.point.x = center
        point.point.y = (self.row_start + self.row_end) / 2.0
        self.center.publish(point)


def main():
    rclpy.init()
    try:
        node = LaneDetector()
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown()
