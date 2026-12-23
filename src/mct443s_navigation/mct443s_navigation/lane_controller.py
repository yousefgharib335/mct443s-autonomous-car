import math
import time

import rclpy
from geometry_msgs.msg import PointStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

from .lane_math import quaternion_yaw, steering


class LaneController(Node):
    period = 0.05

    def __init__(self):
        super().__init__('lane_controller')
        self.speed = self.declare_parameter('forward_speed', 0.15).value
        self.lateral_gain = self.declare_parameter('lateral_gain', 0.9).value
        self.heading_gain = self.declare_parameter('heading_gain', 0.5).value
        self.drift_gain = self.declare_parameter('drift_gain', 0.2).value
        self.max_turn = self.declare_parameter('max_turn_rate', 0.8).value
        self.timeout = self.declare_parameter('sensor_timeout', 0.4).value
        self.course_length = self.declare_parameter('course_length', 0.0).value
        self.finish_distance = self.declare_parameter('finish_heading_distance', 0.0).value
        settings = (
            self.speed, self.lateral_gain, self.heading_gain, self.drift_gain,
            self.max_turn, self.timeout,
            self.course_length, self.finish_distance,
        )
        if not all(math.isfinite(value) and value >= 0.0 for value in settings):
            raise ValueError('controller parameters must be finite and nonnegative')
        if self.timeout == 0.0:
            raise ValueError('sensor_timeout must be positive')

        if self.finish_distance > self.course_length:
            raise ValueError('finish_heading_distance must not exceed course_length')

        self.previous_odom = None
        self.travelled = 0.0
        self.progress = None
        self.finish_yaw = None
        self.finished = False
        self.center = None
        self.heading = None
        self.reference_yaw = None
        self.commands = self.create_publisher(Twist, 'cmd_vel', 1)
        self.create_subscription(PointStamped, 'lane/center', self.on_center, 1)
        self.create_subscription(Imu, 'imu/data', self.on_imu, qos_profile_sensor_data)
        if self.course_length > 0.0:
            self.create_subscription(Odometry, 'odom', self.on_odometry, qos_profile_sensor_data)
        self.create_timer(self.period, self.publish_command, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_center(self, point):
        self.center = (point.point.x, time.monotonic()) if -1 <= point.point.x <= 1 else None

    def on_imu(self, imu):
        q = imu.orientation
        yaw = quaternion_yaw(q.x, q.y, q.z, q.w) if imu.orientation_covariance[0] != -1 else None
        self.heading = (yaw, time.monotonic()) if yaw is not None else None

    def on_odometry(self, odometry):
        position = odometry.pose.pose.position
        q = odometry.pose.pose.orientation
        yaw = quaternion_yaw(q.x, q.y, q.z, q.w)
        if yaw is None or not all(math.isfinite(v) for v in (position.x, position.y)):
            self.progress = None
            return
        # Add up forward travel. The heading from the wheels drifts, so it is only used
        # over one step. The lane is straight, so travel equals progress along it.
        x, y, old_yaw = self.previous_odom or (position.x, position.y, yaw)
        self.previous_odom = (position.x, position.y, yaw)
        self.travelled += (position.x - x) * math.cos(old_yaw) + (position.y - y) * math.sin(old_yaw)
        self.progress = (self.travelled, time.monotonic())

    def course_remaining(self, now):
        if self.course_length == 0.0:
            return math.inf
        if self.progress is None or now - self.progress[1] > self.timeout:
            return 0.0
        remaining = self.course_length - self.progress[0]
        if remaining <= 0.0 and not self.finished:
            self.finished = True
            self.get_logger().info('Course distance reached. Stopping.')
        return remaining

    def publish_command(self):
        command = Twist()
        now = time.monotonic()
        remaining = self.course_remaining(now)
        heading_fresh = self.heading is not None and now - self.heading[1] <= self.timeout
        center_fresh = self.center is not None and now - self.center[1] <= self.timeout
        if not self.finished and remaining > 0.0 and heading_fresh:
            yaw = self.heading[0]
            if center_fresh:
                if self.reference_yaw is None:
                    self.reference_yaw = yaw
                # A steady camera offset means the gyro heading has drifted.
                self.reference_yaw -= self.drift_gain * self.center[0] * self.period
                self.finish_yaw = yaw
                command.linear.x = self.speed
                command.angular.z = steering(
                    self.center[0], yaw, self.reference_yaw, self.lateral_gain,
                    self.heading_gain, self.max_turn,
                )
            elif self.finish_yaw is not None and remaining <= self.finish_distance:
                # The forward camera runs out of tape before the chassis reaches the finish.
                command.linear.x = self.speed
                command.angular.z = steering(
                    0.0, yaw, self.finish_yaw, 0.0, self.heading_gain, self.max_turn,
                )
        self.commands.publish(command)


def main():
    rclpy.init()
    try:
        node = LaneController()
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown()
