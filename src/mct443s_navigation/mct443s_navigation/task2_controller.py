import math
import time
from dataclasses import dataclass

import rclpy
from geometry_msgs.msg import PointStamped, PoseArray, PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import String

from .lane_math import quaternion_yaw


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass
class LaneChange:
    start_x: float
    start_y: float
    target_y: float

    length = 1.45

    def lateral_target(self, x):
        # Quintic interpolation has zero lateral slope and curvature at both ends.
        s = min(1.0, max(0.0, (x - self.start_x) / self.length))
        return self.start_y + (self.target_y - self.start_y) * s**3 * (10 + s * (-15 + 6 * s))


class Task2Controller(Node):
    lane_centers = {'right': -0.2, 'left': 0.2}
    sensor_timeout = 0.45
    course_length = 10.0
    lookahead = 0.22
    # Corrections per camera frame. They cancel gyro drift over several seconds.
    camera_position_gain = 0.025
    camera_heading_gain = 0.075
    max_camera_error = 0.10

    def __init__(self):
        super().__init__('task2_controller')
        self.speed = self.declare_parameter('forward_speed', 0.15).value
        self.y = self.declare_parameter('start_y', -0.2).value
        self.start_yaw = self.declare_parameter('start_yaw', 0.0).value
        # Obstacle sensor position ahead of base_link, and the range that starts a lane change.
        self.sensor_mount_x = self.declare_parameter('sensor_mount_x', 0.1398).value
        self.switch_range = self.declare_parameter('switch_range', 1.10).value
        # Floor half-width in view and distance ahead of base_link, at the detection rows.
        self.view_half_width = self.declare_parameter('view_half_width', 0.36).value
        self.view_distance = self.declare_parameter('view_distance', 0.55).value
        # The tape ends at the finish, so the camera loses it this far before the line.
        self.finish_view = self.declare_parameter('finish_view_distance', 0.85).value
        # Drive this far past the line, to cover odometry error.
        self.finish_margin = self.declare_parameter('finish_margin', 0.08).value
        self.heading_correction = 0.0
        if not 0.0 < self.speed <= 0.25:
            raise ValueError('Task 2 forward_speed must be greater than 0 and at most 0.25 m/s.')
        self.x = 0.0
        self.lane = 'right'
        self.change = None
        self.changes_completed = 0
        self.state = None
        self.finished = False
        self.center = self.obstacles = self.imu = self.previous_odom = None
        self.imu_origin = None
        self.in_lane_obstacle_count = 0
        self.commands = self.create_publisher(Twist, 'cmd_vel', 1)
        self.states = self.create_publisher(String, 'task2/state', 10)
        self.estimates = self.create_publisher(PoseStamped, 'task2/pose', 1)
        self.create_subscription(PointStamped, 'lane/center', self.on_center, 1)
        self.create_subscription(PoseArray, 'obstacles/detected', self.on_obstacles, 1)
        self.create_subscription(Imu, 'imu/data', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, 'odom', self.on_odometry, qos_profile_sensor_data)
        self.create_timer(0.05, self.update, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_center(self, message):
        center = message.point.x
        self.center = (center, time.monotonic()) if -1 <= center <= 1 else None
        if self.center is not None:
            self.correct_from_camera(center)

    def correct_from_camera(self, center):
        """Pull the drifting gyro and odometry estimate toward the lane the camera sees."""
        if self.imu is None or self.change is not None or self.finished:
            return
        yaw, stamp = self.imu
        expected = self.y - self.lane_centers[self.lane] + self.view_distance * math.sin(yaw)
        error = center * self.view_half_width - expected
        error = max(-self.max_camera_error, min(self.max_camera_error, error))
        self.y += self.camera_position_gain * error
        self.heading_correction += self.camera_heading_gain * error
        self.imu = (wrap(yaw + self.camera_heading_gain * error), stamp)

    def on_imu(self, message):
        q = message.orientation
        yaw = quaternion_yaw(q.x, q.y, q.z, q.w)
        if yaw is None or message.orientation_covariance[0] == -1.0:
            self.imu = None
            return
        if self.imu_origin is None:
            self.imu_origin = yaw
        heading = yaw - self.imu_origin + self.start_yaw + self.heading_correction
        self.imu = (wrap(heading), time.monotonic())

    def on_odometry(self, message):
        p = message.pose.pose.position
        q = message.pose.pose.orientation
        wheel_yaw = quaternion_yaw(q.x, q.y, q.z, q.w)
        if wheel_yaw is None or not all(math.isfinite(value) for value in (p.x, p.y)):
            self.previous_odom = None
            return
        previous = self.previous_odom
        self.previous_odom = (p.x, p.y, wheel_yaw, time.monotonic())
        if self.imu is None or previous is None:
            return
        old_x, old_y, old_yaw, _ = previous
        distance = (p.x - old_x) * math.cos(old_yaw) + (p.y - old_y) * math.sin(old_yaw)
        heading = self.imu[0]
        self.x += distance * math.cos(heading)
        self.y += distance * math.sin(heading)
        estimate = PoseStamped()
        estimate.header.stamp = message.header.stamp
        estimate.header.frame_id = 'course'
        estimate.pose.position.x = self.x
        estimate.pose.position.y = self.y
        estimate.pose.orientation.z = math.sin(heading / 2.0)
        estimate.pose.orientation.w = math.cos(heading / 2.0)
        self.estimates.publish(estimate)

    def on_obstacles(self, message):
        positions = [(pose.position.x, pose.position.y) for pose in message.poses]
        self.obstacles = (positions, time.monotonic())
        if self.imu is None or self.change or self.finished:
            self.in_lane_obstacle_count = 0
            return
        yaw = self.imu[0]
        target_y = self.lane_centers[self.lane]
        in_lane = any(
            0.0 < x <= self.switch_range and
            abs(self.y + (x + self.sensor_mount_x) * math.sin(yaw) + y * math.cos(yaw) - target_y) < .15
            for x, y in positions
        )
        self.in_lane_obstacle_count = self.in_lane_obstacle_count + 1 if in_lane else 0

    def set_state(self, state):
        if self.state != state:
            self.state = state
            self.get_logger().info(f'{state} at x={self.x:.2f} m, y={self.y:.2f} m')
        self.states.publish(String(data=state))

    def begin_change(self):
        self.lane = 'left' if self.lane == 'right' else 'right'
        self.change = LaneChange(self.x, self.y, self.lane_centers[self.lane])
        self.in_lane_obstacle_count = 0

    def motion(self):
        command = Twist()
        now = time.monotonic()
        if self.x >= self.course_length + self.finish_margin or self.finished:
            self.finished = True
            self.set_state('finished')
            return command
        if (
            self.imu is None or now - self.imu[1] > self.sensor_timeout
            or self.previous_odom is None or now - self.previous_odom[3] > self.sensor_timeout
            or self.obstacles is None or now - self.obstacles[1] > self.sensor_timeout
        ):
            self.set_state('waiting_for_sensors')
            return command
        if any(0.0 < x < 0.23 and abs(y) < 0.13 for x, y in self.obstacles[0]):
            self.set_state('stopped_for_close_obstacle')
            return command

        yaw = self.imu[0]
        camera_fresh = self.center is not None and now - self.center[1] <= self.sensor_timeout
        if self.change is not None and (
            self.x >= self.change.start_x + self.change.length
            and abs(self.y - self.change.target_y) < 0.045 and abs(yaw) < 0.20
            and camera_fresh
        ):
            self.change = None
            self.changes_completed += 1

        if self.change is None and self.in_lane_obstacle_count >= 2:
            if self.changes_completed >= 2:
                self.set_state('stopped_for_extra_obstacle')
                return command
            if camera_fresh:
                self.begin_change()

        target_y = self.lane_centers[self.lane]
        if self.change is not None:
            self.set_state(f'switching_{self.lane}')
            goal = self.change.lateral_target(self.x + self.lookahead)
        elif camera_fresh:
            self.set_state(f'following_{self.lane}')
            goal = target_y
        elif self.changes_completed == 2 and self.course_length - self.x <= self.finish_view:
            self.set_state('approaching_finish')
            goal = target_y
        else:
            self.set_state('waiting_for_lane')
            return command

        lateral = goal - self.y
        angle = wrap(math.atan2(lateral, self.lookahead) - yaw)
        pursuit = 2.0 * self.speed * math.sin(angle) / math.hypot(self.lookahead, lateral)
        command.linear.x = self.speed
        command.angular.z = max(-0.8, min(0.8, pursuit))
        return command

    def update(self):
        self.commands.publish(self.motion())


def main():
    rclpy.init()
    node = Task2Controller()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
