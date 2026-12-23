import math
import random

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .lane_math import quaternion_yaw


class Encoder:
    """One wheel encoder that turns true wheel travel into counted travel."""

    def __init__(self, metres_per_tick, scale, slip):
        self.metres_per_tick = metres_per_tick
        self.scale = scale
        self.slip = slip
        self.travel = 0.0
        self.ticks = 0

    def advance(self, distance):
        """Add true travel in meters and return the travel counted since the last call."""
        # Slip error grows with the square root of distance, so it does not depend on the rate.
        self.travel += distance * self.scale + random.gauss(0.0, self.slip * math.sqrt(abs(distance)))
        if self.metres_per_tick == 0.0:
            counted, self.travel = self.travel, 0.0
            return counted
        previous, self.ticks = self.ticks, math.floor(self.travel / self.metres_per_tick)
        return (self.ticks - previous) * self.metres_per_tick


class EncoderSim(Node):
    """Simulation only: rebuild wheel odometry from two imperfect encoders.

    Gazebo's odometry is exact. This node turns it back into the travel of each
    wheel, counts that in whole encoder ticks with errors, and integrates again.
    """

    def __init__(self):
        super().__init__('encoder_sim')
        radius = self.declare_parameter('wheel_radius', 0.0325).value
        self.track = self.declare_parameter('wheel_separation', 0.2214).value
        ticks = self.declare_parameter('ticks_per_revolution', 374).value  # 0 means no rounding.
        scale = self.declare_parameter('scale_error_stddev', 0.003).value
        slip = self.declare_parameter('slip_stddev', 0.002).value  # Meters after 1 m of travel.
        if radius <= 0.0 or self.track <= 0.0 or min(ticks, scale, slip) < 0:
            raise ValueError('wheel sizes must be positive and encoder errors nonnegative')
        step = 2.0 * math.pi * radius / ticks if ticks else 0.0
        seed = self.declare_parameter('seed', 0).value  # 0 means different on each run.
        if seed:
            random.seed(seed)
        # Each run draws one constant error per wheel, like a slightly wrong wheel radius.
        errors = [random.gauss(0.0, scale) for _ in range(2)]
        self.left, self.right = (Encoder(step, 1.0 + error, slip) for error in errors)
        self.get_logger().info(
            'Encoder scale error: left %+.2f %%, right %+.2f %%' % tuple(100 * e for e in errors))
        self.x = self.y = self.yaw = 0.0
        self.previous = None
        self.odometry = self.create_publisher(Odometry, 'odom', 10)
        self.create_subscription(Odometry, 'odom/exact', self.on_odometry, 10)

    def on_odometry(self, message):
        position = message.pose.pose.position
        q = message.pose.pose.orientation
        yaw = quaternion_yaw(q.x, q.y, q.z, q.w)
        if yaw is None:
            return
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        previous, self.previous = self.previous, (position.x, position.y, yaw, stamp)
        if previous is None:
            return
        turn = math.atan2(math.sin(yaw - previous[2]), math.cos(yaw - previous[2]))
        middle = previous[2] + turn / 2
        forward = ((position.x - previous[0]) * math.cos(middle)
                   + (position.y - previous[1]) * math.sin(middle))
        left = self.left.advance(forward - turn * self.track / 2)
        right = self.right.advance(forward + turn * self.track / 2)

        forward, turn = (left + right) / 2, (right - left) / self.track
        self.x += forward * math.cos(self.yaw + turn / 2)
        self.y += forward * math.sin(self.yaw + turn / 2)
        self.yaw += turn
        result = Odometry()
        result.header = message.header
        result.child_frame_id = message.child_frame_id
        result.pose.pose.position.x = self.x
        result.pose.pose.position.y = self.y
        result.pose.pose.orientation.z = math.sin(self.yaw / 2)
        result.pose.pose.orientation.w = math.cos(self.yaw / 2)
        elapsed = stamp - previous[3]
        if elapsed > 0.0:
            result.twist.twist.linear.x = forward / elapsed
            result.twist.twist.angular.z = turn / elapsed
        self.odometry.publish(result)


def main():
    rclpy.init()
    node = EncoderSim()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
