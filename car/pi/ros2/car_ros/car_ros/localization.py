"""Localization node: the Kalman filter (ekf.py, the same one lane_follow.py uses).

Predict: /wheel/ticks (distance driven) and /imu/data (how much the gyro turned).
Correct: /lane/measurement (lane offset and heading from the camera).
Publishes /pose: x along the course, y left of the RIGHT lane's centre, yaw.

The camera follows the two tapes of whichever lane it sees and does not know which lane
that is. The filter decides: the lane whose centre is nearest to where it expects the
camera to be (/pose/camera_lane: 0 right, 1 left). In Task 1 there is only lane 0.

The filter starts again from the camera each time the controller (re)starts following,
and takes camera readings only while the controller follows or changes lanes.
"""
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float32MultiArray, Int32, String

from car_ros.common import CAMERA_AHEAD, LANE_WIDTH, TICKS_PER_M, Y_MEASURE
from ekf import LaneEkf


def imu_yaw(message):
    q = message.orientation
    return 2 * math.atan2(q.z, q.w)


class Localization(Node):
    def __init__(self):
        super().__init__("localization")
        self.lanes = self.declare_parameter("lanes", 1).value     # 1 for Task 1, 2 for Task 2
        self.ekf = LaneEkf(CAMERA_AHEAD + Y_MEASURE)
        self.yaw = None            # Newest gyro yaw (rad)
        self.wheels = None         # Last (left, right, yaw) used to predict
        self.state = "idle"
        self.pose_pub = self.create_publisher(PoseStamped, "pose", 10)
        self.lane_pub = self.create_publisher(Int32, "pose/camera_lane", 10)
        self.create_subscription(Imu, "imu/data", self.on_imu, 10)
        self.create_subscription(JointState, "wheel/ticks", self.on_ticks, 10)
        self.create_subscription(Float32MultiArray, "lane/measurement", self.on_lane, 10)
        self.create_subscription(String, "controller/state", self.on_state, 10)

    def on_state(self, message):
        if message.data == "follow" and self.state not in ("follow", "change"):
            self.ekf.state = None       # (Re)start from the next camera reading
        self.state = message.data

    def on_imu(self, message):
        self.yaw = imu_yaw(message)

    def on_ticks(self, message):
        if self.yaw is None or len(message.position) != 2:
            return
        counts = (message.position[0], message.position[1], self.yaw)
        if self.wheels is not None and self.ekf.state is not None:
            travel = ((counts[0] - self.wheels[0]) + (counts[1] - self.wheels[1])) / 2
            turn = math.atan2(math.sin(counts[2] - self.wheels[2]), math.cos(counts[2] - self.wheels[2]))
            self.ekf.predict(travel / TICKS_PER_M, turn)
        self.wheels = counts
        self.publish()

    def on_lane(self, message):
        if len(message.data) != 4 or self.state not in ("follow", "change"):
            return
        offset, heading = message.data[0], message.data[1]
        lane = 0
        if self.ekf.state is not None and self.lanes > 1:
            expected = self.ekf.lane_reading()[0]
            lane = min(self.lanes - 1, max(0, round((expected - offset) / LANE_WIDTH)))
        used = self.ekf.correct(offset + lane * LANE_WIDTH, heading)
        self.lane_pub.publish(Int32(data=lane if used else -1))

    def publish(self):
        if self.ekf.state is None:
            return
        x, y, yaw = self.ekf.state
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = "course"
        pose.pose.position.x, pose.pose.position.y = float(x), float(y)
        pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.pose_pub.publish(pose)


def main():
    rclpy.init()
    node = Localization()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
