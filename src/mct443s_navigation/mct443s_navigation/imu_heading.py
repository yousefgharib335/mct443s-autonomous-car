import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


class ImuHeading(Node):
    """Turn a raw gyro into a heading, as needed for an IMU without a magnetometer.

    The car must stand still while the gyro bias is measured. Nothing is
    published until then, so the controllers keep the car stopped.
    """

    def __init__(self):
        super().__init__('imu_heading')
        self.calibration_time = self.declare_parameter('calibration_time', 2.0).value
        self.still_limit = self.declare_parameter('still_limit', 0.03).value
        self.max_gap = self.declare_parameter('max_gap', 0.2).value
        if min(self.calibration_time, self.still_limit, self.max_gap) <= 0.0:
            raise ValueError('imu_heading parameters must be positive')
        self.samples = []
        self.calibration_start = None
        self.bias = None
        self.yaw = 0.0
        self.previous = None
        self.headings = self.create_publisher(Imu, 'imu/data', qos_profile_sensor_data)
        self.create_subscription(Imu, 'imu/raw', self.on_imu, qos_profile_sensor_data)

    def calibrate(self, stamp, rate):
        if self.calibration_start is None:
            self.calibration_start = stamp
        self.samples.append(rate)
        if max(self.samples) - min(self.samples) > self.still_limit:
            self.get_logger().warning('The car moved during gyro calibration. Restarting.')
            self.samples, self.calibration_start = [], None
        elif stamp - self.calibration_start >= self.calibration_time:
            self.bias = sum(self.samples) / len(self.samples)
            self.get_logger().info(f'Gyro bias {self.bias:.4f} rad/s. Heading ready.')

    def on_imu(self, message):
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        rate = message.angular_velocity.z
        if not math.isfinite(rate):
            return
        if self.bias is None:
            self.calibrate(stamp, rate)
            self.previous = (stamp, rate)
            return
        previous_stamp, previous_rate = self.previous
        step = stamp - previous_stamp
        if step <= 0.0:
            return
        self.previous = (stamp, rate)
        if step > self.max_gap:
            self.get_logger().warning(f'No gyro data for {step:.2f} s. Heading may be off.')
        self.yaw += ((rate + previous_rate) / 2.0 - self.bias) * step
        message.angular_velocity.z = rate - self.bias
        message.orientation.x = message.orientation.y = 0.0
        message.orientation.z = math.sin(self.yaw / 2.0)
        message.orientation.w = math.cos(self.yaw / 2.0)
        message.orientation_covariance = [0.0] * 9
        self.headings.publish(message)


def main():
    rclpy.init()
    node = ImuHeading()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
