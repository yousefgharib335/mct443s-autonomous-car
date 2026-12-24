"""Robot driver node: the link to the ESP32 over USB serial (task2_ultrasonic.ino or
lane_follow_v2.ino, unchanged).

/cmd_vel  ->  "V <ticks/s> <deg/s>" every 50 ms to the ESP
"T,..."   ->  /wheel/ticks and /imu/data
"U,..."   ->  /ultrasonic/range

Safety: if /cmd_vel goes quiet for CMD_TIMEOUT the driver sends a stop, and the ESP
itself stops 0.3 s after the last command (if this node or the Pi dies).
"""
import math
import signal
import os
import termios
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState, Range

from car_ros.common import MAX_SPEED, TICKS_PER_M

CMD_TIMEOUT = 0.25   # s without /cmd_vel: stop
SEND_PERIOD = 0.05


def make_command(linear_x, angular_z):
    """m/s and rad/s to one ESP command line. The car only drives forward."""
    if not (math.isfinite(linear_x) and math.isfinite(angular_z)) or linear_x <= 0:
        return "V 0 0\n"
    speed = min(linear_x * TICKS_PER_M, MAX_SPEED)
    return f"V {speed:.0f} {math.degrees(angular_z):.1f}\n"


class RobotDriver(Node):
    def __init__(self):
        super().__init__("robot_driver")
        self.port_name = self.declare_parameter("port", "/dev/ttyUSB0").value
        self.port = None
        self.buffer = b""
        self.command = "V 0 0\n"
        self.last_cmd = None
        self.ticks_pub = self.create_publisher(JointState, "wheel/ticks", 10)
        self.imu_pub = self.create_publisher(Imu, "imu/data", 10)
        self.range_pub = self.create_publisher(Range, "ultrasonic/range", 10)
        self.create_subscription(Twist, "cmd_vel", self.on_cmd, 10)
        self.create_timer(0.01, self.read_port)
        self.create_timer(SEND_PERIOD, self.send)
        self.open_port()

    def open_port(self):
        try:
            self.port = os.open(self.port_name, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            tty.setraw(self.port)
            settings = termios.tcgetattr(self.port)
            settings[2] |= termios.CLOCAL | termios.CREAD
            settings[4] = settings[5] = termios.B115200
            termios.tcsetattr(self.port, termios.TCSANOW, settings)
            self.get_logger().info(f"ESP on {self.port_name}")
        except OSError as error:
            self.port = None
            self.get_logger().error(f"Cannot open {self.port_name}: {error}")

    def on_cmd(self, message):
        self.command = make_command(message.linear.x, message.angular.z)
        self.last_cmd = self.get_clock().now()

    def send(self):
        if self.port is None:
            self.open_port()
            return
        quiet = self.last_cmd is None or \
            (self.get_clock().now() - self.last_cmd).nanoseconds * 1e-9 > CMD_TIMEOUT
        line = "V 0 0\n" if quiet else self.command
        try:
            os.write(self.port, line.encode())
        except OSError as error:
            self.get_logger().error(f"Lost the ESP: {error}")
            self.close()

    def read_port(self):
        if self.port is None:
            return
        try:
            data = os.read(self.port, 4096)
        except BlockingIOError:
            return
        except OSError as error:
            self.get_logger().error(f"Lost the ESP: {error}")
            self.close()
            return
        self.buffer += data
        *lines, self.buffer = self.buffer.split(b"\n")
        for raw in lines:
            text = raw.decode("ascii", errors="ignore").strip()
            try:
                self.handle_line(text)
            except ValueError:
                pass                      # A damaged line

    def handle_line(self, text):
        fields = text.split(",")
        stamp = self.get_clock().now().to_msg()
        if fields[0] == "T" and len(fields) == 10:
            ticks = JointState()
            ticks.header.stamp = stamp
            ticks.name = ["left", "right"]
            ticks.position = [float(fields[2]), float(fields[3])]
            ticks.velocity = [float(fields[4]), float(fields[5])]
            ticks.effort = [float(fields[8]), float(fields[9])]      # PWM, for the log
            self.ticks_pub.publish(ticks)
            imu = Imu()
            imu.header.stamp = stamp
            yaw = math.radians(float(fields[6]))
            imu.orientation.z, imu.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            imu.angular_velocity.z = math.radians(float(fields[7]))
            self.imu_pub.publish(imu)
        elif fields[0] == "U" and len(fields) == 3:
            cm = float(fields[2])
            reading = Range()
            reading.header.stamp = stamp
            reading.radiation_type = Range.ULTRASOUND
            reading.field_of_view = math.radians(30)
            reading.min_range, reading.max_range = 0.02, 4.0
            reading.range = cm / 100 if cm > 0 else math.inf
            self.range_pub.publish(reading)
        elif text:
            self.get_logger().info(f"ESP: {text}")

    def close(self):
        if self.port is not None:
            try:
                os.write(self.port, b"V 0 0\nV 0 0\n")
                termios.tcdrain(self.port)
            except (OSError, termios.error):
                pass
            os.close(self.port)
        self.port = None


def leave(*_):
    raise KeyboardInterrupt


def main():
    rclpy.init()
    # A plain kill (SIGTERM) also goes through the finally below, which stops the car
    signal.signal(signal.SIGTERM, leave)
    node = RobotDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()                     # Always send a stop on the way out
        node.destroy_node()
        rclpy.try_shutdown()
