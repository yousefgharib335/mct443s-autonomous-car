#!/usr/bin/env python3
"""ROS 2 node that links the Pi to the ESP32 (pi_link.ino) over USB serial.

/cmd_vel  ->  "V <ticks/s> <deg/s>" lines to the ESP
"T,..." lines from the ESP  ->  /imu/data, /wheel/counts, /wheel/speeds, /wheel/pwm
"""
import math

import rclpy
import serial
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32MultiArray, Int32MultiArray

BAUD = 115200


def make_command(linear_x, angular_z, ticks_per_meter):
    """Turn m/s and rad/s into one command line for the ESP."""
    if not (math.isfinite(linear_x) and math.isfinite(angular_z)) or linear_x <= 0:
        return "V 0 0\n"  # The car only drives forward
    return f"V {linear_x * ticks_per_meter:.0f} {math.degrees(angular_z):.1f}\n"


def parse_telemetry(line):
    """Return the telemetry values as a dict, or None if the line is damaged."""
    parts = line.split(",")
    if len(parts) != 10 or parts[0] != "T":
        return None
    try:
        values = [float(p) for p in parts[1:]]
    except ValueError:
        return None
    if not all(math.isfinite(v) for v in values):
        return None
    return {
        "counts": [int(values[1]), int(values[2])],
        "speeds": [values[3], values[4]],
        "yaw": math.radians(values[5]),
        "yaw_rate": math.radians(values[6]),
        "pwm": [int(values[7]), int(values[8])],
    }


class EspLinkNode(Node):
    def __init__(self):
        super().__init__("esp_link")
        self.port_name = self.declare_parameter("port", "/dev/ttyUSB0").value
        # Encoder ticks when the car moves 1 m. MEASURE THIS, 1000 is a placeholder.
        self.ticks_per_meter = self.declare_parameter("ticks_per_meter", 1000.0).value
        # Stop if /cmd_vel is silent for this long
        self.cmd_timeout = self.declare_parameter("cmd_timeout", 0.5).value
        if self.ticks_per_meter <= 0:
            raise ValueError("ticks_per_meter must be positive")

        self.port = None
        self.buffer = b""
        self.command = "V 0 0\n"
        self.last_cmd = None
        self.last_telemetry = None

        self.imu_pub = self.create_publisher(Imu, "/imu/data", 10)
        self.counts_pub = self.create_publisher(Int32MultiArray, "/wheel/counts", 10)
        self.speeds_pub = self.create_publisher(Float32MultiArray, "/wheel/speeds", 10)
        self.pwm_pub = self.create_publisher(Int32MultiArray, "/wheel/pwm", 10)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd_vel, 10)

        self.create_timer(0.01, self.read_port)
        self.create_timer(0.05, self.send_command)
        self.create_timer(1.0, self.check_link)
        self.check_link()

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    # ---------- Pi to ESP ----------

    def on_cmd_vel(self, msg):
        self.command = make_command(msg.linear.x, msg.angular.z, self.ticks_per_meter)
        self.last_cmd = self.now()

    def send_command(self):
        """Repeat the latest command 20 times a second, or stop if it is old."""
        if self.last_cmd is None or self.now() - self.last_cmd > self.cmd_timeout:
            self.command = "V 0 0\n"
        if self.port is not None:
            try:
                self.port.write(self.command.encode())
            except serial.SerialException as exc:
                self.close_port(exc)

    # ---------- ESP to Pi ----------

    def read_port(self):
        if self.port is None:
            return
        try:
            self.buffer += self.port.read(self.port.in_waiting)
        except (serial.SerialException, OSError) as exc:
            self.close_port(exc)
            return
        while b"\n" in self.buffer:
            raw, self.buffer = self.buffer.split(b"\n", 1)
            self.handle_line(raw.decode("ascii", errors="ignore").strip())

    def handle_line(self, line):
        data = parse_telemetry(line)
        if data is None:
            if line and not line.startswith("T,"):
                self.get_logger().info(f"ESP: {line}")
            return
        if self.last_telemetry is None:
            self.get_logger().info("ESP is ready and sending data")
        self.last_telemetry = self.now()

        imu = Imu()
        imu.header.stamp = self.get_clock().now().to_msg()
        imu.header.frame_id = "imu_link"
        imu.orientation.z = math.sin(data["yaw"] / 2)  # Yaw as a quaternion
        imu.orientation.w = math.cos(data["yaw"] / 2)
        imu.angular_velocity.z = data["yaw_rate"]
        # Roll, pitch and their rates are not measured, so mark them as unknown
        imu.orientation_covariance = [1e6, 0.0, 0.0, 0.0, 1e6, 0.0, 0.0, 0.0, 0.01]
        imu.angular_velocity_covariance = [1e6, 0.0, 0.0, 0.0, 1e6, 0.0, 0.0, 0.0, 0.001]
        imu.linear_acceleration_covariance[0] = -1.0  # Not sent
        self.imu_pub.publish(imu)

        self.counts_pub.publish(Int32MultiArray(data=data["counts"]))
        self.speeds_pub.publish(Float32MultiArray(data=data["speeds"]))
        self.pwm_pub.publish(Int32MultiArray(data=data["pwm"]))

    # ---------- Connection ----------

    def check_link(self):
        """Open the port, and open it again if the cable was unplugged."""
        if self.port is None:
            try:
                self.port = serial.Serial(self.port_name, BAUD, timeout=0, write_timeout=0.2)
                self.buffer = b""
                self.get_logger().info(
                    f"Opened {self.port_name}. The ESP may restart: keep the car still for 10 s")
            except (serial.SerialException, OSError) as exc:
                self.get_logger().warning(f"Cannot open the ESP port: {exc}",
                                          throttle_duration_sec=5.0)
        elif self.last_telemetry is not None and self.now() - self.last_telemetry > 1.0:
            self.last_telemetry = None
            self.get_logger().warning("The ESP stopped sending data")

    def close_port(self, reason):
        self.get_logger().error(f"Lost the ESP: {reason}")
        try:
            self.port.close()
        except (serial.SerialException, OSError):
            pass
        self.port = None
        self.last_telemetry = None

    def stop(self):
        """Tell the ESP to stop before the node closes."""
        if self.port is not None:
            try:
                self.port.write(b"V 0 0\n")
                self.port.flush()
                self.port.close()
            except (serial.SerialException, OSError):
                pass


def main():
    rclpy.init()
    node = EspLinkNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
