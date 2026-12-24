"""Start or stop the car from a terminal:  ros2 run car_ros command start | stop"""
import sys
import time

import rclpy
from std_msgs.msg import String


def main():
    word = sys.argv[1] if len(sys.argv) > 1 else ""
    if word not in ("start", "stop"):
        sys.exit("Use: ros2 run car_ros command start   or   ros2 run car_ros command stop")
    rclpy.init()
    node = rclpy.create_node("command")
    publisher = node.create_publisher(String, "controller/command", 10)
    # Wait (up to 5 s) until the controller has found this publisher, or the word is lost
    end = time.monotonic() + 5
    while publisher.get_subscription_count() == 0 and time.monotonic() < end:
        time.sleep(0.1)
    if publisher.get_subscription_count() == 0:
        print("The motion controller is not running (start the launch file first)")
    time.sleep(0.3)
    for _ in range(3):
        publisher.publish(String(data=word))
        time.sleep(0.1)
    print(f"Sent {word}")
    node.destroy_node()
    rclpy.try_shutdown()
