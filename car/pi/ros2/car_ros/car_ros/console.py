"""Keyboard for the car, in the window where ./ros2/car.sh task1 (or task2) runs:
type start, stop or quit, as in lane_follow.py.

It publishes each word on /controller/command at once (one node that stays running,
so stop acts immediately), and a heartbeat on /controller/console twice a second.
The controller stops the car if the heartbeat goes quiet: when this window is
closed, the SSH connection drops or quit is typed.
"""
import select
import sys
import threading

import rclpy
from std_msgs.msg import Empty, String


def main():
    rclpy.init()
    node = rclpy.create_node("console")
    commands = node.create_publisher(String, "controller/command", 10)
    heartbeat = node.create_publisher(Empty, "controller/console", 10)
    node.create_timer(0.5, lambda: heartbeat.publish(Empty()))
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    print("Type start, stop or quit", flush=True)
    try:
        while True:
            readable, _, _ = select.select([sys.stdin], [], [], 0.5)
            if not readable:
                continue
            line = sys.stdin.readline()
            word = line.strip().lower()
            if not line or word == "quit":          # Window closed (end of input) or quit
                commands.publish(String(data="stop"))
                break
            if word in ("start", "stop"):
                commands.publish(String(data=word))
            elif word:
                print("Type start, stop or quit", flush=True)
    except (KeyboardInterrupt, OSError):
        commands.publish(String(data="stop"))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
