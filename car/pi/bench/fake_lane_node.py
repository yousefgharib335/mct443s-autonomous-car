"""Bench test only: publishes /lane/measurement like the lane detection node would see
the simulated car of course_sim.py (reads its pose.txt), for testing the ROS nodes."""
import math, os, random
import rclpy
from std_msgs.msg import Float32MultiArray
S = os.path.dirname(os.path.abspath(__file__))
CAMERA_AHEAD, VIEW, HALF_FOV, TAPES, END_X = 0.17, 0.30, math.radians(28), [-0.20, 0.20, 0.60], 10.0
rclpy.init(); node = rclpy.create_node("fake_lane"); pub = node.create_publisher(Float32MultiArray, "lane/measurement", 10)
locked = [None]
def tick():
    try:
        x, y, yaw = map(float, open(os.path.join(S, "pose.txt")).read().split())
    except (OSError, ValueError):
        return
    cx, cy = x + CAMERA_AHEAD * math.cos(yaw), y + CAMERA_AHEAD * math.sin(yaw)
    def visible(t):
        return sum(abs(math.atan2(t - cy, f) - yaw) < HALF_FOV and cx + f < END_X for f in (0.35, 0.5, 0.65, 0.75)) >= 2
    vy = cy + VIEW * math.sin(yaw)
    lanes = [0.0, 0.40]
    options = [i for i in range(2) if visible(TAPES[i]) and visible(TAPES[i + 1])]
    if locked[0] not in options:
        locked[0] = min(options, key=lambda i: abs(lanes[i] - vy)) if options and min(abs(lanes[i] - vy) for i in options) < 0.30 else None
    m = Float32MultiArray()
    reach = min(0.80, END_X - cx)
    if locked[0] is not None and abs(yaw) < math.radians(31) and reach > 0.25:
        m.data = [vy - lanes[locked[0]] + random.gauss(0, 0.005), yaw + random.gauss(0, math.radians(1)), reach, 2.0]
    pub.publish(m)
node.create_timer(0.09, tick)
rclpy.spin(node)
