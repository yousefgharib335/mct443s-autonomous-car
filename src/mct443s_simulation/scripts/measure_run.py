#!/usr/bin/env python3
"""Score one simulated run from Gazebo ground truth. Exits 0 on a pass."""
import argparse
import json
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from tf2_msgs.msg import TFMessage

COURSE_LENGTH = 10.0
TAPE_HALF_WIDTH = 0.009
# Bounds in the car frame (x_min, x_max, y_min, y_max), from car.urdf.
# Both tires, and the caster ball.
TIRES = [(-0.0945, -0.0295, y - 0.0145, y + 0.0145) for y in (-0.1107, 0.1107)]
TIRES.append((0.079, 0.095, -0.008, 0.008))
CAR = (-0.126, 0.190, -0.1256, 0.1256)
# Tape y positions that must not be touched, and obstacle (x, y) centers.
OUTER_TAPE = {1: (-0.2, 0.2), 2: (-0.4, 0.4)}
OBSTACLES = {1: (), 2: ((4.0, -0.2), (8.0, 0.2))}
OBSTACLE_HALF_SIZE = (0.095, 0.09)


def corners(bounds, pose):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * a - s * b, y + s * a + c * b)
            for a in bounds[:2] for b in bounds[2:]]


def tape_clearance(pose, tapes):
    """Smallest gap between any tire and an outer tape. Negative means contact."""
    gaps = []
    for tire in TIRES:
        points = corners(tire, pose)
        if max(p[0] for p in points) < 0.0 or min(p[0] for p in points) > COURSE_LENGTH:
            continue
        gaps.append(max(tapes) - TAPE_HALF_WIDTH - max(p[1] for p in points))
        gaps.append(min(p[1] for p in points) - min(tapes) - TAPE_HALF_WIDTH)
    return min(gaps, default=math.inf)


def obstacle_clearance(pose, obstacles):
    """Gap between axis-aligned bounds, so never larger than the true gap."""
    points = corners(CAR, pose)
    xs, ys = zip(*points)
    gaps = []
    for ox, oy in obstacles:
        dx = max(ox - OBSTACLE_HALF_SIZE[0] - max(xs), min(xs) - ox - OBSTACLE_HALF_SIZE[0])
        dy = max(oy - OBSTACLE_HALF_SIZE[1] - max(ys), min(ys) - oy - OBSTACLE_HALF_SIZE[1])
        gaps.append(math.hypot(max(dx, 0), max(dy, 0)) if max(dx, dy) > 0 else max(dx, dy))
    return min(gaps, default=math.inf)


def expected_lanes(x):
    """Task 2 lane centers allowed at x: right, left past 4 m, then right past 8 m."""
    if 3.7 <= x <= 4.3:
        return (0.2,)
    if x < 1.0 or x >= 7.7:
        return (-0.2,)
    return (-0.2, 0.2)


class Recorder(Node):
    def __init__(self):
        super().__init__('measure_run')
        self.poses = []
        self.start = None
        self.moving = False
        self.create_subscription(TFMessage, '/sim/ground_truth', self.on_pose, 50)
        self.create_subscription(Twist, '/cmd_vel', self.on_command, 10)

    def on_command(self, command):
        self.moving = command.linear.x > 0.0
        if self.moving and self.start is None and self.poses:
            self.start = self.poses[-1][0]

    def on_pose(self, message):
        for item in message.transforms:
            p, q = item.transform.translation, item.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
            stamp = item.header.stamp.sec + item.header.stamp.nanosec * 1e-9
            self.poses.append((stamp, p.x, p.y, yaw))

    def stopped_after_finish(self):
        if self.moving or len(self.poses) < 20 or self.poses[-1][1] < COURSE_LENGTH - 0.05:
            return False
        return abs(self.poses[-1][1] - self.poses[-20][1]) < 1e-3


def score(recorder, task):
    poses = [p for p in recorder.poses if recorder.start is not None and p[0] >= recorder.start]
    if not poses:
        return {'task': task, 'passed': False, 'reason': 'the car never received a forward command'}
    finish = next((p[0] for p in poses if p[1] >= COURSE_LENGTH), None)
    tape = min(tape_clearance(p[1:], OUTER_TAPE[task]) for p in poses)
    result = {
        'task': task,
        'finished': finish is not None,
        'time_s': None if finish is None else round(finish - recorder.start, 2),
        'final_x_m': round(poses[-1][1], 3),
        'min_outer_tape_clearance_mm': round(1000 * tape, 1),
        'samples': len(poses),
    }
    passed = finish is not None and recorder.stopped_after_finish() and tape > 0
    if task == 1:
        errors = [p[2] for p in poses if p[1] <= COURSE_LENGTH]
        result['max_lateral_error_mm'] = round(1000 * max(map(abs, errors)), 1)
        result['rms_lateral_error_mm'] = round(
            1000 * math.sqrt(sum(e * e for e in errors) / len(errors)), 1)
    else:
        gap = min(obstacle_clearance(p[1:], OBSTACLES[2]) for p in poses)
        in_lane = all(min(abs(p[2] - y) for y in expected_lanes(p[1])) < 0.1
                      for p in poses if len(expected_lanes(p[1])) == 1)
        result['min_obstacle_clearance_mm'] = round(1000 * gap, 1)
        result['correct_lane_at_obstacles'] = in_lane
        passed = passed and gap > 0 and in_lane
    result['passed'] = passed
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--task', type=int, choices=(1, 2), default=1)
    parser.add_argument('--timeout', type=float, default=240.0, help='wall-clock seconds')
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    rclpy.init()
    recorder = Recorder()
    deadline = time.monotonic() + args.timeout
    try:
        while time.monotonic() < deadline and not recorder.stopped_after_finish():
            rclpy.spin_once(recorder, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    result = score(recorder, args.task)
    print(json.dumps(result, indent=2))
    recorder.destroy_node()
    rclpy.try_shutdown()
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
