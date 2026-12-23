#!/usr/bin/env python3
"""ROS 2 lane detection for Task 1 (one lane) and Task 2 (two lanes).

Run with --ros-args -p calibration_file:=/absolute/path/homography.json
Switch tasks on /lane/task_mode (std_msgs/Int32, 1 or 2).
This node publishes perception only. It does not control motors.
"""
import itertools
import json
import math
from pathlib import Path

import cv2
import numpy as np


def candidates(frame, threshold=100, roi_top=0.37):
    """Find line candidates using the mounted-camera ROI from the Task 2 test."""
    h, w = frame.shape[:2]
    near_y, far_y = int(h * 0.44), int(h * 0.39)
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    blur = cv2.GaussianBlur(gray, (5, 5), 0)
    _, mask = cv2.threshold(blur, threshold, 255, cv2.THRESH_BINARY_INV)
    mask[:int(h * roi_top), :] = 0
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    result = []
    for contour in contours:
        _, _, _, height = cv2.boundingRect(contour)
        area = cv2.contourArea(contour)
        if height < h * 0.05 or area < w * h * 0.00035 or len(contour) < 2:
            continue
        vx, vy, x0, y0 = (float(v) for v in cv2.fitLine(
            contour, cv2.DIST_L2, 0, 0.01, 0.01).flatten())
        if abs(vy) < 0.1 or abs(vx / vy) > 5.0:
            continue
        near_x = x0 + (near_y - y0) * vx / vy
        far_x = x0 + (far_y - y0) * vx / vy
        if 0 <= near_x < w:
            result.append((near_x, far_x, area))
    return sorted(result), near_y, far_y


def ground_centers(group, near_y, far_y, homography, y_near, y_far):
    if y_far <= y_near or len(group) < 2:
        raise ValueError("Invalid lookahead or boundaries")
    pixels = np.float32([[[x, y] for x, y in ((n, near_y), (f, far_y))]
                         for n, f, _ in group]).reshape(-1, 1, 2)
    ground = cv2.perspectiveTransform(pixels, homography).reshape(-1, 2, 2)
    if not np.isfinite(ground).all():
        raise ValueError("Invalid ground projection")
    xs = []
    for p, q in ground:
        if abs(float(q[1] - p[1])) < 1e-6:
            raise ValueError("Boundary is parallel to lookahead line")
        xs.append([float(p[0] + (y - p[1]) * (q[0] - p[0]) / (q[1] - p[1]))
                   for y in (y_near, y_far)])
    xs = np.asarray(xs)
    if not np.isfinite(xs).all() or np.any(np.diff(xs, axis=0) <= 0):
        raise ValueError("Boundaries cross or are unordered")
    return (xs[:-1] + xs[1:]) / 2, np.diff(xs, axis=0)


def detect(frame, mode, homography, reference_x, y_near=0.10, y_far=0.25,
           threshold=100, roi_top=0.37, width_m=0.40):
    """Return pixel segments and ground centers (near/far x), or None."""
    if mode not in (1, 2):
        raise ValueError("Task mode must be 1 or 2")
    lines, near_y, far_y = candidates(frame, threshold, roi_top)
    best = None
    best_score = float('-inf')
    for group in itertools.combinations(lines, mode + 1):
        gaps = np.diff([line[0] for line in group])
        if min(gaps) < frame.shape[1] * 0.10:
            continue
        if mode == 2:
            # Preserve the three-line selection used in the Task 2 preview.
            imbalance = abs(float(gaps[0] - gaps[1])) / float(sum(gaps))
            if imbalance > 0.40:
                continue
            score = sum(line[2] for line in group) * (1 - imbalance)
        try:
            centers, widths = ground_centers(group, near_y, far_y, homography, y_near, y_far)
        except (ValueError, cv2.error):
            continue
        if mode == 1:
            # Select a pair approximately one lane wide in the calibrated ground plane.
            if np.any(abs(widths - width_m) > 0.12):
                continue
            score = -float(np.mean(abs(widths - width_m))) - 0.2 * abs(float(centers[0, 0]) - reference_x)
        if score > best_score:
            best_score, best = score, (group, centers)
    if best is None:
        return None
    group, centers = best
    segments = [((int(n), near_y), (int(f), far_y)) for n, f, _ in group]
    return segments, centers


def create_node():
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import Bool, Float32, Float32MultiArray, Int32

    class LaneTaskNode(Node):
        def __init__(self):
            super().__init__('lane_task_detection')
            defaults = {
                'task_mode': 1, 'camera_index': 0, 'rate_hz': 10.0,
                'preview': False, 'demo': False, 'calibration_file': '',
                'reference_x_m': 0.20, 'y_near_m': 0.10, 'y_far_m': 0.25,
                'dark_threshold': 100, 'roi_top': 0.37, 'lane_width_m': 0.40,
            }
            for name, value in defaults.items():
                self.declare_parameter(name, value)
            p = lambda name: self.get_parameter(name).value
            self.mode, self.target = p('task_mode'), 1
            self.ref = p('reference_x_m')
            self.yn, self.yf = p('y_near_m'), p('y_far_m')
            self.threshold, self.roi, self.width = p('dark_threshold'), p('roi_top'), p('lane_width_m')
            self.preview, self.demo = p('preview'), p('demo')
            rate = p('rate_hz')
            if (self.mode not in (1, 2) or self.yf <= self.yn or rate <= 0 or
                    not 0 <= self.roi < 0.9 or not 0 <= self.threshold <= 255 or self.width <= 0):
                raise ValueError('Invalid task, lookahead, rate, ROI, threshold or lane width')
            self.camera = None
            if not self.demo:
                if not p('calibration_file'):
                    raise ValueError('Set calibration_file to your mounted-camera homography.json')
                cfg = json.loads(Path(p('calibration_file')).read_text())
                self.H = np.asarray(cfg['pixel_to_ground_m'], dtype=np.float64)
                if self.H.shape != (3, 3) or not np.isfinite(self.H).all() or abs(np.linalg.det(self.H)) < 1e-12:
                    raise ValueError('Invalid homography matrix')
                self.size = tuple(cfg['image_size'])
                self.camera = cv2.VideoCapture(p('camera_index'), cv2.CAP_V4L2)
                self.camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
                self.camera.set(cv2.CAP_PROP_FPS, 15)
                self.camera.set(cv2.CAP_PROP_FRAME_WIDTH, self.size[0])
                self.camera.set(cv2.CAP_PROP_FRAME_HEIGHT, self.size[1])
                if not self.camera.isOpened():
                    self.camera.release()
                    raise RuntimeError('Could not open camera. Check index and permissions.')
            self.valid = self.create_publisher(Bool, '/lane/valid', 10)
            self.offset = self.create_publisher(Float32, '/lane/lateral_error', 10)
            self.heading = self.create_publisher(Float32, '/lane/heading_error', 10)
            self.centers = self.create_publisher(Float32MultiArray, '/lane/centers_near_m', 10)
            self.active = self.create_publisher(Int32, '/lane/active_task', 10)
            self.target_pub = self.create_publisher(Int32, '/lane/target_lane', 10)
            self.mode_sub = self.create_subscription(Int32, '/lane/task_mode', self.set_mode, 10)
            self.target_sub = self.create_subscription(Int32, '/lane/target_command', self.set_target, 10)
            self.timer = self.create_timer(1 / rate, self.tick)
            self.get_logger().info(f'Running Task {self.mode}' + (' (demo)' if self.demo else ''))

        def set_mode(self, msg):
            if msg.data not in (1, 2):
                self.get_logger().warning('Task mode must be 1 or 2')
                return
            if msg.data != self.mode:
                self.valid.publish(Bool(data=False))
                self.mode, self.target = msg.data, 1
                self.get_logger().info(f'Switched to Task {self.mode}')

        def set_target(self, msg):
            if self.mode == 2 and msg.data in (1, 2):
                self.target = msg.data
            elif self.mode == 1 and msg.data == 1:
                self.target = 1
            else:
                self.get_logger().warning('Target must be 1 in Task 1, or 1/2 in Task 2')

        def tick(self):
            frame, segments = None, []
            self.active.publish(Int32(data=self.mode))
            self.target_pub.publish(Int32(data=self.target))
            try:
                if self.demo:
                    centers = np.array([[self.ref + i * self.width] * 2 for i in range(self.mode)])
                else:
                    ok, frame = self.camera.read()
                    if not ok or frame is None:
                        raise ValueError('Camera frame unavailable')
                    if (frame.shape[1], frame.shape[0]) != self.size:
                        raise ValueError('Camera resolution differs from calibration')
                    found = detect(frame, self.mode, self.H, self.ref, self.yn, self.yf,
                                   self.threshold, self.roi, self.width)
                    if found is None:
                        raise ValueError('Lane boundaries unavailable')
                    segments, centers = found
                offset = float(centers[self.target - 1, 0]) - self.ref
                heading = math.atan2(float(centers[self.target - 1, 1] - centers[self.target - 1, 0]),
                                     self.yf - self.yn)
                if not math.isfinite(offset) or not math.isfinite(heading):
                    raise ValueError('Invalid error estimate')
                self.offset.publish(Float32(data=offset))
                self.heading.publish(Float32(data=heading))
                self.centers.publish(Float32MultiArray(data=[float(x) for x in centers[:, 0]]))
                self.valid.publish(Bool(data=True))
                label = f'Task {self.mode} Lane {self.target} | {offset*100:+.1f} cm | {math.degrees(heading):+.1f} deg'
            except (ValueError, cv2.error) as exc:
                self.valid.publish(Bool(data=False))
                self.get_logger().warning(str(exc), throttle_duration_sec=5.0)
                label = f'Task {self.mode}: lane unavailable'
            if self.preview and frame is not None:
                for a, b in segments:
                    cv2.line(frame, a, b, (0, 255, 0), 3)
                cv2.putText(frame, label, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)
                cv2.imshow('Lane tasks', frame)
                cv2.waitKey(1)

        def close(self):
            self.timer.cancel()
            if self.camera is not None:
                self.camera.release()
            if self.preview:
                cv2.destroyAllWindows()

    return LaneTaskNode()


def main():
    import rclpy
    rclpy.init()
    node = None
    try:
        node = create_node()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
