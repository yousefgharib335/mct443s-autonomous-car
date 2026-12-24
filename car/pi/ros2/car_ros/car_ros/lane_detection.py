"""Lane detection node: the camera and the tested lane detector (lane_detector.py, with
the live tilt correction), as camera_lanes.py runs them for lane_follow.py.

Publishes /lane/measurement for every picture: [offset m, heading rad, reach m, tapes seen]
(offset: car left of the lane centre +; heading: car turned left +), or an empty array
when the picture shows no lane. The saved centre (lane_center.json) is taken off, as in
lane_follow.py. It also keeps the last 90 s of pictures in memory for the run video and
serves the live page (http://<pi>:8080).
"""
import json
import threading
import time

import cv2
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

from car_ros.common import FOLDER
import camera_lanes as cam
import web_view
from lane_detector import LaneDetector


def load_center():
    try:
        data = json.loads((FOLDER / "lane_center.json").read_text())
        return data["offset_m"], data["heading_rad"]
    except (OSError, ValueError, KeyError):
        return 0.0, 0.0


class LaneDetection(Node):
    def __init__(self):
        super().__init__("lane_detection")
        self.image = self.declare_parameter("image", "").value          # Bench test picture
        web = self.declare_parameter("web", 8080).value
        fixed = self.declare_parameter("fixed_calibration", False).value
        self.publisher = self.create_publisher(Float32MultiArray, "lane/measurement", 10)
        self.detector = LaneDetector(FOLDER / "lane_calibration.json", 1, live_tilt=not fixed)
        self.center = load_center()
        if web and web_view.start(web):
            self.get_logger().info(f"Live view at http://<pi address>:{web}")
        self.running = True
        self.thread = threading.Thread(target=self.loop, daemon=True)
        self.thread.start()

    def pictures(self):
        """Pictures from the camera (reconnecting if it is unplugged) or a saved file."""
        camera, warned = None, 0.0
        while self.running:
            if self.image:
                time.sleep(0.07)
                yield cv2.imread(self.image)
                continue
            if camera is None:
                number = cam.find_camera()
                camera = cam.open_camera(number) if number is not None else None
                if camera is None or not camera.isOpened():
                    if time.monotonic() - warned > 10:
                        warned = time.monotonic()
                        self.get_logger().warn("No camera. Check its USB cable.")
                    camera = None
                    time.sleep(1)
                    continue
            ok, frame = cam.read_picture(camera)
            if not ok:
                self.get_logger().warn("The camera stopped sending pictures")
                camera.release()
                camera = None
                continue
            yield frame

    def loop(self):
        last_print = 0.0
        for frame in self.pictures():
            if frame is None:
                continue
            result = self.detector.detect(frame)
            message = Float32MultiArray()
            if result is not None:
                message.data = [result["offsets"][0] - self.center[0], result["heading"] - self.center[1],
                                result["reach"], float(result["lines"])]
            self.publisher.publish(message)
            cam.record(frame)
            if time.monotonic() - last_print >= 1:
                last_print = time.monotonic()
                broken = self.detector.not_parallel or self.detector.off_tape
                self.get_logger().info(cam.describe(result, broken) + cam.tilt_text(self.detector))
                cam.log_tilt(self.detector)
            if result is not None:
                self.detector.draw(frame, result)
            web_view.show(frame)


def main():
    rclpy.init()
    node = LaneDetection()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.running = False
        node.destroy_node()
        rclpy.try_shutdown()
