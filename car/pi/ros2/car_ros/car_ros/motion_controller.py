"""Motion controller node: Task 1 (follow the lane, stop at its end) or Task 2 (lane
changes around two obstacles), with the same rules as lane_follow.py and task2.py.

In:  /pose (EKF), /lane/measurement (camera), /obstacle/ahead (Task 2), /wheel/ticks,
     /controller/command (start / stop)
Out: /cmd_vel, /controller/state

Steering, 20 times a second (as lane_follow.py), at the point the camera looks at:
    turn (deg/s) = -(K_OFFSET * cm off the target + K_HEADING * deg off the path)

Safety stops: --max-time, the camera or the ESP going quiet, the lane lost (Task 1 pauses
and goes on when the lane is back, like lane_follow.py), the ultrasonic going quiet or
something closer than STOP_RANGE (Task 2). If this node dies, /cmd_vel goes quiet and the
robot driver stops the car; if the driver or the Pi dies, the ESP stops by itself.
Each run is logged to logs/ros_task<1|2>_<time>.csv and turned into a video.
"""
import json
import math
import signal
import queue
import threading
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float32, Float32MultiArray, Int32, String

from car_ros.common import CAMERA_AHEAD, FOLDER, LANE_WIDTH, MAX_SPEED, TICKS_PER_M, Y_MEASURE

# ---------- Settings (as lane_follow.py and task2.py) ----------
K_OFFSET, K_HEADING, MAX_TURN = 1.0, 1.0, 60
LOST_TIME = 0.3            # s without the lane: pause (Task 1) / count as blind (Task 2)
ONE_TAPE_TIME = 2.0        # s on one tape only: pause
RESUME_TIME, RESUME_OFFSET, RESUME_HEADING = 0.5, 0.15, math.radians(20)
STALE = 0.5                # s without ESP data: stop
END_SPAN, END_OFFSET, END_EXTRA, END_COAST = 0.40, 0.08, 0.20, 0.05
CHANGE_LENGTH = 1.45       # m driven during a lane change (quintic S)
CHANGE_DONE = 0.08         # m from the new lane's centre: change over
SWITCH_READINGS = 3        # Ultrasonic readings in a row closer than switch_range
STOP_RANGE = 0.20          # m: anything closer stops the car
BLIND_FOLLOW, BLIND_CHANGE = 0.40, 0.60
VIEW = CAMERA_AHEAD + Y_MEASURE
SEND_PERIOD = 0.05
# ----------------------------------------------------------------


def quintic(s):
    s = min(1.0, max(0.0, s))
    return s ** 3 * (10 - 15 * s + 6 * s * s), 30 * s * s * (1 - s) ** 2


def lane_end_distance():
    import numpy
    from lane_detector import nearest_floor
    try:
        config = json.loads((FOLDER / "lane_calibration.json").read_text())
        return nearest_floor(numpy.array(config["pixel_to_ground_m"]), config["image_size"]) + END_SPAN
    except (OSError, ValueError, KeyError):
        return 0.25 + END_SPAN


class MotionController(Node):
    def __init__(self):
        super().__init__("motion_controller")
        self.task = self.declare_parameter("task", 1).value
        speed = self.declare_parameter("speed", 400.0).value
        if speed > MAX_SPEED:
            self.get_logger().warn(f"speed {speed:.0f} is more than the motors can do and still steer: using {MAX_SPEED}")
            speed = MAX_SPEED
        self.speed = float(speed)
        self.max_time = self.declare_parameter("max_time", 30.0 if self.task == 1 else 120.0).value
        self.switch_range = self.declare_parameter("switch_range", 1.10).value
        # With the keyboard console (./ros2/car.sh), stop when its heartbeat goes quiet:
        # the window was closed or the SSH connection dropped
        self.need_console = self.declare_parameter("console", False).value
        self.console = None
        self.end_reach = lane_end_distance()
        self.cmd_pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.state_pub = self.create_publisher(String, "controller/state", 10)
        self.create_subscription(PoseStamped, "pose", self.on_pose, 10)
        self.create_subscription(Float32MultiArray, "lane/measurement", self.on_lane, 10)
        self.create_subscription(Float32, "obstacle/ahead", self.on_obstacle, 10)
        self.create_subscription(Int32, "pose/camera_lane", self.on_camera_lane, 10)
        self.create_subscription(JointState, "wheel/ticks", self.on_ticks, 10)
        self.create_subscription(String, "controller/command", self.on_command, 10)
        self.create_subscription(Empty, "controller/console", self.on_console, 10)
        self.create_timer(SEND_PERIOD, self.step)
        self.pose = self.lane = self.obstacle = self.ticks = None   # (value, time)
        self.camera_lane = (-1, 0.0)
        self.two_tapes_time = 0.0
        self.found_since = None
        self.tape_end = []
        self.close_count = 0
        self.state = "idle"
        self.follow_since = 0.0
        self.lost_steps = 0
        self.log = None
        self.reset_run()
        self.get_logger().info(f"Task {self.task}, speed {self.speed:.0f} ticks/s. "
                               "Start with: ros2 run car_ros command start")

    def reset_run(self):
        self.lane_name, self.change, self.changes = "right", None, 0
        self.finish_until = None
        self.last_camera_x = 0.0
        self.start_time = time.monotonic()

    # ----- Inputs -----
    def now(self):
        return time.monotonic()

    def on_pose(self, message):
        q = message.pose.orientation
        self.pose = ((message.pose.position.x, message.pose.position.y, 2 * math.atan2(q.z, q.w)), self.now())

    def on_lane(self, message):
        now = self.now()
        if len(message.data) != 4:
            self.found_since = None
            return
        offset, heading, reach, lines = message.data
        if self.found_since is None:
            self.found_since = now
        self.lane = ((offset, heading, reach), now)
        if lines >= 2:
            self.two_tapes_time = now
        # The last second of close tape-end readings; one far reading does not clear them
        self.tape_end = [p for p in self.tape_end if now - p[0] < 1.0]
        if reach < self.end_reach + 0.10:
            self.tape_end.append((now, reach))

    def on_obstacle(self, message):
        self.obstacle = (message.data, self.now())
        near = math.isfinite(message.data) and message.data < self.switch_range
        self.close_count = self.close_count + 1 if near else 0

    def on_camera_lane(self, message):
        self.camera_lane = (message.data, self.now())
        if message.data >= 0 and self.pose:
            self.last_camera_x = self.pose[0][0]

    def on_ticks(self, message):
        self.ticks = (message, self.now())

    def on_console(self, message):
        self.console = (True, self.now())

    def on_command(self, message):
        if message.data == "stop":
            self.stop("you typed stop")
        elif message.data == "start" and self.state not in ("follow", "change", "finish", "paused"):
            self.try_start()

    # ----- Helpers -----
    def fresh(self, item, age):
        return item is not None and self.now() - item[1] < age

    def set_state(self, state):
        if state == "follow" and self.state not in ("follow", "change"):
            # The localization starts its filter again from the next camera reading
            self.pose = None
            self.follow_since = self.now()
        self.state = state
        self.state_pub.publish(String(data=state))

    def drive(self, turn_deg):
        command = Twist()
        command.linear.x = self.speed / TICKS_PER_M
        command.angular.z = math.radians(turn_deg)
        self.cmd_pub.publish(command)

    def halt(self):
        self.cmd_pub.publish(Twist())

    def stop(self, reason):
        self.halt()
        if self.state not in ("idle", "stopped"):
            self.get_logger().warn(f"STOPPED: {reason}")
        self.set_state("stopped")
        if self.log:
            self.close_log()

    def try_start(self):
        if not self.fresh(self.ticks, STALE):
            self.get_logger().warn("No data from the ESP, so not starting")
        elif not self.fresh(self.lane, LOST_TIME):
            self.get_logger().warn("The camera does not see the lane, so not starting")
        elif self.now() - self.two_tapes_time > LOST_TIME:
            self.get_logger().warn("Only one tape is in view, so not starting")
        elif self.need_console and not self.fresh(self.console, 1.5):
            self.get_logger().warn("No keyboard window, so not starting")
        elif self.task == 2 and not self.fresh(self.obstacle, STALE):
            self.get_logger().warn("No ultrasonic readings, so not starting")
        else:
            self.reset_run()
            self.close_count = 0
            self.open_log()
            self.set_state("follow")
            self.get_logger().info(f"Driving: Task {self.task}")

    def finish_time(self, reach, seen_age):
        speed = self.speed / TICKS_PER_M
        wait = (reach + END_EXTRA - END_COAST) / speed - seen_age
        return max(0.0, min(wait, 10.0))

    def tape_end_close(self):
        t = self.tape_end
        if not t or self.now() - t[-1][0] > 0.2 or t[-1][1] > self.end_reach:
            return False
        if len(t) < 5 or t[-1][0] - t[0][0] < 0.3:
            return False
        return (t[0][1] - t[-1][1]) / (t[-1][0] - t[0][0]) > 0.03     # Coming closer

    def begin_finish(self, reason):
        reach = self.tape_end[-1][1]
        self.finish_until = self.now() + self.finish_time(reach, self.now() - self.tape_end[-1][0])
        self.set_state("finish")
        self.get_logger().info(f"{reason}: the tape ends {reach * 100:.0f} cm ahead, going straight on")

    # ----- The control step, 20 times a second -----
    def step(self):
        if self.state in ("idle", "stopped"):
            self.state_pub.publish(String(data=self.state))
            return
        now = self.now()
        turn, target_y, path_heading = 0.0, 0.0, 0.0
        self.state_pub.publish(String(data=self.state))
        if now - self.start_time > self.max_time:
            return self.stop(f"{self.max_time:.0f} s are up")
        if not self.fresh(self.ticks, STALE):
            return self.stop("no data from the ESP")
        if self.need_console and not self.fresh(self.console, 1.5):
            return self.stop("the keyboard window was closed")
        if self.task == 2:
            if not self.fresh(self.obstacle, STALE):
                return self.stop("no ultrasonic readings")
            if self.obstacle[0] < STOP_RANGE:
                return self.stop(f"something {self.obstacle[0] * 100:.0f} cm in front")
        if self.state == "finish":
            if now < self.finish_until:
                self.drive(0.0)                     # Straight on, the ESP's gyro holds it
                return self.write_log(0.0, None)
            return self.stop("end of the lane")
        if self.pose is None and now - self.follow_since < 0.5:
            self.halt()                             # Waiting for the filter's first position
            return self.write_log(0.0, None)
        if self.task == 1:
            turn = self.task1(now)
        else:
            turn, target_y = self.task2(now)
        if turn is None:
            return
        self.write_log(turn, target_y)

    def steer_from_pose(self, target_y=0.0, path_heading=0.0):
        (x, y, yaw), _ = self.pose
        error = y + VIEW * math.sin(yaw) - target_y
        turn = -(K_OFFSET * error * 100 + K_HEADING * math.degrees(yaw - path_heading))
        return max(-MAX_TURN, min(MAX_TURN, turn))

    def task1(self, now):
        seen = self.fresh(self.lane, LOST_TIME)
        if self.state == "paused":
            self.halt()
            offset, heading = self.lane[0][:2] if self.lane else (1.0, 1.0)
            steady = self.found_since is not None and now - self.found_since >= RESUME_TIME \
                and now - self.two_tapes_time < LOST_TIME
            if seen and steady and abs(offset) < RESUME_OFFSET and abs(heading) < RESUME_HEADING:
                self.get_logger().info("The lane is back, going on")
                self.set_state("follow")
            return 0.0
        offset = self.lane[0][0] if self.lane else 1.0
        lost = not seen or now - self.two_tapes_time > ONE_TAPE_TIME or not self.fresh(self.pose, LOST_TIME)
        self.lost_steps = self.lost_steps + 1 if lost else 0
        if 0 < self.lost_steps < 2:
            self.drive(0.0 if not self.fresh(self.pose, 1.0) else self.steer_from_pose())
            return 0.0                              # Check again next step before pausing
        if lost:
            ended = self.tape_end and now - self.tape_end[-1][0] < 0.5 and \
                self.tape_end[-1][1] < self.end_reach and abs(offset) < END_OFFSET
            if ended:
                self.begin_finish("Lane end")
                return 0.0
            self.halt()
            self.get_logger().warn("PAUSED: the camera lost the lane. It goes on by itself when the lane is back")
            self.set_state("paused")
            return 0.0
        if self.tape_end_close() and abs(offset) < END_OFFSET and now - self.two_tapes_time < LOST_TIME:
            self.begin_finish("Lane end")
            return 0.0
        turn = self.steer_from_pose()
        self.drive(turn)
        return turn

    def task2(self, now):
        if not self.fresh(self.pose, LOST_TIME):
            self.stop("no position from the localization")
            return None, None
        (x, y, yaw), _ = self.pose
        centres = {"right": 0.0, "left": LANE_WIDTH}
        target_y, path_heading = centres[self.lane_name], 0.0
        camera_ok = self.camera_lane[0] >= 0 and now - self.camera_lane[1] < LOST_TIME
        if self.state == "change" and x >= self.change[0] + CHANGE_LENGTH \
                and abs(y - self.change[2]) < CHANGE_DONE and abs(yaw) < math.radians(10) \
                and camera_ok and self.camera_lane[0] == (1 if self.lane_name == "left" else 0):
            self.set_state("follow")
            self.change = None
            self.changes += 1
            self.close_count = 0
            self.get_logger().info(f"In the {self.lane_name} lane at x = {x:.2f} m")
        if self.state == "follow" and self.close_count >= SWITCH_READINGS and abs(yaw) < math.radians(10):
            if self.changes >= 2:
                self.stop("a third obstacle")
                return None, None
            self.lane_name = "left" if self.lane_name == "right" else "right"
            self.change = (x, y, centres[self.lane_name])
            self.set_state("change")
            self.get_logger().info(f"Obstacle {self.obstacle[0] * 100:.0f} cm ahead at x = {x:.2f} m: "
                                   f"changing to the {self.lane_name} lane")
        offset = self.lane[0][0] if self.lane else 1.0
        if self.state == "follow" and self.changes == 2 and self.tape_end_close() and abs(y - target_y) < END_OFFSET:
            self.begin_finish("Course end")
            return 0.0, target_y
        if self.state == "follow" and x - self.last_camera_x > BLIND_FOLLOW:
            self.stop(f"the camera lost the lane for {(x - self.last_camera_x) * 100:.0f} cm")
            return None, None
        if self.state == "change" and x > self.change[0] + CHANGE_LENGTH + BLIND_CHANGE:
            self.stop("the change did not end in the new lane")
            return None, None
        if self.state == "change":
            start_x, start_y, end_y = self.change
            value, slope = quintic((x + VIEW - start_x) / CHANGE_LENGTH)
            target_y = start_y + (end_y - start_y) * value
            path_heading = math.atan((end_y - start_y) * slope / CHANGE_LENGTH)
        turn = self.steer_from_pose(target_y, path_heading)
        self.drive(turn)
        return turn, target_y

    # ----- Run log and video -----
    def open_log(self):
        (FOLDER / "logs").mkdir(exist_ok=True)
        self.log_path = FOLDER / "logs" / time.strftime(f"ros_task{self.task}_%Y%m%d_%H%M%S.csv")
        self.log = open(self.log_path, "w")
        # The file is written by a separate thread: a slow SD card write must never hold
        # up the steering (it once paused the 20 Hz loop for 0.36 s)
        self.log_queue = queue.Queue()
        self.log_thread = threading.Thread(target=self.log_writer, args=(self.log, self.log_queue), daemon=True)
        self.log_thread.start()
        # offset_cm, heading_deg, turn_cmd, state and clock_ms are what make_video.py reads
        self.log_queue.put("time_s,state,offset_cm,heading_deg,speed_cmd,turn_cmd,x_m,y_cm,yaw_deg,"
                       "target_y_cm,camera_offset_cm,camera_heading_deg,camera_lane,reach_cm,"
                       "sonar_cm,left_speed,right_speed,left_pwm,right_pwm,clock_ms\n")
        self.log_start = time.monotonic()

    def write_log(self, turn, target_y):
        if not self.log:
            return
        now = self.now()
        x = y = yaw = math.nan
        if self.fresh(self.pose, LOST_TIME):
            x, y, yaw = self.pose[0]
        view = y + VIEW * math.sin(yaw) - (target_y or 0.0)
        lane = self.lane[0] if self.fresh(self.lane, LOST_TIME) else None
        ticks = self.ticks[0] if self.ticks else None
        sonar = self.obstacle[0] if self.obstacle else math.nan
        values = [f"{now - self.log_start:.2f}", self.state, f"{view * 100:.1f}", f"{math.degrees(yaw):.1f}",
                  f"{self.speed:.0f}", f"{turn:.1f}", f"{x:.3f}", f"{y * 100:.1f}", f"{math.degrees(yaw):.1f}",
                  "" if target_y is None else f"{target_y * 100:.1f}",
                  "" if lane is None else f"{lane[0] * 100:.1f}", "" if lane is None else f"{math.degrees(lane[1]):.1f}",
                  str(self.camera_lane[0]), "" if lane is None else f"{lane[2] * 100:.0f}",
                  f"{sonar * 100:.0f}" if math.isfinite(sonar) else "",
                  *([f"{v:.0f}" for v in ticks.velocity] if ticks else ["", ""]),
                  *([f"{v:.0f}" for v in ticks.effort] if ticks and len(ticks.effort) == 2 else ["", ""]),
                  f"{time.time() * 1000:.0f}"]
        self.log_queue.put(",".join(v.replace("nan", "") for v in values) + "\n")

    @staticmethod
    def log_writer(file, lines):
        while True:
            line = lines.get()
            if line is None:
                file.close()
                return
            file.write(line)
            if lines.empty():
                file.flush()

    def close_log(self):
        self.log_queue.put(None)        # The writer closes the file when it gets here
        self.log_thread.join(timeout=2)
        self.log = None
        self.get_logger().info(f"Log saved: {self.log_path}")
        subprocess.Popen(["nice", "-n", "19", sys.executable, str(FOLDER / "make_video.py"),
                          "--wait", "3", str(self.log_path)],
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)


def leave(*_):
    raise KeyboardInterrupt


def main():
    rclpy.init()
    # A plain kill (SIGTERM) also goes through the finally below, which stops the car
    signal.signal(signal.SIGTERM, leave)
    node = MotionController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.halt()
        if node.log:
            node.close_log()
        node.destroy_node()
        rclpy.try_shutdown()
