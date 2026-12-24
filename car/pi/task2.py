#!/usr/bin/env python3
"""Task 2: follow the right lane, change lanes around two obstacles, stop at the end.

Needs the ESP32 to send the ultrasonic distance as a line "U,<ms>,<cm>" (-1 = no echo)
next to its usual "T,..." lines. lane_follow.py stays the program for Task 1.

Run:  python3 task2.py
Type: start, stop or quit (closing the terminal also stops the car)

The course: two lanes, 40 cm each, sharing the middle tape. The car starts in the
right lane. An obstacle in its lane makes it change to the other lane; the second
obstacle makes it change back. Only the ultrasonic starts a change, never time or
distance driven.

Where the car is: the Kalman filter (ekf.py) in the course frame:
    x along the course, y to the left of the RIGHT lane's centre, yaw to the left.
The wheels and gyro move it; the camera corrects it. The camera follows the two
tapes of whichever lane it sees and does not know which lane that is. The filter
does: the lane whose centre is nearest to where it expects the camera to be.
So during a change, when the tapes leave the picture, the wheels and gyro carry the
car across, and the camera takes over again when it sees the new lane.

A lane change is a smooth S curve (quintic): the target y goes from one lane centre
to the other over CHANGE_LENGTH metres, starting and ending straight.
Steering, 20 times a second (the same law as lane_follow.py):
    turn (deg/s) = -(K_OFFSET * cm off the target + K_HEADING * deg off the path)
"""
import argparse
import json
import math
import os
import select
import signal
import subprocess
import sys
import termios
import time
import tty
from pathlib import Path

from ekf import LaneEkf

# ---------- Settings to tune ----------
SPEED = 250          # Forward speed, encoder ticks per second
K_OFFSET = 1.0       # Turn deg/s for every cm off the target (as lane_follow.py)
K_HEADING = 1.0      # Turn deg/s for every degree off the path (as lane_follow.py)
MAX_TURN = 60        # Largest turn command, deg/s
LANE_WIDTH = 0.40    # m between tapes
CHANGE_LENGTH = 1.45 # m driven during a lane change. Steepest point of the S: 27 degrees
# The change must start early enough that the car is beside the obstacle before it
# reaches it. Halfway along the S (0.73 m) the car has moved about 20 cm, so its side
# clears an obstacle in the middle of the old lane. 0.73 m + 0.10 m of reaction
# (3 readings) + 0.25 m margin = 1.10 m.
SWITCH_RANGE = 1.10  # m from the ultrasonic to the obstacle that starts a change (--switch-range)
SWITCH_READINGS = 3  # Readings in a row closer than SWITCH_RANGE
STOP_RANGE = 0.20    # m: anything this close in front stops the car
SONAR_TIMEOUT = 0.5  # s without an ultrasonic reading: stop
CAMERA_AHEAD = 0.15  # m from the rear axle to the camera. Measure it.
TICKS_PER_M = 2000   # Encoder ticks per metre. Measure it (push the car 1 m).
Y_MEASURE = 0.30     # m ahead of the camera where it measures the offset (lane_detector.py)
CHANGE_DONE = 0.08   # m: the change is over once the car is this close to the new lane's
                     # centre (and straight, and the camera sees that lane); the last few cm
                     # are closed by normal following, as in Task 1
BLIND_FOLLOW = 0.40  # m driven on wheels and gyro alone while following: then stop
BLIND_CHANGE = 0.60  # m past the end of a change without the camera: then stop
MAX_TIME = 120       # s, stop after this long whatever happens
SEND_PERIOD = 0.05
# Lane end, as in lane_follow.py: the tape end seen close and coming closer, then go
# straight on so the camera ends END_EXTRA past it.
END_SPAN = 0.40
END_EXTRA = 0.20
END_COAST = 0.05
# --------------------------------------

FOLDER = Path(__file__).resolve().parent
CENTER_FILE = FOLDER / "lane_center.json"
LOG_FOLDER = FOLDER / "logs"
VIEW = CAMERA_AHEAD + Y_MEASURE          # Rear axle to the point the camera measures
LANE_CENTRES = {"right": 0.0, "left": LANE_WIDTH}

parser = argparse.ArgumentParser(description="Task 2: lane changes around obstacles")
parser.add_argument("port", nargs="?", default="/dev/ttyUSB0")
parser.add_argument("--speed", type=float, default=SPEED, help="ticks per second")
parser.add_argument("--switch-range", type=float, default=SWITCH_RANGE,
                    help="metres to the obstacle that start a lane change")
parser.add_argument("--max-time", type=float, default=MAX_TIME)
parser.add_argument("--web", type=int, default=8080, metavar="PORT", help="live camera page (0 = off)")
parser.add_argument("--fixed-calibration", action="store_true",
                    help="the camera does not correct its tilt and height while driving")
parser.add_argument("--camera-program", default=str(FOLDER / "camera_lanes.py"),
                    help="bench test only: a program that prints LANE lines like camera_lanes.py")
ARGS = parser.parse_args()
# The motors reach only about 760 ticks/s at full power. Steering speeds one wheel up
# and slows the other, so above about 600 both wheels are already at full power and the
# car cannot turn at all: it drifts straight off the lane (seen at --speed 1800 and 2000).
MAX_SPEED = 600
if ARGS.speed > MAX_SPEED:
    print(f"--speed {ARGS.speed:.0f} is more than the motors can do and still steer: using {MAX_SPEED}")
    ARGS.speed = MAX_SPEED


def quintic(s):
    """0 to 1 as s goes 0 to 1, starting and ending flat. Returns (value, slope)."""
    s = min(1.0, max(0.0, s))
    return s ** 3 * (10 - 15 * s + 6 * s * s), 30 * s * s * (1 - s) ** 2


class LaneChange:
    def __init__(self, start_x, start_y, target_y):
        self.start_x, self.start_y, self.target_y = start_x, start_y, target_y

    def target(self, x):
        """Target y and the path's heading (rad) at distance x along the course."""
        value, slope = quintic((x - self.start_x) / CHANGE_LENGTH)
        rise = self.target_y - self.start_y
        return self.start_y + rise * value, math.atan(rise * slope / CHANGE_LENGTH)

    def done_driving(self, x):
        return x >= self.start_x + CHANGE_LENGTH


def turn_command(error, heading_error):
    """error: m the car is left of the target; heading_error: rad it points left of the path."""
    turn = -(K_OFFSET * error * 100 + K_HEADING * math.degrees(heading_error))
    return max(-MAX_TURN, min(MAX_TURN, turn))


def lane_end_distance():
    import numpy
    from lane_detector import nearest_floor
    try:
        config = json.loads((FOLDER / "lane_calibration.json").read_text())
        return nearest_floor(numpy.array(config["pixel_to_ground_m"]), config["image_size"]) + END_SPAN
    except (OSError, ValueError, KeyError):
        return 0.25 + END_SPAN


def tape_end_speed(tape_end):
    if len(tape_end) < 5 or tape_end[-1][0] - tape_end[0][0] < 0.3:
        return 0.0
    (t0, r0), (t1, r1) = tape_end[0], tape_end[-1]
    return (r0 - r1) / (t1 - t0)


def open_port():
    port = os.open(ARGS.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    tty.setraw(port)
    settings = termios.tcgetattr(port)
    settings[2] |= termios.CLOCAL | termios.CREAD
    settings[4] = settings[5] = termios.B115200
    termios.tcsetattr(port, termios.TCSANOW, settings)
    return port


def start_camera():
    options = ["--lanes", "1", "--pi", "--record", "--web", str(ARGS.web), "--no-window"]
    options += ["--fixed-calibration"] if ARGS.fixed_calibration else []
    return subprocess.Popen([sys.executable, ARGS.camera_program] + options,
                            stdin=subprocess.DEVNULL, stdout=subprocess.PIPE)


def load_center():
    try:
        data = json.loads(CENTER_FILE.read_text())
        return data["offset_m"], data["heading_rad"]
    except (OSError, ValueError, KeyError):
        return 0.0, 0.0


class Lines:
    """Split bytes from a pipe or port into lines."""
    def __init__(self):
        self.buffer = b""

    def add(self, data):
        self.buffer += data
        lines = self.buffer.split(b"\n")
        self.buffer = lines.pop()
        return [line.decode("ascii", errors="ignore").strip() for line in lines]


class RunLog:
    def __init__(self):
        LOG_FOLDER.mkdir(exist_ok=True)
        self.path = LOG_FOLDER / time.strftime("task2_%Y%m%d_%H%M%S.csv")
        self.file = open(self.path, "w")
        # offset_cm, heading_deg and clock_ms are named as in lane_follow.py's log,
        # so make_video.py can write them on the video
        self.file.write("time_s,state,x_m,y_cm,yaw_deg,target_y_cm,turn_cmd,sonar_cm,"
                        "camera_offset_cm,camera_heading_deg,camera_lane,camera_used,"
                        "left_speed,right_speed,esp_yaw_deg,"
                        "offset_cm,heading_deg,reach_cm,clock_ms\n")
        self.start = time.monotonic()

    def row(self, state, pose, target_y, turn, sonar, camera, esp, error, reach):
        """error: (m left of the target where the camera looks, rad off the path) used by
        the steering; reach: m ahead of the camera the tape is seen (None = no picture)."""
        x, y, yaw = pose if pose is not None else (math.nan,) * 3
        cam = ["", "", "", ""] if camera is None else \
            [f"{camera[0] * 100:.1f}", f"{math.degrees(camera[1]):.1f}", camera[2], str(int(camera[3]))]
        values = [f"{time.monotonic() - self.start:.2f}", state, f"{x:.3f}", f"{y * 100:.1f}",
                  f"{math.degrees(yaw):.1f}", "" if target_y is None else f"{target_y * 100:.1f}",
                  f"{turn:.1f}", "" if sonar is None else f"{sonar * 100:.0f}"] + cam + esp
        values += ["", ""] if error is None else [f"{error[0] * 100:.1f}", f"{math.degrees(error[1]):.1f}"]
        values += ["" if reach is None else f"{reach * 100:.0f}", f"{time.time() * 1000:.0f}"]
        self.file.write(",".join(values) + "\n")
        self.file.flush()

    def close(self):
        self.file.close()
        print(f"Log saved: {self.path.relative_to(FOLDER)}")
        # Make the run's video in the background, at low priority, as lane_follow.py does
        subprocess.Popen(["nice", "-n", "19", sys.executable, str(FOLDER / "make_video.py"),
                          "--wait", "3", str(self.path)],
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                         start_new_session=True)
        print(f"Video (in about a minute): {self.path.with_name(self.path.stem + '_video.mp4').relative_to(FOLDER)}")


def leave(*_):
    raise KeyboardInterrupt


def main():
    signal.signal(signal.SIGHUP, leave)
    signal.signal(signal.SIGTERM, leave)
    try:
        port = open_port()
    except OSError as error:
        sys.exit(f"Cannot open {ARGS.port}: {error}")
    print("Port open. Keep the car still and wait for READY.")
    camera = start_camera()
    camera_fd = camera.stdout.fileno()
    esp_lines, camera_lines = Lines(), Lines()
    center_offset, center_heading = load_center()
    end_reach = lane_end_distance()

    ekf = LaneEkf(VIEW)
    ready = False
    esp = ["0", "0", "0"]      # left speed, right speed, yaw (for the log)
    wheels = None              # Last (left count, right count, yaw deg) for the filter
    sonar = None               # (distance m or None for no echo, time)
    close_count = 0            # Ultrasonic readings in a row closer than the switch range
    camera_seen = None         # (offset, heading, lane name, used, time) of the newest reading
    last_camera_x = 0.0        # x when the filter last took a camera reading
    tape_end = []
    last_reach = None          # (m the tape is seen ahead, time) from the newest picture
    log = None
    state = "waiting"          # follow, change, finish, stopped
    lane = "right"
    change = None
    changes = 0
    finish_until = None
    drive_start = last_send = last_status = 0.0

    def stop(reason):
        nonlocal state
        os.write(port, b"V 0 0\n")
        if state != "stopped":
            print(f"STOPPED: {reason}")
        state = "stopped"

    try:
        while True:
            readable, _, _ = select.select([port, sys.stdin, camera_fd], [], [], 0.02)
            now = time.monotonic()

            # ----- Camera -----
            if camera_fd in readable:
                data = os.read(camera_fd, 4096)
                if not data:
                    print("The camera program has closed")
                    return
                for text in camera_lines.add(data):
                    parts = text.split()
                    if parts[:1] != ["LANE"]:
                        if text:
                            print(text)
                        continue
                    if len(parts) != 6:
                        continue
                    offset = float(parts[2]) - center_offset     # Car left of that lane's centre
                    heading = float(parts[3]) - center_heading
                    reach = float(parts[4])
                    last_reach = (reach, now)
                    if state in ("follow", "change") and ekf.state is not None:
                        # Which lane is the camera looking at? The one the filter expects.
                        expected = ekf.lane_reading()[0]
                        seen_lane = "left" if expected - offset > LANE_WIDTH / 2 else "right"
                        used = ekf.correct(offset + LANE_CENTRES[seen_lane], heading)
                        if used:
                            last_camera_x = ekf.state[0]
                        camera_seen = (offset, heading, seen_lane, used, now)
                    elif state in ("waiting", "stopped"):
                        camera_seen = (offset, heading, "right", False, now)
                    tape_end = [p for p in tape_end if now - p[0] < 1.0]
                    if reach < end_reach + 0.10:
                        tape_end.append((now, reach))

            # ----- ESP -----
            if port in readable:
                data = os.read(port, 1024)
                if not data:
                    print("The ESP was unplugged")
                    return
                for text in esp_lines.add(data):
                    fields = text.split(",")
                    if fields[0] == "T" and len(fields) == 10:
                        esp = [fields[4], fields[5], fields[6]]
                        counts = (int(fields[2]), int(fields[3]), float(fields[6]))
                        if wheels and ekf.state is not None:
                            travel = ((counts[0] - wheels[0]) + (counts[1] - wheels[1])) / 2
                            ekf.predict(travel / TICKS_PER_M, math.radians(counts[2] - wheels[2]))
                        wheels = counts
                        if not ready:
                            ready = True
                            print("READY. Type start, stop or quit")
                    elif fields[0] == "U" and len(fields) == 3:
                        cm = float(fields[2])
                        sonar = (cm / 100 if cm > 0 else None, now)
                        near = sonar[0] is not None and sonar[0] < ARGS.switch_range
                        close_count = close_count + 1 if near else 0
                    elif text and fields[0] not in ("T", "U"):
                        print("ESP:", text)

            # ----- Keyboard -----
            if sys.stdin in readable:
                line = sys.stdin.readline()
                command = line.strip().lower()
                if not line or command == "quit":
                    return
                if command == "start":
                    sonar_ok = sonar is not None and now - sonar[1] < SONAR_TIMEOUT
                    camera_ok = camera_seen is not None and now - camera_seen[4] < 0.3
                    if not ready:
                        print("The ESP is not ready yet")
                    elif not sonar_ok:
                        print("No ultrasonic readings (U lines) from the ESP, so not starting")
                    elif not camera_ok:
                        print("The camera does not see the lane, so not starting")
                    else:
                        ekf.state = None
                        ekf.correct(camera_seen[0], camera_seen[1])   # Starts in the right lane
                        last_camera_x = 0.0
                        state, lane, change, changes, finish_until = "follow", "right", None, 0, None
                        close_count = 0
                        if log:
                            log.close()
                        log = RunLog()
                        drive_start = now
                        print(f"Task 2: driving in the right lane, a change starts at "
                              f"{ARGS.switch_range * 100:.0f} cm from an obstacle")
                elif command == "stop":
                    stop("you typed stop")
                elif command:
                    print("Type start, stop or quit")

            # ----- Driving -----
            if state not in ("follow", "change", "finish") or now - last_send < SEND_PERIOD:
                continue
            last_send = now
            x, y, yaw = ekf.state
            sonar_cm = sonar[0] if sonar else None
            target_y, path_heading, turn = LANE_CENTRES[lane], 0.0, 0.0
            error = None

            if now - drive_start > ARGS.max_time:
                stop(f"{ARGS.max_time:.0f} s are up")
            elif sonar is None or now - sonar[1] > SONAR_TIMEOUT:
                stop("no ultrasonic readings")
            elif sonar_cm is not None and sonar_cm < STOP_RANGE:
                stop(f"something {sonar_cm * 100:.0f} cm in front")
            elif state == "finish":
                if now < finish_until:
                    os.write(port, f"V {ARGS.speed:.0f} 0\n".encode())   # Straight, gyro holds it
                else:
                    stop("end of the lane")
            else:
                # A change is over when the car drove the whole S, is in the new lane,
                # points along it, and the camera agrees.
                if state == "change" and change.done_driving(x) and abs(y - change.target_y) < CHANGE_DONE \
                        and abs(yaw) < math.radians(10) and camera_seen and camera_seen[3] \
                        and camera_seen[2] == lane and now - camera_seen[4] < 0.3:
                    state, change = "follow", None
                    changes += 1
                    close_count = 0
                    print(f"In the {lane} lane at x = {x:.2f} m")

                # An obstacle straight ahead in this lane starts a change
                if state == "follow" and close_count >= SWITCH_READINGS and abs(yaw) < math.radians(10):
                    if changes >= 2:
                        stop("a third obstacle")
                    else:
                        lane = "left" if lane == "right" else "right"
                        change = LaneChange(x, y, LANE_CENTRES[lane])
                        state = "change"
                        print(f"Obstacle {sonar_cm * 100:.0f} cm ahead at x = {x:.2f} m: "
                              f"changing to the {lane} lane")

                blind = x - last_camera_x
                end_close = (tape_end and now - tape_end[-1][0] < 0.2 and tape_end[-1][1] < end_reach
                             and tape_end_speed(tape_end) > 0.03)
                if state == "stopped":
                    pass
                elif state == "follow" and changes == 2 and end_close and abs(y - target_y) < 0.08:
                    reach = tape_end[-1][1]
                    speed = ARGS.speed / TICKS_PER_M
                    wait = (reach + END_EXTRA - END_COAST) / speed - (now - tape_end[-1][0])
                    finish_until = now + max(0.0, min(wait, 10.0))
                    state = "finish"
                    print(f"The tape ends {reach * 100:.0f} cm ahead: going straight on")
                elif state == "follow" and blind > BLIND_FOLLOW:
                    stop(f"the camera lost the lane for {blind * 100:.0f} cm")
                elif state == "change" and x > change.start_x + CHANGE_LENGTH + BLIND_CHANGE:
                    stop("the change did not end in the new lane")
                else:
                    if state == "change":
                        # Aim at the S where the camera looks, as when following
                        target_y, path_heading = change.target(x + VIEW)
                    view_y = y + VIEW * math.sin(yaw)
                    error = (view_y - target_y, yaw - path_heading)
                    turn = turn_command(*error)
                    os.write(port, f"V {ARGS.speed:.0f} {turn:.1f}\n".encode())

            if log:
                cam = camera_seen if camera_seen and now - camera_seen[4] < 0.3 else None
                reach = last_reach[0] if last_reach and now - last_reach[1] < 0.3 else None
                log.row(state, (x, y, yaw), target_y, turn, sonar_cm, cam, esp, error, reach)
            if now - last_status >= 1 and state != "stopped":
                last_status = now
                print(f"{state} {lane} | x {x:.2f} m | y {y * 100:+.1f} cm | yaw {math.degrees(yaw):+.1f} deg"
                      f" | turn {turn:+.0f} | sonar {'-' if sonar_cm is None else f'{sonar_cm * 100:.0f} cm'}")
            if state == "stopped" and log:
                log.close()
                log = None
    except KeyboardInterrupt:
        pass
    finally:
        try:
            os.write(port, b"V 0 0\nV 0 0\n")
            termios.tcdrain(port)
            print("Sent stop")
        except (OSError, termios.error):
            print("COULD NOT SEND STOP. The ESP stops by itself after 0.3 s without commands.")
        os.close(port)
        if log:
            log.close()
        camera.terminate()


if __name__ == "__main__":
    main()
