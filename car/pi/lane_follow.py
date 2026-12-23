#!/usr/bin/env python3
"""Lane following: the camera steers the car. Needs lane_follow.ino on the ESP32.

Run:  python3 lane_follow.py --lanes 1      (one lane, two lines: Task 1)
      python3 lane_follow.py                (two lanes: follows the lane it starts in)
Type:
  center   with the car still in the middle of the lane and pointing straight,
           remember the camera's error, so it reads 0 there. Do this once.
  start    drive and follow the lane
  stop     stop the motors
  quit     stop and leave (closing the terminal or SSH also stops the car)

Safety: the car stops when the lane ends or is lost, after --max-time seconds,
and the ESP stops by itself 0.3 s after the commands stop.
If the lane was lost, the car goes on by itself once the camera has seen the lane
steadily for RESUME_TIME seconds, near the centre. After stop, the time limit or a
lost connection you must type start again.

How the steering works, 20 times a second:
  turn (deg/s) = -(K_OFFSET * offset in cm + K_HEADING * heading in degrees)
offset is how far the lane centre is to the right of the car, heading is how
far the lane points to the right. The ESP turns the car at that rate with the
gyro. The car stops if the lane is lost for LOST_TIME seconds.
"""
import argparse
import json
import os
import select
import signal
import subprocess
import sys
import termios
import time
import tty
from pathlib import Path

# ---------- Settings to tune ----------
SPEED = 800        # Forward speed, encoder ticks per second
K_OFFSET = 1.0     # Turn deg/s for every cm the car is off centre (was 2.0: overshot with v2 ESP)
K_HEADING = 1.0    # Turn deg/s for every degree the car points off the lane (was 2.0)
MAX_TURN = 60      # Largest turn command, deg/s
LOST_TIME = 0.3    # Stop if the camera has not seen the lane for this long
MAX_TIME = 30      # Stop after this many seconds of driving, even on the lane
RESUME_TIME = 0.5  # After losing the lane, go on once it is seen this long...
RESUME_OFFSET = 0.15   # ...with the car at most this far from the centre (m)
RESUME_HEADING = 20    # ...and pointing at most this many degrees off the lane
# End of the lane: the camera sees the floor only from about 20 cm ahead, so when the
# tape leaves the picture the car is not at its end yet. If the tape was seen getting
# shorter (ending closer than END_REACH) while the car was on the centre, the car goes
# straight on with the gyro for the rest of the tape, then stops. The camera measures
# the speed from how fast the tape end comes closer, so no encoders are needed.
END_REACH = 0.45   # m: tape seen ending closer than this means the lane ends
END_OFFSET = 0.08  # m: ...and the car was this close to the centre
END_EXTRA = 0.40   # m: the camera goes this far past the tape end (--end-extra)
END_COAST = 0.05   # m: the car rolls about this far after the motors stop
END_TIME = 1.5     # s: used instead if the speed could not be measured
# One tape: if only one tape is in view, the camera works out the lane centre from it
# (the lane is 40 cm wide) and the car steers so both tapes come back into view.
# It may drive on one tape for at most ONE_TAPE_TIME seconds, then it pauses.
ONE_TAPE_TIME = 2.0
SEND_PERIOD = 0.05
# center only saves a small correction: a car placed crooked would make it aim crooked
CENTER_MAX_OFFSET = 0.03            # m
CENTER_MAX_HEADING = 5 / 57.3   # rad (5 degrees)
# --------------------------------------

FOLDER = Path(__file__).resolve().parent
CENTER_FILE = FOLDER / "lane_center.json"
LOG_FOLDER = FOLDER / "logs"   # One CSV file per run, 20 rows a second

parser = argparse.ArgumentParser(description="Camera lane following")
parser.add_argument("port", nargs="?", default="/dev/ttyUSB0")
parser.add_argument("--lanes", choices=("1", "2"), default="2")
parser.add_argument("--speed", type=float, default=SPEED, help="ticks per second")
parser.add_argument("--show", action="store_true", help="also print the ESP data")
parser.add_argument("--max-time", type=float, default=MAX_TIME, help="seconds before it stops")
parser.add_argument("--end-extra", type=float, default=END_EXTRA,
                    help="metres to drive past the last seen tape end (can be negative)")
parser.add_argument("--web", type=int, default=8080, metavar="PORT",
                    help="live camera page at http://<pi address>:PORT (0 = off)")
parser.add_argument("--window", action="store_true",
                    help="show the camera window (needs a screen; slows the camera over SSH)")
ARGS = parser.parse_args()


def open_port():
    port = os.open(ARGS.port, os.O_RDWR | os.O_NOCTTY)
    tty.setraw(port)
    settings = termios.tcgetattr(port)
    settings[2] |= termios.CLOCAL | termios.CREAD
    settings[4] = settings[5] = termios.B115200
    termios.tcsetattr(port, termios.TCSANOW, settings)
    return port


def start_camera():
    program = FOLDER / "camera_lanes.py"
    options = ["--lanes", ARGS.lanes, "--pi", "--record", "--web", str(ARGS.web)]
    options += [] if ARGS.window else ["--no-window"]
    return subprocess.Popen([sys.executable, str(program)] + options,
                            stdin=subprocess.DEVNULL, stdout=subprocess.PIPE)


def load_center():
    try:
        data = json.loads(CENTER_FILE.read_text())
        return data["offset_m"], data["heading_rad"]
    except (OSError, ValueError, KeyError):
        return 0.0, 0.0


def turn_command(offset, heading):
    """Steering law: turn towards the lane centre, left is positive."""
    turn = -(K_OFFSET * offset * 100 + K_HEADING * heading * 57.2958)
    return max(-MAX_TURN, min(MAX_TURN, turn))


def low_voltage_file():
    """The Pi's under-voltage alarm (1 = the supply is too weak), or None if not found."""
    for folder in Path("/sys/class/hwmon").glob("hwmon*"):
        try:
            if (folder / "name").read_text().strip() == "rpi_volt":
                return folder / "in0_lcrit_alarm"
        except OSError:
            pass
    return None


LOW_VOLTAGE = low_voltage_file()


def low_voltage():
    try:
        return LOW_VOLTAGE.read_text().strip() if LOW_VOLTAGE else ""
    except OSError:
        return ""


class RunLog:
    """Writes what the camera saw, the command and the ESP's wheel data, for each step."""
    def __init__(self):
        LOG_FOLDER.mkdir(exist_ok=True)
        self.path = LOG_FOLDER / time.strftime("run_%Y%m%d_%H%M%S.csv")
        self.file = open(self.path, "w")
        self.file.write("time_s,state,offset_cm,heading_deg,speed_cmd,turn_cmd,"
                        "left_speed,right_speed,yaw_deg,yaw_rate,left_pwm,right_pwm,clock_ms,low_voltage\n")
        self.start = time.monotonic()

    def row(self, state, offset, heading, speed, turn, esp):
        values = [f"{time.monotonic() - self.start:.2f}", state,
                  "" if offset is None else f"{offset * 100:.1f}",
                  "" if heading is None else f"{heading * 57.3:.1f}", f"{speed:.0f}", f"{turn:.1f}"]
        self.file.write(",".join(values + esp + [f"{time.time() * 1000:.0f}", low_voltage()]) + "\n")
        self.file.flush()           # So the log survives if the Pi loses power

    def close(self):
        self.file.close()
        print(f"Log saved: {self.path.relative_to(FOLDER)}")
        # Make the run's video in the background, at low priority, so steering is not slowed
        subprocess.Popen(["nice", "-n", "19", sys.executable, str(FOLDER / "make_video.py"),
                          "--wait", "3", str(self.path)],
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                         start_new_session=True)
        print(f"Video (in about a minute): {self.path.with_name(self.path.stem + '_video.mp4').relative_to(FOLDER)}")


def leave(*_):
    raise KeyboardInterrupt


class Lines:
    """Split bytes from a pipe or port into lines."""
    def __init__(self):
        self.buffer = b""

    def add(self, data):
        self.buffer += data
        lines = self.buffer.split(b"\n")
        self.buffer = lines.pop()
        return [line.decode("ascii", errors="ignore").strip() for line in lines]


def main():
    signal.signal(signal.SIGHUP, leave)
    signal.signal(signal.SIGTERM, leave)
    try:
        port = open_port()
    except OSError as error:
        sys.exit(f"Cannot open {ARGS.port}: {error}")
    print("Port open. Keep the car still and wait for READY (up to 15 s).")

    camera = start_camera()
    camera_fd = camera.stdout.fileno()
    esp_lines, camera_lines = Lines(), Lines()
    center_offset, center_heading = load_center()
    if center_offset or center_heading:
        print(f"Using the saved centre: {center_offset * 100:+.1f} cm, "
              f"{center_heading * 57.3:+.1f} deg")

    ready = False
    lane = None           # (offsets, heading, time) of the newest camera result
    found_since = None    # Time since when every camera picture has found the lane
    paused = False        # Driving, but waiting for the lost lane to come back
    finish_until = None   # Driving straight past the end of the tape until this time
    log = None            # RunLog while driving
    esp = [""] * 6        # Newest ESP data: left/right speed, yaw, yaw rate, left/right PWM
    tape_end = []         # (time, reach) while the end of the tape is in view
    two_tapes_time = 0.0  # When both tapes were last seen
    target = None         # Lane number being followed
    driving = False
    drive_start = 0.0
    last_send = 0.0
    last_status = 0.0
    opened = time.monotonic()
    try:
        while True:
            inputs = [port, sys.stdin] + ([camera_fd] if camera else [])
            readable, _, _ = select.select(inputs, [], [], 0.02)
            now = time.monotonic()

            # ----- Camera -----
            if camera_fd in readable:
                data = os.read(camera_fd, 4096)
                if not data:
                    print("The camera program has closed")
                    camera = None
                for text in camera_lines.add(data):
                    parts = text.split()
                    if parts[:1] != ["LANE"]:
                        if text:
                            print(text)
                    elif parts[2:] == ["none"]:
                        found_since = None
                    elif len(parts) == 6:
                        if found_since is None:
                            found_since = now
                        offsets = [float(v) - center_offset for v in parts[2].split(",")]
                        lane = (offsets, float(parts[3]) - center_heading, now, float(parts[4]))
                        if int(parts[5]) >= 2:
                            two_tapes_time = now
                        if lane[3] < END_REACH + 0.2:
                            tape_end = [p for p in tape_end if now - p[0] < 1.0] + [(now, lane[3])]
                        else:
                            tape_end = []

            # ----- ESP -----
            if port in readable:
                data = os.read(port, 1024)
                if not data:
                    print("The ESP was unplugged")
                    return
                for text in esp_lines.add(data):
                    if text.startswith("T,"):
                        fields = text.split(",")
                        if len(fields) == 10:
                            esp = fields[4:10]
                        if not ready:
                            ready = True
                            fields = text.split(",")
                            if fields[-2:] == ["0", "0"]:
                                print("READY. Type center, start, stop or quit")
                            else:
                                print("WARNING: the motors are already running. Turn off motor")
                                print("power and check that lane_follow.ino is on the ESP.")
                        if ARGS.show:
                            print("ESP:", text)
                    elif text == "READY":
                        ready = True
                        print("READY. Type center, start, stop or quit")
                    elif text:
                        print("ESP:", text)

            if not ready and now - opened > 15 and opened > 0:
                print("No answer that looks like lane_follow.ino. Turn off motor power and")
                print("press EN, or upload lane_follow.ino again.")
                opened = 0

            # ----- Keyboard -----
            if sys.stdin in readable:
                line = sys.stdin.readline()
                command = line.strip().lower()
                if not line or command == "quit":
                    return
                seen = lane is not None and now - lane[2] < LOST_TIME
                if command == "start":
                    if not ready:
                        print("The ESP is not ready yet")
                    elif seen and now - two_tapes_time > LOST_TIME:
                        print("Only one tape is in view, so not starting")
                    elif not seen:
                        print("The camera does not see the lane, so not starting")
                    else:
                        offsets = lane[0]
                        target = 1 if ARGS.lanes == "1" else \
                            min(range(len(offsets)), key=lambda i: abs(offsets[i])) + 1
                        driving = True
                        paused = False
                        finish_until = None
                        if log:
                            log.close()
                        log = RunLog()
                        drive_start = now
                        print(f"Following lane {target} for at most {ARGS.max_time:.0f} s")
                elif command == "stop":
                    driving = False
                    os.write(port, b"V 0 0\n")
                    print("Stopped")
                elif command == "center":
                    if driving:
                        print("Stop the car first")
                    elif not seen:
                        print("The camera does not see the lane")
                    else:
                        offsets = [o + center_offset for o in lane[0]]
                        heading = lane[1] + center_heading
                        nearest = min(offsets, key=abs)
                        if abs(nearest) > CENTER_MAX_OFFSET or abs(heading) > CENTER_MAX_HEADING:
                            print(f"Not saved: the car is {nearest * 100:+.1f} cm and "
                                  f"{heading * 57.3:+.1f} deg off. Put it in the middle of "
                                  "the lane, pointing straight along it, and try again")
                        else:
                            center_offset, center_heading = nearest, heading
                            CENTER_FILE.write_text(json.dumps(
                                {"offset_m": nearest, "heading_rad": heading}))
                            print(f"Saved: the camera reads {nearest * 100:+.1f} cm and "
                                  f"{heading * 57.3:+.1f} deg when the car is centred")
                elif command:
                    print("Type center, start, stop or quit")

            if log and not driving:
                log.close()
                log = None

            # ----- Steering -----
            if driving and now - last_send >= SEND_PERIOD:
                last_send = now
                if now - drive_start > ARGS.max_time:
                    driving = False
                    os.write(port, b"V 0 0\n")
                    print(f"STOPPED: {ARGS.max_time:.0f} s are up (change with --max-time)")
                elif finish_until is not None:
                    if now < finish_until:
                        os.write(port, f"V {ARGS.speed:.0f} 0\n".encode())  # Straight, gyro holds it
                        log.row("finish", None, None, ARGS.speed, 0, esp)
                    else:
                        driving = False
                        os.write(port, b"V 0 0\n")
                        print("STOPPED: end of the lane")
                elif lane is None or now - lane[2] > LOST_TIME or \
                        (not paused and now - two_tapes_time > ONE_TAPE_TIME):
                    ended = (lane is not None and not paused and lane[3] < END_REACH
                             and abs(lane[0][target - 1]) < END_OFFSET)
                    if ended:
                        distance = lane[3] + ARGS.end_extra - END_COAST
                        speed = 0.0
                        if len(tape_end) >= 5:
                            (t0, r0), (t1, r1) = tape_end[0], tape_end[-1]
                            speed = (r0 - r1) / (t1 - t0) if t1 > t0 else 0.0
                        # The car already drove on since the last picture with the tape
                        wait = distance / speed - (now - lane[2]) if speed > 0.03 else END_TIME
                        wait = max(0.0, min(wait, 8.0))
                        finish_until = now + wait
                        print(f"The tape ends {lane[3] * 100:.0f} cm ahead: going straight on for "
                              f"{wait:.1f} s (speed {speed * 100:.0f} cm/s)")
                        continue
                    os.write(port, b"V 0 0\n")
                    log.row("lost", None, None, 0, 0, esp)
                    if not paused:
                        paused = True
                        print("PAUSED: the camera lost the lane. It goes on by itself when "
                              "the lane is back (type stop to cancel)")
                elif paused:
                    os.write(port, b"V 0 0\n")
                    log.row("paused", lane[0][target - 1], lane[1], 0, 0, esp)
                    offset, heading = lane[0][target - 1], lane[1]
                    steady = found_since is not None and now - found_since >= RESUME_TIME \
                        and now - two_tapes_time < LOST_TIME   # Both tapes back in view
                    if steady and abs(offset) < RESUME_OFFSET and \
                            abs(heading * 57.3) < RESUME_HEADING:
                        paused = False
                        print("The lane is back, going on")
                else:
                    offset, heading = lane[0][target - 1], lane[1]
                    turn = turn_command(offset, heading)
                    os.write(port, f"V {ARGS.speed:.0f} {turn:.1f}\n".encode())
                    log.row("follow", offset, heading, ARGS.speed, turn, esp)
                    if now - last_status >= 1:
                        last_status = now
                        print(f"offset {offset * 100:+.1f} cm | heading {heading * 57.3:+.1f} deg "
                              f"| turn {turn:+.0f} deg/s | wheels {esp[0]} {esp[1]} ticks/s "
                              f"| PWM {esp[4]} {esp[5]}")
    except KeyboardInterrupt:
        pass
    except OSError as error:
        print(f"Lost the ESP: {error}")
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
        if camera is not None:
            camera.terminate()


if __name__ == "__main__":
    main()
