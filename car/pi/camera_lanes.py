#!/usr/bin/env python3
"""Show the camera with the detected lanes and print the lane errors.

This program only looks. It never sends anything to the ESP or the motors.
start_stop.py runs it, or run it alone:

    python3 camera_lanes.py              three lines (two lanes)
    python3 camera_lanes.py --lanes 1    two lines (one lane)

Every 10 seconds it saves the view to camera_check.png.
With --web 8080 it also shows the view at http://<pi address>:8080 in a browser.
With --pi it also prints one LANE line per frame for lane_follow.py:
    LANE <time> <offset of each lane, m> <heading, rad> <reach, m> <tapes seen>   or   LANE <time> none
    (reach: how far ahead the tape is still seen; it gets short when the tape ends)
Close it with q in the window or Ctrl+C.
"""
import argparse
import math
import os
import signal
import sys
import time
from pathlib import Path

try:
    import cv2
    from lane_detector import LaneDetector
    import web_view
except ImportError as error:
    sys.exit(f"CAM: {error}. Install OpenCV with: sudo apt install python3-opencv")

FOLDER = Path(__file__).resolve().parent


def find_camera():
    """Return the number of the first USB camera, or None."""
    for path in sorted(Path("/sys/class/video4linux").glob("video*"),
                       key=lambda p: int(p.name[5:])):
        if "USB" in (path / "name").read_text().upper():
            return int(path.name[5:])
    return None


# The camera's 640x480 mode cuts off the sides of the picture. Its 16:9 modes
# show about a third more to each side, so take 1280x720 and shrink it to 640x360.
CAMERA_SIZE = (1280, 720)
PICTURE_SIZE = (640, 360)


def open_camera(number):
    camera = cv2.VideoCapture(number, cv2.CAP_V4L2)
    camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    camera.set(cv2.CAP_PROP_FRAME_WIDTH, CAMERA_SIZE[0])
    camera.set(cv2.CAP_PROP_FRAME_HEIGHT, CAMERA_SIZE[1])
    camera.set(cv2.CAP_PROP_FPS, 15)
    camera.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return camera


def read_picture(camera):
    ok, frame = camera.read()
    if ok:
        frame = cv2.resize(frame, PICTURE_SIZE, interpolation=cv2.INTER_AREA)
    return ok, frame


# The pictures are kept in memory (/dev/shm), not on the SD card: deleting thousands of
# files made this card hang the whole Pi. They are lost at power off; make_video.py turns
# each run into a video on the card straight after the run.
RAM = Path("/dev/shm")
RECORD_FOLDER = RAM / "auto_frames" if RAM.is_dir() else FOLDER / "logs" / "frames"
RECORD_KEEP = 800          # About 90 s, as every second picture is kept (about 25 MB)
RECORD_EVERY = 2
recorded = 0


def record(frame):
    """Save every second picture, named by the clock time in ms, and drop the oldest.
    A failure here (memory full) only stops the recording, never the lane finding."""
    global recorded
    recorded += 1
    if recorded % RECORD_EVERY:
        return
    try:
        RECORD_FOLDER.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(RECORD_FOLDER / f"{time.time() * 1000:.0f}.jpg"), frame,
                    [cv2.IMWRITE_JPEG_QUALITY, 80])
        if recorded % 400 == 0:
            pictures = sorted(RECORD_FOLDER.glob("*.jpg"))
            if len(pictures) > RECORD_KEEP + 200:
                for old in pictures[:len(pictures) - RECORD_KEEP]:
                    old.unlink()
    except OSError:
        pass


def tilt_text(detector):
    """The live tilt and height correction, for the status line."""
    live = detector.live if detector is not None else None
    if live is None:
        return ""
    return (f" | tilt {math.degrees(live.tilt):.1f} deg (saved {math.degrees(live.saved_tilt):.1f})"
            f", height {live.height * 100:.1f} cm (saved {live.saved_height * 100:.1f})")


TILT_LOG = FOLDER / "logs" / "camera_tilt.csv"


def log_tilt(detector):
    """One line a second: how the live correction moved the calibration."""
    live = detector.live if detector is not None else None
    if live is None:
        return
    TILT_LOG.parent.mkdir(exist_ok=True)
    new = not TILT_LOG.exists()
    with open(TILT_LOG, "a") as file:
        if new:
            file.write("clock_ms,tilt_deg,saved_tilt_deg,height_cm,saved_height_cm,pictures_used\n")
        file.write(f"{time.time() * 1000:.0f},{math.degrees(live.tilt):.2f},{math.degrees(live.saved_tilt):.2f},"
                   f"{live.height * 100:.2f},{live.saved_height * 100:.2f},{live.used}\n")


def describe(result, not_parallel=False):
    if result is None and not_parallel:
        return "lines miss the tapes: the camera moved? Recalibrate"
    if result is None:
        return "lines not found"
    offset = result["offsets"][result["lane"] - 1] * 100
    text = (f"lane {result['lane']} | offset {offset:+.1f} cm | "
            f"heading {math.degrees(result['heading']):+.1f} deg | "
            f"lines seen {sum(result['seen'])} of {len(result['seen'])}")
    for i, other in enumerate(result["offsets"]):
        if i + 1 != result["lane"]:
            text += f" | to lane {i + 1}: {other * 100:+.0f} cm"
    return text


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--lanes", type=int, choices=(1, 2), default=2)
    parser.add_argument("--camera", type=int, help="camera number, found by itself if left out")
    parser.add_argument("--image", help="use a photo instead of the camera")
    parser.add_argument("--no-window", action="store_true")
    parser.add_argument("--web", type=int, default=0, metavar="PORT",
                        help="show the view on a web page at this port (0 = off)")
    parser.add_argument("--pi", action="store_true", help="print LANE lines for lane_follow.py")
    parser.add_argument("--fixed-calibration", action="store_true",
                        help="do not correct the camera tilt and height while driving")
    parser.add_argument("--record", action="store_true",
                        help="keep about the last 90 s of pictures in logs/frames, to check runs")
    args = parser.parse_args()
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))

    # Without a calibration for this picture size it only shows the picture,
    # so the camera can still be aimed. It never reports a lane then.
    calibration = FOLDER / "lane_calibration.json"
    detector = LaneDetector(calibration, args.lanes, live_tilt=not args.fixed_calibration) \
        if calibration.exists() else None
    if detector is not None and detector.image_size != PICTURE_SIZE:
        detector = None
    if detector is None:
        print("CAM: NOT CALIBRATED for this camera view, so no lane detection. Put the car "
              "in the middle of the lane and run: python3 calibrate_from_lane.py", flush=True)

    window = not args.no_window and bool(
        os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))
    if args.web:
        if web_view.start(args.web):
            print(f"CAM: live view at http://<pi address>:{args.web}", flush=True)
        else:
            print(f"CAM: port {args.web} is in use, so no live view "
                  "(is camera_view.py still running?)", flush=True)
    camera = None
    last_print = last_save = last_warning = -1000.0

    while True:
        if args.image:
            frame = cv2.imread(args.image)
            if frame is None:
                sys.exit(f"CAM: cannot read {args.image}")
            time.sleep(0.07)
        else:
            if camera is None:
                number = args.camera if args.camera is not None else find_camera()
                if number is not None:
                    camera = open_camera(number)
                if number is None or not camera.isOpened():
                    if time.monotonic() - last_warning > 10:
                        last_warning = time.monotonic()
                        print("CAM: no camera. Check its USB cable. Trying again...", flush=True)
                    camera = None
                    time.sleep(1)
                    continue
                print(f"CAM: camera {number} is open", flush=True)
            ok, frame = read_picture(camera)
            if not ok:
                print("CAM: the camera stopped sending pictures", flush=True)
                camera.release()
                camera = None
                time.sleep(1)
                continue

        result = None if detector is None else detector.detect(frame)

        now = time.monotonic()
        if args.pi:
            if result is None:
                print(f"LANE {time.time():.3f} none", flush=True)
            else:
                offsets = ",".join(f"{o:.4f}" for o in result["offsets"])
                print(f"LANE {time.time():.3f} {offsets} {result['heading']:.4f} "
                      f"{result['reach']:.3f} {result['lines']}", flush=True)
        if now - last_print >= 1:
            last_print = now
            print("CAM:", describe(result, detector is not None and (detector.not_parallel or detector.off_tape))
                  + tilt_text(detector), flush=True)
            log_tilt(detector)

        if now - last_save >= 10:
            cv2.imwrite(str(FOLDER / "camera_raw.png"), frame)  # Without drawings
        if args.record:
            record(frame)
        if result is not None:
            detector.draw(frame, result)
        label = "NOT CALIBRATED" if detector is None else describe(result, detector.not_parallel or detector.off_tape).split(" | lines")[0]
        cv2.putText(frame, label, (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 255), 2)
        if detector is not None and detector.live:
            cv2.putText(frame, tilt_text(detector)[3:], (10, 50),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 0), 1)
        if args.web:
            web_view.show(frame)
        if now - last_save >= 10:
            last_save = now
            cv2.imwrite(str(FOLDER / "camera_check.png"), frame)
        if window:
            try:
                cv2.imshow("Lanes", frame)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    return
            except cv2.error:
                print("CAM: cannot open a window, so only printing", flush=True)
                window = False


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
    except BrokenPipeError:
        # lane_follow.py has closed, so nobody reads our output: just leave quietly
        os.dup2(os.open(os.devnull, os.O_WRONLY), sys.stdout.fileno())
