#!/usr/bin/env python3
"""Make a video of a run from the pictures the camera saved during it.

lane_follow.py and task2.py keep the camera's pictures (in memory, /dev/shm/auto_frames, the last 90 s)
and writes a log of each run. After a run, type quit and then:

    python3 make_video.py                          (the newest run)
    python3 make_video.py logs/run_20261222_224232.csv

It writes logs/run_..._video.mp4 with the lane lines drawn, as on the live
page, and the car's state, offset, heading and turn from the log. Making the
video afterwards keeps the steering loop free, and only small files are written.
"""
import argparse
import bisect
import csv
import os
import time
from pathlib import Path

import cv2
from camera_lanes import RECORD_FOLDER

from lane_detector import LaneDetector

FOLDER = Path(__file__).resolve().parent
LOGS = FOLDER / "logs"
BEFORE, AFTER = 1.0, 2.0    # s of pictures to add before the start and after the end


def main():
    parser = argparse.ArgumentParser(description="Make a video of a run")
    parser.add_argument("log", nargs="?", help="run log (default: the newest)")
    parser.add_argument("--wait", type=float, default=0,
                        help="seconds to wait first, so the last pictures are saved")
    args = parser.parse_args()
    time.sleep(args.wait)

    log = Path(args.log) if args.log else max(LOGS.glob("run_*.csv"), key=lambda p: p.stat().st_mtime)
    with open(log, newline="") as file:
        rows = [row for row in csv.DictReader(file) if row["clock_ms"]]
    if not rows:
        raise SystemExit(f"{log.name} has no rows")
    times = [int(row["clock_ms"]) for row in rows]

    # The pictures, from the run's own folder if an older run kept one, else from the
    # camera's recording in memory (camera_lanes.RECORD_FOLDER). Only the video goes on
    # the SD card: thousands of picture files there made the card hang the Pi.
    folder = log.with_name(log.stem + "_frames")
    if not folder.is_dir():
        folder = RECORD_FOLDER
    start, end = times[0] - BEFORE * 1000, times[-1] + AFTER * 1000
    pictures = sorted((p for p in folder.glob("*.jpg") if start <= int(p.stem) <= end),
                      key=lambda p: int(p.stem))
    if len(pictures) < 10:
        raise SystemExit("The pictures of this run are gone: only the last 90 s are kept, "
                         "in memory. Make the video straight after the run.")

    seconds = (int(pictures[-1].stem) - int(pictures[0].stem)) / 1000
    fps = max(1.0, (len(pictures) - 1) / seconds)          # The real picture rate
    output = log.with_name(log.stem + "_video.mp4")
    first = cv2.imread(str(pictures[0]))
    video = cv2.VideoWriter(str(output), cv2.VideoWriter_fourcc(*"mp4v"), fps,
                            (first.shape[1], first.shape[0]))
    detector = LaneDetector(FOLDER / "lane_calibration.json", 1, live_tilt=True)  # As the car saw it

    for picture in pictures:
        frame = cv2.imread(str(picture))
        result = detector.detect(frame)
        if result is not None:
            detector.draw(frame, result)
        clock = int(picture.stem)
        row = rows[max(0, bisect.bisect_right(times, clock) - 1)]
        state = row["state"] if times[0] <= clock <= times[-1] + 200 else "-"
        text = f"{(clock - times[0]) / 1000:5.1f} s  {state}"
        if state not in ("-", "lost") and row["offset_cm"]:
            text += (f"  offset {float(row['offset_cm']):+.1f} cm  heading "
                     f"{float(row['heading_deg']):+.1f} deg  turn {float(row['turn_cmd']):+.0f}")
        cv2.putText(frame, text, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 255), 2)
        video.write(frame)
    video.release()
    size = output.stat().st_size / 1e6
    print(f"Saved {output.resolve().relative_to(FOLDER)} ({len(pictures)} pictures, {seconds:.0f} s, {size:.1f} MB)")


if __name__ == "__main__":
    main()
