#!/usr/bin/env python3
"""Measure the camera's real view angle and lens bending with a chessboard.

Run it once (lane_follow.py and camera_view.py must be closed):

    python3 camera_lens.py
    then open http://<pi address>:8080 on a PC or phone

Show a chessboard on a laptop or phone screen, or on paper. Its size (inner
corners, one fewer than squares each way) is found by itself, or give it:
    python3 camera_lens.py --corners 9x7      (a board of 10 x 8 squares) Hold it in front of the camera and move it slowly:
near and far, in every corner of the picture, and tilted left, right, up and
down. A view is only taken when the whole board is found and it has clearly
moved or tilted since every view so far. After 20 views it works out the lens
and saves lens_calibration.json.

Afterwards run calibrate_from_lane.py again, because the lane calibration then
uses the measured lens.
"""
import argparse
import json
import math
import time

import cv2
import numpy as np

import lens
import web_view
from camera_lanes import PICTURE_SIZE, find_camera, open_camera, read_picture

COLUMNS, ROWS = 9, 7      # Inner corners of the chessboard (a 10 x 8 squares board)
# Without --corners the size is found from the first board seen, biggest first,
# because a smaller size can also be found inside a bigger board
TRY_SIZES = [(9, 7), (9, 6), (8, 6), (7, 6), (7, 5)]
VIEWS = 20                # Views to collect
MIN_MOVE = 0.12           # A new view: its centre moved this share of the picture width,
MIN_SIZE_CHANGE = 0.15    # or it got this much bigger or smaller,
MIN_TILT_CHANGE = 0.10    # or it tilted this much (left/right or top/bottom edge ratio)
MIN_WAIT = 1.0            # s between two views
VIEWS_FILE = lens.LENS_FILE.with_name("lens_views.json")  # The corners, to solve again later
GOOD_ERROR = 0.5          # px: average error of a good result
MAX_ERROR = 1.5           # px: worse than this is not saved


def find_board(picture):
    """Return the board's inner corners (N x 2 pixels), or None if not all are seen."""
    grey = cv2.cvtColor(picture, cv2.COLOR_BGR2GRAY)
    found, corners = cv2.findChessboardCornersSB(grey, (COLUMNS, ROWS))
    return corners.reshape(-1, 2) if found else None


def describe_view(corners, width):
    """Where the board is (centre), how big it looks and how it is tilted."""
    grid = corners.reshape(ROWS, COLUMNS, 2)
    top = np.linalg.norm(grid[0, -1] - grid[0, 0])
    bottom = np.linalg.norm(grid[-1, -1] - grid[-1, 0])
    left = np.linalg.norm(grid[-1, 0] - grid[0, 0])
    right = np.linalg.norm(grid[-1, -1] - grid[0, -1])
    return {"centre": corners.mean(axis=0) / width,
            "size": math.sqrt(cv2.contourArea(cv2.convexHull(corners.astype(np.float32)))),
            "tilt": (top / bottom, left / right)}


def is_new(view, views):
    """True if the view clearly differs from every view taken so far."""
    for old in views:
        moved = np.linalg.norm(view["centre"] - old["centre"]) > MIN_MOVE
        resized = abs(view["size"] / old["size"] - 1) > MIN_SIZE_CHANGE
        tilted = max(abs(view["tilt"][0] - old["tilt"][0]),
                     abs(view["tilt"][1] - old["tilt"][1])) > MIN_TILT_CHANGE
        if not (moved or resized or tilted):
            return False
    return True


def solve(corner_sets, size):
    """Work out the lens from the views. Returns (lens, average error in px)."""
    width, height = size
    board = np.zeros((ROWS * COLUMNS, 3), np.float32)
    board[:, :2] = np.mgrid[0:COLUMNS, 0:ROWS].T.reshape(-1, 2)  # Square size does not matter
    f_guess = width / 2 / math.tan(math.radians(30))
    k = np.array([[f_guess, 0, width / 2], [0, f_guess, height / 2], [0, 0, 1.0]])
    # The same model as lens.py: centre of the picture, square pixels
    flags = (cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_PRINCIPAL_POINT
             | cv2.CALIB_FIX_ASPECT_RATIO | cv2.CALIB_FIX_K3
             | cv2.CALIB_ZERO_TANGENT_DIST)   # A crooked lens is rare; letting it in made
                                              # the first real result unreliable
    error, k, dist, _, _ = cv2.calibrateCamera(
        [board] * len(corner_sets), [c.astype(np.float32).reshape(-1, 1, 2) for c in corner_sets],
        size, k, None, flags=flags)
    k1, k2, p1, p2, k3 = [float(v) for v in dist.ravel()[:5]]
    f = float(k[0, 0])
    return {"image_size": [width, height], "f_px": f,
            "view_angle_deg": lens.view_angle(f, width),
            "k1": k1, "k2": k2, "p1": p1, "p2": p2, "k3": k3,
            "error_px": float(error), "views": len(corner_sets)}, error


def main():
    parser = argparse.ArgumentParser(description="Measure the camera lens with a chessboard")
    parser.add_argument("--web", type=int, default=8080, help="port of the live page")
    parser.add_argument("--corners", help="inner corners of the board, e.g. 9x7 "
                        "(one fewer than the squares each way); found by itself if left out")
    args = parser.parse_args()
    global COLUMNS, ROWS
    sizes = [tuple(int(n) for n in args.corners.lower().split("x"))] if args.corners else TRY_SIZES

    number = find_camera()
    if number is None:
        raise SystemExit("No camera found. Check its USB cable.")
    camera = open_camera(number)
    if not web_view.start(args.web):
        raise SystemExit(f"Port {args.web} is in use: close camera_view.py or lane_follow.py")
    print(f"Live view at http://<pi address>:{args.web}. Show the chessboard "
          "and move it around.", flush=True)

    views, corner_sets, last_take = [], [], 0.0
    while len(corner_sets) < VIEWS:
        ok, picture = read_picture(camera)
        if not ok:
            raise SystemExit("The camera stopped sending pictures")
        if len(sizes) > 1:               # Size not known yet: try each until one is found
            for COLUMNS, ROWS in sizes:
                corners = find_board(picture)
                if corners is not None:
                    sizes = [(COLUMNS, ROWS)]
                    print(f"Board found: {COLUMNS} x {ROWS} inner corners", flush=True)
                    break
        else:
            COLUMNS, ROWS = sizes[0]
            corners = find_board(picture)
        message = "no board found"
        if corners is not None:
            view = describe_view(corners, PICTURE_SIZE[0])
            if time.monotonic() - last_take < MIN_WAIT:
                message = "board found"
            elif is_new(view, views):
                views.append(view)
                corner_sets.append(corners)
                last_take = time.monotonic()
                message = "view taken"
                print(f"View {len(corner_sets)} of {VIEWS}", flush=True)
            else:
                message = "board found: move or tilt it to a new place"
            cv2.drawChessboardCorners(picture, (COLUMNS, ROWS),
                                      corners.reshape(-1, 1, 2).astype(np.float32), True)
        for old in corner_sets:          # Where the views so far were
            centre = old.mean(axis=0)
            cv2.circle(picture, (int(centre[0]), int(centre[1])), 4, (255, 0, 255), -1)
        cv2.putText(picture, f"views {len(corner_sets)}/{VIEWS}: {message}", (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
        web_view.show(picture)
    camera.release()

    VIEWS_FILE.write_text(json.dumps([c.tolist() for c in corner_sets]))
    # The board must have been all over the picture, or the edges are guessed
    corners = np.concatenate(corner_sets)
    cells = {(int(3 * u / PICTURE_SIZE[0]), int(3 * v / PICTURE_SIZE[1])) for u, v in corners}
    if len(cells) < 9:
        print(f"Warning: the board reached only {len(cells)} of the 9 parts of the picture")
    result, error = solve(corner_sets, PICTURE_SIZE)
    result["parts_covered"] = len(cells)
    result["board_corners"] = [COLUMNS, ROWS]
    print(f"View angle {result['view_angle_deg']:.1f} deg (f = {result['f_px']:.0f} px), "
          f"bending k1 {result['k1']:+.3f} k2 {result['k2']:+.3f}, "
          f"average error {error:.2f} px (good: below {GOOD_ERROR})")
    if error > MAX_ERROR:
        raise SystemExit("The error is too big, so nothing was saved. Hold the board "
                         "flat and still for each view and run this again.")
    if lens.LENS_FILE.exists():
        lens.LENS_FILE.rename(lens.LENS_FILE.with_suffix(".json.old"))
    lens.LENS_FILE.write_text(json.dumps(result, indent=2))
    print(f"Saved {lens.LENS_FILE.name}. Now put the car in the middle of the lane and run: "
          "python3 calibrate_from_lane.py")


if __name__ == "__main__":
    main()
