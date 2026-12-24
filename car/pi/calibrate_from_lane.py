#!/usr/bin/env python3
"""Calibrate the camera from the lane itself. No screen or clicking needed.

Put the car in the middle of the lane, pointing straight along it, with both
tapes in view. Then run (lane_follow.py and camera_view.py must be closed):

    python3 calibrate_from_lane.py
    python3 calibrate_from_lane.py --image camera_raw.png     (from a saved picture)

Run it again every time the camera is moved or tilted.

How it works: the two tapes are parallel on the floor, so in the picture they
meet at one point far away (the vanishing point). How high that point is gives
the camera tilt, and how far it is to the side gives the camera's turn. The
known lane width then gives the camera height. From these it writes
lane_calibration.json, which turns a pixel into floor metres:
x to the right of the camera, y forward from the camera.
"""
import argparse
import json
import math
from pathlib import Path

import cv2
import numpy as np

import lens
from lane_detector import LANE_WIDTH, dark_mask

FOLDER = Path(__file__).resolve().parent
OUTPUT = FOLDER / "lane_calibration.json"
CENTER_FILE = FOLDER / "lane_center.json"


def grab_picture():
    from camera_lanes import find_camera, open_camera, read_picture
    number = find_camera()
    if number is None:
        raise SystemExit("No camera found. Check its USB cable.")
    camera = open_camera(number)
    picture = None
    for _ in range(15):                 # Let the camera settle its brightness
        ok, frame = read_picture(camera)
        if ok:
            picture = frame
    camera.release()
    if picture is None:
        raise SystemExit("The camera gives no picture. Close lane_follow.py and camera_view.py.")
    return picture


def tape_lines(picture):
    """Return the two tapes as image lines (a, b, c with a*u + b*v + c = 0)."""
    dark = dark_mask(picture).astype(np.uint8) * 255
    segments = cv2.HoughLinesP(dark, 1, np.pi / 180, 60, minLineLength=60, maxLineGap=10)
    if segments is None:
        raise SystemExit("No tape found in the picture")
    segments = segments[:, 0].astype(np.float64)
    slope = (segments[:, 3] - segments[:, 1]) / (segments[:, 2] - segments[:, 0] + 1e-9)
    lines = []
    # The left tape rises to the right in the picture (negative slope), the right one falls.
    # Nearly upright lines (slope above 3) are table legs, door edges or people, not tape.
    for side, use in (("left", (slope < -0.2) & (slope > -3)), ("right", (slope > 0.2) & (slope < 3))):
        if use.sum() == 0:
            raise SystemExit(f"The {side} tape was not found. Are both tapes in view?")
        points = np.concatenate((segments[use, :2], segments[use, 2:])).astype(np.float32)
        vx, vy, x0, y0 = cv2.fitLine(points, cv2.DIST_L2, 0, 0.01, 0.01).ravel()
        lines.append(np.cross([x0, y0, 1.0], [x0 + vx, y0 + vy, 1.0]))
    return lines


def main():
    parser = argparse.ArgumentParser(description="Calibrate the camera from the lane")
    parser.add_argument("--image", help="use a saved picture instead of the camera")
    parser.add_argument("--fov", type=float, default=80,
                        help="camera's left-to-right view angle in degrees, used only "
                             "when the lens was not measured with camera_lens.py")
    args = parser.parse_args()

    picture = cv2.imread(args.image) if args.image else grab_picture()
    if picture is None:
        raise SystemExit(f"Cannot read {args.image}")
    raw_picture = picture
    height, width = picture.shape[:2]
    cx, cy = width / 2, height / 2
    measured = lens.load((width, height))           # From camera_lens.py, if it was run
    if measured:
        picture = lens.straighten_picture(picture, measured)   # Tapes become straight lines
        f = measured["f_px"]
        print(f"Using the measured lens: view angle {lens.view_angle(f, width):.1f} deg")
    else:
        f = cx / math.tan(math.radians(args.fov / 2))   # Focal length in pixels
        print(f"Lens not measured, so assuming a {args.fov:.0f} deg view (see camera_lens.py)")

    left, right = tape_lines(picture)
    vp = np.cross(left, right)
    vp_u, vp_v = vp[0] / vp[2], vp[1] / vp[2]

    tilt = math.atan((cy - vp_v) / f)                # Down is positive
    turn = math.atan(-(vp_u - cx) * math.cos(tilt) / f)
    row = height - 1.0                               # Measure the lane width at the bottom
    u_left = -(left[1] * row + left[2]) / left[0]
    u_right = -(right[1] * row + right[2]) / right[0]
    # Along a picture row a turned lane looks wider, by 1 / cos(turn)
    camera_height = (LANE_WIDTH / math.cos(turn)) * math.cos(tilt) * (row - vp_v) / (u_right - u_left)

    # Camera axes on the floor: x right, y forward, z up
    forward = np.array([math.sin(turn) * math.cos(tilt), math.cos(turn) * math.cos(tilt),
                        -math.sin(tilt)])
    right_axis = np.array([math.cos(turn), -math.sin(turn), 0.0])
    down = np.cross(forward, right_axis)
    axes = np.vstack((right_axis, down, forward))
    k = np.array([[f, 0, cx], [0, f, cy], [0, 0, 1]])
    floor_to_pixel = k @ np.column_stack((axes[:, 0], axes[:, 1],
                                          axes @ [0, 0, -camera_height]))
    pixel_to_floor = np.linalg.inv(floor_to_pixel)
    pixel_to_floor /= pixel_to_floor[2, 2]

    # Where the lane centre is now: the car stands in the middle, so that is the car
    def floor_x(line, v):
        u = -(line[1] * v + line[2]) / line[0]
        p = pixel_to_floor @ [u, v, 1]
        return p[0] / p[2]
    lane_centre = (floor_x(left, row) + floor_x(right, row)) / 2

    print(f"Camera tilt {math.degrees(tilt):.1f} deg down, turned {math.degrees(turn):+.1f} deg, "
          f"{camera_height * 100:.1f} cm above the floor")
    if abs(turn) > math.radians(15):
        raise SystemExit("The car points too far off the lane, so nothing was saved. "
                         "Point it straight along the lane and run this again.")
    if not (0 < tilt < math.radians(60)) or not (0.02 < camera_height < 0.5):
        raise SystemExit("These numbers look wrong, so nothing was saved. Check the picture.")

    OUTPUT.write_text(json.dumps({
        "image_size": [width, height],
        "coordinates": "x right of the camera, y forward from the camera; metres",
        "pixel_to_ground_m": pixel_to_floor.tolist(),
        "reference_x_m": lane_centre,
        "lens": measured,   # The detector straightens the pixels with it (None = perfect lens)
        "camera": {"fov_deg": lens.view_angle(f, width), "tilt_deg": math.degrees(tilt),
                   "turn_deg": math.degrees(turn), "height_m": camera_height},
    }, indent=2))
    if CENTER_FILE.exists():
        CENTER_FILE.rename(CENTER_FILE.with_suffix(".json.old"))  # It was for the old calibration
    cv2.imwrite(str(FOLDER / "calibration_picture.png"), raw_picture)
    print(f"Saved {OUTPUT.name}. Type center again in lane_follow.py before driving.")


if __name__ == "__main__":
    main()
