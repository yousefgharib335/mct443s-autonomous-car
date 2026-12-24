"""The camera's lens: its real view angle and how much it bends straight lines.

camera_lens.py measures it with a chessboard and saves lens_calibration.json.
The lane calibration and the lane detector use it from then on. Without that
file nothing changes: they assume a perfect lens with an 80 degree view.

The model: square pixels, the picture centre as the lens centre, one focal
length f in pixels, and the usual lens bending (k1, k2, k3 for barrel or
pincushion, p1, p2 for a lens that sits a little crooked).
"""
import json
import math
from pathlib import Path

import cv2
import numpy as np

LENS_FILE = Path(__file__).resolve().parent / "lens_calibration.json"


def load(size):
    """Return the measured lens for this picture size (width, height), or None."""
    try:
        lens = json.loads(LENS_FILE.read_text())
    except (OSError, ValueError):
        return None
    return lens if tuple(lens["image_size"]) == tuple(size) else None


def matrix(lens):
    width, height = lens["image_size"]
    f = lens["f_px"]
    return np.array([[f, 0, width / 2], [0, f, height / 2], [0, 0, 1.0]])


def bending(lens):
    return np.array([lens["k1"], lens["k2"], lens["p1"], lens["p2"], lens["k3"]])


def view_angle(f, width):
    """Left-to-right view angle in degrees for a focal length of f pixels."""
    return math.degrees(2 * math.atan(width / 2 / f))


def straighten_picture(picture, lens):
    """The picture as a perfect lens would see it (same size and focal length)."""
    k = matrix(lens)
    return cv2.undistort(picture, k, bending(lens), None, k)


def straighten_points(pixels, lens):
    """Pixel positions (N x 2) as a perfect lens would see them."""
    if len(pixels) == 0:
        return pixels
    k = matrix(lens)
    points = cv2.undistortPoints(np.asarray(pixels, np.float64).reshape(-1, 1, 2),
                                 k, bending(lens), P=k)
    return points.reshape(-1, 2)


def bend_points(pixels, lens):
    """The opposite: where perfect-lens pixel positions (N x 2) show in the real picture."""
    k = matrix(lens)
    pixels = np.asarray(pixels, np.float64).reshape(-1, 2)
    rays = np.column_stack((pixels, np.ones(len(pixels)))) @ np.linalg.inv(k).T
    points, _ = cv2.projectPoints(rays, np.zeros(3), np.zeros(3), k, bending(lens))
    return points.reshape(-1, 2)
