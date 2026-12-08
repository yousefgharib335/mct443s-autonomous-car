import math

import numpy as np


def tape_center(gray, dark_threshold, row_start, row_end, min_width, max_width):
    """Return the center in normalized image coordinates, or None if unobserved."""
    height, width = gray.shape
    if height < 2 or width < 2:
        return None

    rows = range(int(row_start * height), int(row_end * height))
    centers = []
    for row in rows:
        dark = gray[row] <= dark_threshold
        edges = np.flatnonzero(np.diff(dark, prepend=False, append=False))
        starts, ends = edges[::2], edges[1::2]
        tape = (ends - starts >= 2) & (starts > 0) & (ends < width)
        if np.count_nonzero(tape) != 2:
            continue
        left, right = (starts[tape] + ends[tape] - 1) / 2.0
        if min_width <= (right - left) / width <= max_width:
            centers.append((left + right) / (width - 1) - 1.0)

    if len(centers) < max(3, (len(rows) + 1) // 2):
        return None
    return float(np.median(centers))


def steering(center, yaw, reference_yaw, lateral_gain, heading_gain, max_turn):
    """Combine camera error and IMU heading error into a ROS yaw rate."""
    delta = reference_yaw - yaw
    heading_error = math.atan2(math.sin(delta), math.cos(delta))
    turn = -lateral_gain * center + heading_gain * heading_error
    return min(max_turn, max(-max_turn, turn))


def quaternion_yaw(x, y, z, w):
    norm = math.hypot(x, y, z, w)
    if not math.isfinite(norm) or norm < 1e-6:
        return None
    x, y, z, w = (value / norm for value in (x, y, z, w))
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
