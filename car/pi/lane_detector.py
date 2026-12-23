"""Find the black tape lines in a camera frame and measure the lanes.

How it works:
1. In each image row, find narrow spots that are darker than the floor beside
   them. Comparing with the floor nearby keeps this working when the light changes.
2. Use the calibration to turn those spots into metres on the floor.
3. The lines are parallel and one lane width apart. Try every heading and
   position, and keep the one where the most spots fall on the lines.
4. Fit the lines through those spots to get the exact position and heading.

Floor coordinates: x is to the right, y is forward, in metres.
"""
import json
import math

import cv2
import numpy as np

import lens

LANE_WIDTH = 0.40       # Metres between two lines
MIN_CONTRAST = 0.40     # Tape is at least 40% darker than the floor beside it (tile joints are only 25-35%)
MAX_LINE_PIXELS = 45    # Wider dark areas are not tape
# Part of the floor that is used, metres in front of the camera (lane_calibration.json).
# Only the near floor: far away each image row covers many cm, and furniture is there.
Y_MIN, Y_MAX = 0.05, 0.80
Y_MEASURE = 0.30        # The lane offset is measured at this distance
MAX_SLOPE = 0.60        # Largest heading, about 31 degrees
TOLERANCE = 0.06        # Metres, a spot this close to a line belongs to it
MIN_ROWS = 10           # A line must be seen in at least this many rows
MAX_JUMP = 0.15         # Largest sideways change between two frames
MAX_SLOPE_JUMP = 0.10   # Largest heading change between two frames, about 6 degrees.
                        # The car cannot turn faster, so a bigger jump is a wrong match
MAX_SPREAD = 12     # deg: two tapes seen more out of parallel than this = camera moved
MIN_ON_LINES = 0.65     # This share of all dark spots must lie on the lines. Less means
                        # the picture is full of other dark things (sofa, shoes), not a lane


def dark_mask(frame):
    """True where a pixel is clearly darker than the floor beside it (tape)."""
    gray = cv2.GaussianBlur(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), (3, 3), 0)
    # Closing removes narrow dark things, which leaves the floor brightness
    kernel = np.ones((1, MAX_LINE_PIXELS), np.uint8)
    floor = cv2.morphologyEx(gray, cv2.MORPH_CLOSE, kernel).astype(np.float32)
    return (floor - gray) > MIN_CONTRAST * np.maximum(floor, 30)


class LaneDetector:
    def __init__(self, calibration_file, lanes):
        with open(calibration_file, encoding="utf-8") as file:
            config = json.load(file)
        self.h = np.array(config["pixel_to_ground_m"], dtype=np.float64)
        self.h_back = np.linalg.inv(self.h)
        self.image_size = tuple(config["image_size"])
        self.reference_x = config["reference_x_m"]  # x of the car's centre line
        self.lens = config.get("lens")  # Measured lens, or None for a perfect lens
        self.lanes = lanes          # 1 = two lines, 2 = three lines
        self.previous = None        # x of the left line in the last good frame
        self.previous_slope = None  # and its slope
        self.missed = 0
        self.not_parallel = False   # True when the tapes looked out of parallel

    # ---------- Steps 1 and 2 ----------

    def find_spots(self, frame):
        """Return floor points (x, y) and the image row of each dark spot."""
        dark = dark_mask(frame)
        pixels = []
        height, width = dark.shape
        for row in range(0, height, 2):
            edges = np.flatnonzero(np.diff(np.concatenate(([0], dark[row], [0]))))
            for start, end in zip(edges[::2], edges[1::2]):
                # Spots cut off by the image edge have no clear centre
                if end - start >= 3 and start > 0 and end < width:
                    pixels.append(((start + end - 1) / 2, row))
        if not pixels:
            return np.empty((0, 2)), np.empty(0)

        pixels = np.array(pixels, dtype=np.float64)
        straight = lens.straighten_points(pixels, self.lens) if self.lens else pixels
        points = np.column_stack((straight, np.ones(len(straight)))) @ self.h.T
        # Rows above the horizon come out with the other sign
        below_horizon = points[:, 2] * self.floor_sign() > 1e-6
        points, pixels = points[below_horizon], pixels[below_horizon]
        points = points[:, :2] / points[:, 2:]
        use = (points[:, 1] > Y_MIN) & (points[:, 1] < Y_MAX) & (abs(points[:, 0]) < 1.5)
        return points[use], pixels[use, 1]

    def floor_sign(self):
        """Sign of the projection for the bottom of the image, which is floor."""
        width, height = self.image_size
        return np.sign(self.h[2] @ [width / 2, height - 1, 1])

    # ---------- Step 3 ----------

    def search(self, points):
        """Return (left line x at y=0, slope) with the most spots on the lines."""
        step = 0.01
        bins = np.arange(-2.5, 2.5, step)
        shift = int(round(LANE_WIDTH / step))
        lines = self.lanes + 1
        best = None

        for slope in np.arange(-MAX_SLOPE, MAX_SLOPE + 0.001, 0.02):
            if self.previous is not None and abs(slope - self.previous_slope) > MAX_SLOPE_JUMP:
                continue
            x0 = points[:, 0] - slope * points[:, 1]
            votes = np.histogram(x0, bins)[0]
            votes = np.convolve(votes, np.ones(9), "same")  # Allow +-4.5 cm
            total = np.zeros(len(votes) - shift * self.lanes)
            seen = np.zeros(len(total), dtype=int)
            for i in range(lines):
                part = votes[i * shift:i * shift + len(total)]
                total += np.where(part >= MIN_ROWS, part, 0)
                seen += part >= MIN_ROWS

            left_x = bins[:len(total)] + step / 2
            # One tape is enough only while tracking: then we know from the last
            # picture which tape it is. A new search needs two tapes.
            allowed = seen >= (1 if self.previous is not None else 2)
            if self.previous is not None:
                allowed &= abs(left_x - self.previous) < MAX_JUMP
            elif self.lanes == 2:
                allowed &= seen == 3  # Two of three lines could be either pair
            else:
                # Prefer the lane the car is in
                allowed &= abs(left_x + LANE_WIDTH / 2 - self.reference_x) < 0.30
            if not allowed.any():
                continue

            index = np.argmax(np.where(allowed, total, -1))
            if best is None or total[index] > best[0]:
                best = (total[index], left_x[index], slope)
        return None if best is None else best[1:]

    # ---------- Step 4 ----------

    def fit(self, points, left_x, slope):
        """Least squares fit of parallel lines that are one lane width apart."""
        for _ in range(3):
            x0 = points[:, 0] - slope * points[:, 1] - left_x
            number = np.clip(np.round(x0 / LANE_WIDTH), 0, self.lanes)
            near = abs(x0 - number * LANE_WIDTH) < TOLERANCE
            if near.sum() < 2 * MIN_ROWS:
                return None
            a = np.column_stack((np.ones(near.sum()), points[near, 1]))
            b = points[near, 0] - number[near] * LANE_WIDTH
            # Every line counts equally, however many spots it has
            counts = np.bincount(number[near].astype(int), minlength=self.lanes + 1)
            weight = 1 / np.sqrt(counts[number[near].astype(int)])
            left_x, slope = np.linalg.lstsq(a * weight[:, None], b * weight, rcond=None)[0]
        if near.mean() < MIN_ON_LINES:
            return None
        # A real car cannot turn this much between two pictures, so it is a wrong fit
        if self.previous is not None and abs(slope - self.previous_slope) > MAX_SLOPE_JUMP:
            return None
        seen = [int((number[near] == i).sum()) >= MIN_ROWS for i in range(self.lanes + 1)]
        # The tapes are parallel. If each one fitted alone points a different way, the
        # calibration no longer fits the camera (it moved), so the heading would be wrong.
        angles = []
        for i in range(self.lanes + 1):
            mine = near & (number == i)
            if seen[i] and np.ptp(points[mine, 1]) > 0.1:
                angles.append(math.degrees(math.atan(np.polyfit(points[mine, 1], points[mine, 0], 1)[0])))
        self.not_parallel = len(angles) >= 2 and max(angles) - min(angles) > MAX_SPREAD
        if self.not_parallel:
            return None
        reach = points[near, 1].max()   # How far ahead the tape is still seen
        needed = 1 if self.previous is not None else 2
        return (left_x, slope, seen, reach) if sum(seen) >= needed else None

    def detect(self, frame):
        """Return the measured lanes, or None if the lines were not found."""
        if (frame.shape[1], frame.shape[0]) != self.image_size:
            raise ValueError(f"Camera gives {frame.shape[1]}x{frame.shape[0]}, "
                             f"but the calibration is for {self.image_size}. "
                             "Run python3 calibrate_from_lane.py")
        points, _ = self.find_spots(frame)
        found = self.search(points) if len(points) else None
        result = self.fit(points, *found) if found else None
        if result is None:
            self.missed += 1
            if self.missed > 10:
                self.previous = None  # Lost for too long, so search everywhere
            return None

        left_x, slope, seen, reach = result
        self.previous, self.previous_slope, self.missed = left_x, slope, 0
        offsets = [left_x + slope * Y_MEASURE + (i + 0.5) * LANE_WIDTH - self.reference_x
                   for i in range(self.lanes)]
        return {
            "offsets": offsets,             # Lane centre minus car, right is positive
            "heading": math.atan(slope),    # Lane direction, right is positive
            "lane": int(np.argmin(np.abs(offsets))) + 1,  # Lane the car is in
            "left_x": left_x, "slope": slope, "seen": seen,
            "reach": reach,                 # Metres ahead of the camera the tape ends or leaves view
            "lines": int(sum(seen)),        # Tapes really seen; the others are worked out
        }

    def draw(self, frame, result):
        """Draw the lines (green = seen, orange = worked out) and lane centres."""
        def pixel(x, y):
            u, v, s = self.h_back @ [x, y, 1]
            if self.lens:            # Bend it the way the lens does
                u, v = lens.bend_points([[u / s, v / s]], self.lens)[0]
                s = 1
            return int(round(u / s)), int(round(v / s))

        def line(x, color, thickness):
            # In short pieces, because the lens can bend a straight line
            ys = np.linspace(Y_MIN, Y_MAX, 9)
            points = np.array([pixel(x + result["slope"] * y, y) for y in ys], np.int32)
            cv2.polylines(frame, [points], False, color, thickness)

        for i, seen in enumerate(result["seen"]):
            line(result["left_x"] + i * LANE_WIDTH, (0, 255, 0) if seen else (0, 165, 255), 2)
        for i in range(self.lanes):
            color = (0, 255, 255) if i + 1 == result["lane"] else (255, 0, 0)
            line(result["left_x"] + (i + 0.5) * LANE_WIDTH, color, 1)
