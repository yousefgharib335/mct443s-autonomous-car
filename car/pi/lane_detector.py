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
MIN_ON_TAPE = 0.5   # share of each found line, drawn in the picture, that must lie on dark tape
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


def floor_homography(f, image_size, tilt, turn, height):
    """Pixel to floor matrix for a camera with focal length f (pixels), tilted down by
    tilt and turned right by turn (radians), height metres above the floor."""
    width, h_pixels = image_size
    forward = np.array([math.sin(turn) * math.cos(tilt), math.cos(turn) * math.cos(tilt),
                        -math.sin(tilt)])
    right_axis = np.array([math.cos(turn), -math.sin(turn), 0.0])
    down = np.cross(forward, right_axis)
    axes = np.vstack((right_axis, down, forward))
    k = np.array([[f, 0, width / 2], [0, f, h_pixels / 2], [0, 0, 1]])
    floor_to_pixel = k @ np.column_stack((axes[:, 0], axes[:, 1], axes @ [0, 0, -height]))
    pixel_to_floor = np.linalg.inv(floor_to_pixel)
    return pixel_to_floor / pixel_to_floor[2, 2]


def tapes_vanishing_point(dark, first_row, lens_data):
    """The two tapes as straight image lines, from the dark pixels below first_row.
    Returns (left line, right line, vanishing point u, v), or None if the tapes are not
    both clearly there and straight."""
    dark = dark.astype(np.uint8) * 255
    dark[:first_row] = 0
    segments = cv2.HoughLinesP(dark, 1, np.pi / 180, 40, minLineLength=40, maxLineGap=10)
    if segments is None:
        return None
    segments = segments[:, 0].astype(np.float64)
    if lens_data:                    # Straighten the ends the way the lens bends them
        ends = lens.straighten_points(segments.reshape(-1, 2), lens_data)
        segments = ends.reshape(-1, 4)
    slope = (segments[:, 3] - segments[:, 1]) / (segments[:, 2] - segments[:, 0] + 1e-9)
    lines = []
    # The left tape rises to the right in the picture (negative slope), the right one falls
    for use in ((slope < -0.2) & (slope > -3), (slope > 0.2) & (slope < 3)):
        if use.sum() < 2:
            return None
        angles = np.degrees(np.arctan2(segments[use, 3] - segments[use, 1],
                                       segments[use, 2] - segments[use, 0])) % 180
        if angles.std() > 3:         # A bent tape, or two tapes on one side
            return None
        points = np.concatenate((segments[use, :2], segments[use, 2:])).astype(np.float32)
        vx, vy, x0, y0 = cv2.fitLine(points, cv2.DIST_L2, 0, 0.01, 0.01).ravel()
        lines.append(np.cross([x0, y0, 1.0], [x0 + vx, y0 + vy, 1.0]))
    vp = np.cross(lines[0], lines[1])
    if abs(vp[2]) < 1e-9:
        return None
    return lines[0], lines[1], vp[0] / vp[2], vp[1] / vp[2]


class LiveTilt:
    """Corrects the camera's tilt and height while driving, from the tapes themselves.

    The camera tilts a little when the car bumps or someone touches it, and then the
    saved calibration no longer fits. In every clear picture the two near tapes meet at
    a vanishing point; how high it is gives the tilt (whatever way the car points), and
    how wide the lane looks gives the height. Many pictures are averaged, and the values
    may move only a limited amount from the saved calibration, so a bent tape or a bad
    picture cannot pull them away. The camera's sideways turn is not learned: in one
    picture it cannot be told apart from the car pointing off the lane.
    """
    EVERY = 3            # Measure every third picture (it costs some time)
    FIRST_ROW = 0.55     # Only the lower part of the picture: the straight near tape
    GAIN = 0.10          # Each good picture moves the values this share of the way
    MAX_TILT = math.radians(6)   # Largest change from the saved tilt
    MAX_HEIGHT = 0.25            # Largest change from the saved height (share)
    MAX_JUMP = math.radians(4)   # A picture this far from the current tilt is ignored

    def __init__(self, camera, f, image_size):
        self.saved_tilt = self.tilt = math.radians(camera["tilt_deg"])
        self.saved_height = self.height = camera["height_m"]
        self.turn = math.radians(camera["turn_deg"])
        self.f, self.image_size = f, image_size
        self.count = 0
        self.used = 0                # Pictures that moved the values

    def update(self, dark, lens_data):
        """Returns True when tilt or height changed enough to rebuild the floor matrix."""
        self.count += 1
        if self.count % self.EVERY:
            return False
        width, height = self.image_size
        found = tapes_vanishing_point(dark, int(height * self.FIRST_ROW), lens_data)
        if found is None:
            return False
        left, right, vp_u, vp_v = found
        cx, cy = width / 2, height / 2
        tilt = math.atan((cy - vp_v) / self.f)
        turn = math.atan(-(vp_u - cx) * math.cos(tilt) / self.f)   # Camera and car together
        row = height - 1.0
        lane_pixels = (-(right[1] * row + right[2]) / right[0]) - (-(left[1] * row + left[2]) / left[0])
        if abs(tilt - self.tilt) > self.MAX_JUMP or abs(turn) > math.radians(15) or lane_pixels < 50:
            return False
        camera_height = (LANE_WIDTH / math.cos(turn)) * math.cos(tilt) * (row - vp_v) / lane_pixels
        if abs(camera_height / self.saved_height - 1) > 2 * self.MAX_HEIGHT:
            return False
        old = (self.tilt, self.height)
        self.tilt += self.GAIN * (tilt - self.tilt)
        self.height += self.GAIN * (camera_height - self.height)
        self.tilt = min(max(self.tilt, self.saved_tilt - self.MAX_TILT), self.saved_tilt + self.MAX_TILT)
        self.height = min(max(self.height, self.saved_height * (1 - self.MAX_HEIGHT)),
                          self.saved_height * (1 + self.MAX_HEIGHT))
        self.used += 1
        return abs(self.tilt - old[0]) > math.radians(0.02) or abs(self.height - old[1]) > 0.0005

    def matrix(self):
        return floor_homography(self.f, self.image_size, self.tilt, self.turn, self.height)


def nearest_floor(h, image_size):
    """Metres ahead of the camera where the floor shows at the bottom of the picture."""
    width, height = image_size
    x, y, s = h @ [width / 2, height - 1, 1]
    return y / s


class LaneDetector:
    def __init__(self, calibration_file, lanes, live_tilt=False):
        with open(calibration_file, encoding="utf-8") as file:
            config = json.load(file)
        self.h = np.array(config["pixel_to_ground_m"], dtype=np.float64)
        self.h_back = np.linalg.inv(self.h)
        self.image_size = tuple(config["image_size"])
        self.reference_x = config["reference_x_m"]  # x of the car's centre line
        self.lens = config.get("lens")  # Measured lens, or None for a perfect lens
        # How far ahead the camera first sees the floor (the bottom of the picture).
        # A camera tilted up sees less of the near floor, so it may look further ahead.
        self.near_y = nearest_floor(self.h, self.image_size)
        self.y_max = max(Y_MAX, self.near_y + 0.55)
        self.lanes = lanes          # 1 = two lines, 2 = three lines
        self.previous = None        # x of the left line in the last good frame
        self.previous_slope = None  # and its slope
        self.missed = 0
        self.not_parallel = False   # True when the tapes looked out of parallel
        self.off_tape = False       # True when the found lines missed the tape in the picture
        # Correct the tilt and height while driving (see LiveTilt)
        camera = config.get("camera")
        self.live = None
        if live_tilt and camera:
            f = self.lens["f_px"] if self.lens else \
                self.image_size[0] / 2 / math.tan(math.radians(camera["fov_deg"] / 2))
            self.live = LiveTilt(camera, f, self.image_size)
            self.saved_reference_x = self.reference_x

    def use_floor_matrix(self, h):
        self.h = h
        self.h_back = np.linalg.inv(h)
        self.near_y = nearest_floor(self.h, self.image_size)
        self.y_max = max(Y_MAX, self.near_y + 0.55)

    # ---------- Steps 1 and 2 ----------

    def find_spots(self, frame):
        """Return floor points (x, y) and the image row of each dark spot."""
        dark = dark_mask(frame)
        self.dark = dark            # Kept for the on-tape check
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
        use = (points[:, 1] > Y_MIN) & (points[:, 1] < self.y_max) & (abs(points[:, 0]) < 1.5)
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
        # How far ahead the tape is still seen: the shorter of the two tapes, so that a
        # dark mark past the end of one tape does not make the lane look longer
        reach = min(points[near & (number == i), 1].max() for i in range(self.lanes + 1) if seen[i]) \
            if any(seen) else points[near, 1].max()
        needed = 1 if self.previous is not None else 2
        return (left_x, slope, seen, reach) if sum(seen) >= needed else None

    def detect(self, frame):
        """Return the measured lanes, or None if the lines were not found."""
        if (frame.shape[1], frame.shape[0]) != self.image_size:
            raise ValueError(f"Camera gives {frame.shape[1]}x{frame.shape[0]}, "
                             f"but the calibration is for {self.image_size}. "
                             "Run python3 calibrate_from_lane.py")
        points, _ = self.find_spots(frame)
        if self.live and self.live.update(self.dark, self.lens):
            self.use_floor_matrix(self.live.matrix())
            # Floor distances grow with the height, so the car's centre line moves too
            self.reference_x = self.saved_reference_x * self.live.height / self.live.saved_height
            points, _ = self.find_spots(frame)
        found = self.search(points) if len(points) else None
        result = self.fit(points, *found) if found else None
        if result is None:
            self.missed += 1
            if self.missed > 10:
                self.previous = None  # Lost for too long, so search everywhere
            return None

        left_x, slope, seen, reach = result
        # Each line must lie on dark tape in the picture. If not, the calibration no
        # longer fits the camera (it moved) and the numbers would be wrong.
        self.off_tape = not self.on_tape(points, left_x, slope, seen)
        if self.off_tape:
            self.missed += 1
            if self.missed > 10:
                self.previous = None
            return None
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

    def to_pixel(self, x, y):
        """Floor point (m) to its pixel in the picture."""
        u, v, s = self.h_back @ [x, y, 1]
        if self.lens:                # Bend it the way the lens does
            return lens.bend_points([[u / s, v / s]], self.lens)[0]
        return u / s, v / s

    def on_tape(self, points, left_x, slope, seen):
        """True if every seen line lies on dark pixels for at least MIN_ON_TAPE of its
        nearest 30 cm. Only the near part is checked: past the end of the tape the line
        rightly runs on bare floor."""
        near_dark = cv2.dilate(self.dark.astype(np.uint8), np.ones((13, 13), np.uint8))
        height, width = near_dark.shape
        x0 = points[:, 0] - slope * points[:, 1] - left_x
        for i, line_seen in enumerate(seen):
            mine = points[abs(x0 - i * LANE_WIDTH) < TOLERANCE, 1]   # y of this line's spots
            if not line_seen or len(mine) == 0:
                continue
            hits = total = 0
            for y in np.linspace(mine.min(), min(mine.max(), mine.min() + 0.30), 10):
                u, v = self.to_pixel(left_x + i * LANE_WIDTH + slope * y, y)
                if 0 <= u < width and 0 <= v < height:
                    total += 1
                    hits += near_dark[int(v), int(u)] > 0
            if total >= 4 and hits < MIN_ON_TAPE * total:
                return False
        return True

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
            ys = np.linspace(max(Y_MIN, self.near_y), self.y_max, 9)
            points = np.array([pixel(x + result["slope"] * y, y) for y in ys], np.int32)
            cv2.polylines(frame, [points], False, color, thickness)

        for i, seen in enumerate(result["seen"]):
            line(result["left_x"] + i * LANE_WIDTH, (0, 255, 0) if seen else (0, 165, 255), 2)
        for i in range(self.lanes):
            color = (0, 255, 255) if i + 1 == result["lane"] else (255, 0, 0)
            line(result["left_x"] + (i + 0.5) * LANE_WIDTH, color, 1)
