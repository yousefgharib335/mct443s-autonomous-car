"""Stands in for camera_lanes.py --lanes 1 --pi: reads the true pose and prints LANE
lines for the lane whose two tapes it sees, like the real one-lane detector."""
import math, os, random, sys, time
S = os.path.dirname(os.path.abspath(__file__))
VIEW_FROM_CAMERA = 0.30; CAMERA_AHEAD = float(os.environ.get("CAM", 0.17)); HALF_FOV = math.radians(28)
TAPES = [-0.20, 0.20, 0.60]; END_X = 10.0
random.seed(2); locked = None
while True:
    time.sleep(0.09)
    try:
        x, y, yaw = map(float, open(os.path.join(S, "pose.txt")).read().split())
    except (OSError, ValueError):
        continue
    cx, cy = x + CAMERA_AHEAD * math.cos(yaw), y + CAMERA_AHEAD * math.sin(yaw)
    def visible(tape):          # seen over a stretch 0.35 to 0.75 m ahead of the camera
        n = 0
        for f in (0.35, 0.5, 0.65, 0.75):
            px, py = cx + f * math.cos(yaw), tape          # roughly: point on the tape level with f
            px = cx + f
            dx, dy = px - cx, py - cy
            ang = math.atan2(dy, dx) - yaw
            n += abs(ang) < HALF_FOV and px < END_X
        return n >= 2
    vx, vy = cx + VIEW_FROM_CAMERA * math.cos(yaw), cy + VIEW_FROM_CAMERA * math.sin(yaw)
    lanes = [(TAPES[i] + TAPES[i + 1]) / 2 for i in range(2)]
    options = [i for i in range(2) if visible(TAPES[i]) and visible(TAPES[i + 1])]
    if locked not in options:                          # search: the lane nearest the camera
        locked = min(options, key=lambda i: abs(lanes[i] - vy)) if options and \
            min(abs(lanes[i] - vy) for i in options) < 0.30 else None
    if locked is None or abs(yaw) > math.radians(31):
        print(f"LANE {time.time():.3f} none", flush=True); continue
    offset = lanes[locked] - vy + random.gauss(0, 0.005)   # lane centre minus car, right +
    heading = -yaw + random.gauss(0, math.radians(1))      # lane direction, right +
    reach = min(0.80, END_X - cx)
    if reach < 0.25:
        print(f"LANE {time.time():.3f} none", flush=True); continue
    print(f"LANE {time.time():.3f} {-offset:.4f} {-heading:.4f} {reach:.3f} 2", flush=True)
