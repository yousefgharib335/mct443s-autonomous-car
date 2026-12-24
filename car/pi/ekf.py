"""Extended Kalman filter for the car's position in the lane.

State, in the lane's own frame (x along the lane, y to the left, yaw to the left):
    [x, y, yaw] of the middle of the rear axle (the driven wheels).

Predict: the wheel encoders give how far the car drove, the gyro how much it turned.
Correct: the camera measures the lane offset at a point ahead of the car, and the
         car's angle to the lane.

Why bother: the camera alone jumps now and then (glare, a shoe, a bent tape end),
and the gyro alone drifts slowly. The filter trusts each one where it is good:
the wheels and gyro over short times, the camera over long times. A camera reading
far from what the wheels and gyro expect is ignored, so a single bad picture does
not swerve the car.
"""
import math

import numpy as np


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class LaneEkf:
    # Noise, as standard deviations. Tune these on the real car.
    distance_noise = 0.01     # m of travel error after 1 m (wheel slip, scale error)
    sideways_noise = 0.01     # m of sideways slip after 1 m
    heading_noise = 0.02      # rad after 1 s (gyro drift and the caster's wobble)
    camera_offset_noise = 0.01            # m
    camera_heading_noise = math.radians(2)
    start_noise = (0.01, 0.03, math.radians(5))
    gate = 4.0         # Ignore a camera reading this many standard deviations off...
    max_rejected = 8   # ...but accept it after this many in a row, so the filter can recover

    def __init__(self, view_distance):
        """view_distance: metres from the rear axle to where the camera measures the offset."""
        self.view_distance = view_distance
        self.state = None          # Unknown until the first camera reading
        self.P = np.diag(np.square(self.start_noise))
        self.rejected = 0

    def start(self, offset, heading):
        """Start from a camera reading: offset (m, car left of centre is +) and angle (rad)."""
        y = offset - self.view_distance * math.sin(heading)
        self.state = np.array([0.0, y, heading])
        self.P = np.diag(np.square(self.start_noise))
        self.rejected = 0

    def predict(self, distance, turn):
        """distance: metres the rear axle drove; turn: radians the gyro turned (left +)."""
        if self.state is None:
            return
        yaw = self.state[2] + turn / 2           # Average heading during the step
        c, s = math.cos(yaw), math.sin(yaw)
        self.state += [distance * c, distance * s, turn]
        self.state[2] = wrap(self.state[2])
        # F tells how an error in the old state carries into the new one
        F = np.array([[1, 0, -distance * s], [0, 1, distance * c], [0, 0, 1]])
        along, side = self.distance_noise ** 2 * abs(distance), self.sideways_noise ** 2 * abs(distance)
        rotate = np.array([[c, -s], [s, c]])
        Q = np.zeros((3, 3))
        Q[:2, :2] = rotate @ np.diag([along, side]) @ rotate.T
        dt = abs(distance) / 0.125 + 0.05        # Roughly the time of the step
        Q[2, 2] = self.heading_noise ** 2 * dt
        self.P = F @ self.P @ F.T + Q

    def correct(self, offset, heading):
        """Camera reading. Returns False if it was too far off and ignored."""
        if self.state is None:
            self.start(offset, heading)
            return True
        y, yaw = self.state[1], self.state[2]
        expected = np.array([y + self.view_distance * math.sin(yaw), yaw])
        H = np.array([[0, 1, self.view_distance * math.cos(yaw)],   # How the reading changes
                      [0, 0, 1]])                                  # with the state
        R = np.diag([self.camera_offset_noise ** 2, self.camera_heading_noise ** 2])
        S = H @ self.P @ H.T + R
        innovation = np.array([offset, heading]) - expected
        innovation[1] = wrap(innovation[1])
        distance = math.sqrt(innovation @ np.linalg.solve(S, innovation))
        if distance > self.gate and self.rejected < self.max_rejected:
            self.rejected += 1
            return False
        self.rejected = 0
        K = self.P @ H.T @ np.linalg.inv(S)
        self.state = self.state + K @ innovation
        self.state[2] = wrap(self.state[2])
        A = np.eye(3) - K @ H                    # Joseph form keeps P symmetric and positive
        self.P = A @ self.P @ A.T + K @ R @ K.T
        return True

    def lane_reading(self):
        """The filtered (offset, heading), in the camera's terms, for the steering law."""
        y, yaw = self.state[1], self.state[2]
        return y + self.view_distance * math.sin(yaw), yaw
