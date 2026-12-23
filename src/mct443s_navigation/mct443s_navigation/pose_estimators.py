"""Pose estimators for the car. Both predict with wheel travel and gyro heading, and correct
with the lane camera. Poses are in the course frame: x forward, y left, yaw counterclockwise.
"""
import math

import numpy as np


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class FixedGainEstimator:
    """Dead reckoning, corrected by the camera with constant gains."""

    # Corrections per camera frame. They cancel gyro drift over several seconds.
    position_gain = 0.025
    heading_gain = 0.075
    max_error = 0.10

    def __init__(self, x, y, yaw, view_distance, axle_offset=0.0):
        self.start_yaw = self.yaw = yaw
        self.view_distance = view_distance
        self.x, self.y = x, y
        self.correction = 0.0

    def set_heading(self, gyro_yaw, stamp):
        """Gyro heading in rad since the start."""
        self.yaw = wrap(gyro_yaw + self.start_yaw + self.correction)

    def move(self, distance):
        self.x += distance * math.cos(self.yaw)
        self.y += distance * math.sin(self.yaw)

    def correct(self, offset, lane_y):
        """offset is how far left of the lane center the camera's view point lies, in m."""
        expected = self.y - lane_y + self.view_distance * math.sin(self.yaw)
        error = max(-self.max_error, min(self.max_error, offset - expected))
        self.y += self.position_gain * error
        self.correction += self.heading_gain * error
        self.yaw = wrap(self.yaw + self.heading_gain * error)


class EkfEstimator:
    """Extended Kalman filter with the state [x, y, yaw] of the rear axle midpoint.

    state is the estimate and P its covariance. Q is the motion noise and R the
    camera noise. The x, y and yaw properties give the pose of base_footprint,
    axle_offset ahead of the axle.
    """

    # Standard deviations. Motion noise grows with distance or time.
    distance_noise = 0.004   # m after 1 m of travel
    sideways_noise = 0.002   # m after 1 m of travel
    heading_noise = 0.005    # rad after 1 s. Tuned: covers the drift of the gyro bias.
    camera_noise = 0.003     # m at the view point
    start_noise = (0.01, 0.02, 0.03)  # m, m, rad
    gate = 5.0  # Ignore a camera reading this many standard deviations off.
    max_rejected = 10  # Accept it anyway after this many in a row, so the filter can recover.

    def __init__(self, x, y, yaw, view_distance, axle_offset=0.0):
        self.offset = axle_offset
        self.view_distance = view_distance + axle_offset
        self.state = np.array([x - axle_offset * math.cos(yaw), y - axle_offset * math.sin(yaw), yaw])
        self.P = np.diag(np.square(self.start_noise))
        self.previous = None
        self.rejected = 0

    @property
    def yaw(self):
        return float(self.state[2])

    @property
    def x(self):
        return float(self.state[0] + self.offset * math.cos(self.state[2]))

    @property
    def y(self):
        return float(self.state[1] + self.offset * math.sin(self.state[2]))

    def set_heading(self, gyro_yaw, stamp):
        """Predict the heading from the change of the gyro heading."""
        if self.previous is not None:
            old_yaw, old_stamp = self.previous
            self.state[2] = wrap(self.state[2] + wrap(gyro_yaw - old_yaw))
            self.P[2, 2] += self.heading_noise ** 2 * max(0.0, stamp - old_stamp)
        self.previous = (gyro_yaw, stamp)

    def move(self, distance):
        """Predict the position from wheel travel along the current heading."""
        c, s = math.cos(self.state[2]), math.sin(self.state[2])
        self.state[0] += distance * c
        self.state[1] += distance * s
        # F is the Jacobian of the motion model.
        F = np.array([[1.0, 0.0, -distance * s], [0.0, 1.0, distance * c], [0.0, 0.0, 1.0]])
        V = np.array([[c, -s], [s, c], [0.0, 0.0]])
        Q = np.diag([self.distance_noise ** 2, self.sideways_noise ** 2]) * abs(distance)
        self.P = F @ self.P @ F.T + V @ Q @ V.T

    def correct(self, offset, lane_y):
        """offset is how far left of the lane center the camera's view point lies, in m."""
        expected = self.state[1] - lane_y + self.view_distance * math.sin(self.state[2])
        # H is the Jacobian of the camera model.
        H = np.array([0.0, 1.0, self.view_distance * math.cos(self.state[2])])
        R = self.camera_noise ** 2
        S = H @ self.P @ H + R
        innovation = offset - expected
        if abs(innovation) > self.gate * math.sqrt(S) and self.rejected < self.max_rejected:
            self.rejected += 1
            return
        self.rejected = 0
        K = self.P @ H / S
        self.state = self.state + K * innovation
        self.state[2] = wrap(self.state[2])
        A = np.eye(3) - np.outer(K, H)  # Joseph form, which keeps P symmetric.
        self.P = A @ self.P @ A.T + np.outer(K, K) * R


ESTIMATORS = {'fixed_gain': FixedGainEstimator, 'ekf': EkfEstimator}
