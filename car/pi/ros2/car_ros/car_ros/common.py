"""Things every node shares: where the car's tested Python code is, and the settings
that must be the same in all nodes. The nodes reuse that code (lane_detector.py,
camera_lanes.py, ekf.py) instead of a second copy, so ROS and lane_follow.py behave alike.

Topics (all in SI units: metres, radians, seconds):
  /cmd_vel            geometry_msgs/Twist     controller -> driver: linear.x m/s, angular.z rad/s (left +)
  /wheel/ticks        sensor_msgs/JointState  driver: position = encoder counts [left, right],
                                              velocity = ticks/s [left, right]
  /imu/data           sensor_msgs/Imu         driver: yaw (orientation) and yaw rate from the gyro
  /ultrasonic/range   sensor_msgs/Range       driver: distance ahead (inf = no echo)
  /obstacle/ahead     std_msgs/Float32        obstacle detection: filtered distance (inf = none)
  /lane/measurement   std_msgs/Float32MultiArray  lane detection: [offset m (car left of the
                                              lane centre +), heading rad (car turned left +),
                                              reach m (tape seen this far ahead), tapes seen];
                                              empty = no lane in this picture
  /pose               geometry_msgs/PoseStamped   localization (EKF): x along the course,
                                              y left of the right lane's centre, yaw
  /pose/camera_lane   std_msgs/Int32          localization: lane the camera sees (0 right, 1 left), -1 none
  /controller/state   std_msgs/String         controller: idle, follow, change, finish, paused, stopped
  /controller/command std_msgs/String         you: start or stop (ros2 run car_ros command start)
"""
import sys
from pathlib import Path


def project_folder():
    """~/Desktop/auto (the folder with lane_follow.py), found from this file."""
    here = Path(__file__).resolve()
    for folder in here.parents:
        if (folder / "lane_follow.py").exists():
            return folder
    for folder in (Path("/root/auto"), Path.home() / "Desktop" / "auto"):
        if (folder / "lane_follow.py").exists():
            return folder
    raise RuntimeError("Cannot find the folder with lane_follow.py")


FOLDER = project_folder()
if str(FOLDER) not in sys.path:
    sys.path.insert(0, str(FOLDER))

TICKS_PER_M = 2000      # Encoder ticks per metre (as lane_follow.py). Measure it.
MAX_SPEED = 600         # ticks/s: above this both motors are at full power and cannot steer
CAMERA_AHEAD = 0.15     # m from the rear axle to the camera (as lane_follow.py). Measure it.
Y_MEASURE = 0.30        # m ahead of the camera where the offset is measured (lane_detector.py)
LANE_WIDTH = 0.40
