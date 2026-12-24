# MCT443s autonomous car

| Folder | Contents |
| --- | --- |
| `src/` | ROS 2 Jazzy and Gazebo simulation of Task 1 and Task 2. The repository root is the colcon workspace. |
| `car/pi/` | Programs that run on the real car's Raspberry Pi: lane detection, EKF, Task 1 and Task 2, with or without ROS 2. |
| `car/pi/ros2/` | ROS 2 package `car_ros`, the five nodes that drive the real car, and the script that starts them. |
| `car/esp32/` | Arduino sketches for the real car's ESP32: motors, encoders, gyro and ultrasonic. `task2_ultrasonic` works for both tasks. |
| `car/ros_link/` | The first ROS 2 link for the real car, replaced by `car/pi/ros2/`. |
| `matlab/` | MATLAB and Simulink simulation of both tasks for the caster car with an EKF, with videos, the optional part of the project. Start with [matlab/README.md](matlab/README.md). |
| `results/` | Videos, plots, data and ROS node graphs of one recorded simulation run per task, with the caster car. |
| `cad/` | Autodesk Inventor model of the car. |
| `hardware/` | Fritzing wiring diagram that matches the ESP32 sketches, and a picture of it. It also shows the ultrasonic sensor and the power bank for the Raspberry Pi. |

The real car is described in [car/README.md](car/README.md). The rest of this
page is about the simulation. Building here builds only the simulation, because
`car/COLCON_IGNORE` keeps the car's ROS 2 package out.

This workspace starts Task 1 with two ROS 2 nodes for black-tape lane detection and IMU-assisted steering. The first integration target is Ubuntu 24.04 with ROS 2 Jazzy. The controller publishes a forward velocity and yaw-rate setpoint, which a simulator or vehicle driver can consume. In the simulation, an extended Kalman filter (EKF) estimates the car's position, see [Position estimate](#position-estimate).

## Build and launch

From the repository root in a Bash terminal with ROS 2 Jazzy, colcon and rosdep installed:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
ros2 launch mct443s_navigation lane_following.launch.py
```

In another terminal with the same environment, inspect the node graph and outputs:

```bash
ros2 node list
ros2 topic echo /lane/center
ros2 topic echo /cmd_vel
```

| Topic | Type | Role |
| --- | --- | --- |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | Forward camera frame with both tape edges visible in the configured image region. |
| `/imu/data` | `sensor_msgs/msg/Imu` | Orientation quaternion with yaw expressed in the robot heading convention. |
| `/lane/center` | `geometry_msgs/msg/PointStamped` | Stamped normalized image position. `x = 0` is the image center and positive `x` is to the right. |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Forward speed in m/s and counterclockwise yaw rate in rad/s. |

Launch arguments `image_topic`, `imu_topic`, `cmd_vel_topic`, and `forward_speed` let you adapt the launch to the simulator or sensor publishers. Start with the robot aligned down the straight lane. The controller captures the initial IMU heading on the first valid camera and IMU pair, then corrects toward that heading and the tape center. A steady camera offset slowly shifts the reference heading, which cancels gyro drift. It publishes zero velocity on stale sensor data during normal lane following. The tape threshold, search band, and expected tape separation are startup parameters on `lane_detector` and need calibration with real or simulated images.

The Gazebo car and track use simulated wheel odometry, camera and IMU data. The `package.xml` maintainer address and license are placeholders for the team to update before sharing the package.

## Differential-drive motion equations

The two rear wheels are driven independently. A ball caster at the front rolls
freely in every direction. The [Gazebo drive configuration](src/mct443s_simulation/config/gazebo.xml)
uses a wheel radius of $r = 0.0325\,\mathrm{m}$ and a center-to-center rear
track width of $b = 0.2214\,\mathrm{m}$. Let $\omega_L$ and $\omega_R$ be
the left and right rear wheel speeds in rad/s, positive for forward rolling.

**Wheel speeds to vehicle motion.** At the midpoint of the rear axle,

$$
v_L = r\omega_L,\qquad v_R = r\omega_R,\qquad
v = \frac{v_L + v_R}{2},\qquad
\dot{\theta} = \Omega = \frac{v_R-v_L}{b}.
$$

For planar pose $(x,y,\theta)$ at that midpoint, the ideal rolling model is

$$
\dot{x}=v\cos\theta,\qquad
\dot{y}=v\sin\theta,\qquad
\dot{\theta}=\Omega.
$$

Here $\theta$ is measured counterclockwise from world $+x$. A positive
$\Omega$ turns the car left. The equations assume no wheel slip. The URDF
base frame is 0.063 m ahead of this midpoint along the vehicle's forward axis.

**Velocity commands to wheels.** The `/cmd_vel` message carries $v$ in
`linear.x` and $\Omega$ in `angular.z`. The corresponding rear-wheel targets are

$$
\omega_L = \frac{v-b\Omega/2}{r},\qquad
\omega_R = \frac{v+b\Omega/2}{r}.
$$

For the 0.15 m/s straight test command, both wheel targets are 4.62 rad/s
(about 44.1 rpm).

**Wheel odometry.** For wheel angle increments $\Delta\phi_L$ and
$\Delta\phi_R$, the axle midpoint travels
$\Delta s=r(\Delta\phi_L+\Delta\phi_R)/2$ and changes heading by
$\Delta\theta=r(\Delta\phi_R-\Delta\phi_L)/b$. Task 1 uses forward progress
from wheel odometry to stop at the finish. Task 2 projects incremental wheel
travel using IMU yaw, and corrects with the camera, to maintain its course-relative pose estimate.
With the EKF, Task 1 does the same.

## ROS 2 node and topic diagram

The launch selects one motion controller. The obstacle sensor and obstacle detector are
enabled for Task 2. All labeled edges are ROS 2 topics except the two Gazebo
Transport connections between Gazebo Sim and the bridge.

```mermaid
flowchart LR
    Gazebo["Gazebo Sim<br/>Sensors, differential drive, wheel odometry"]
    Bridge["gazebo_bridge<br/>ros_gz_bridge"]
    Lane["lane_detector"]
    Obstacle["obstacle_detector<br/>Task 2"]
    Control["lane_controller (Task 1)<br/>or task2_controller (Task 2)"]
    State["robot_state_publisher"]
    RViz["RViz (optional)"]
    Measure["Validation subscriber"]
    Diagnostics["Diagnostics"]

    Gazebo -->|"Gazebo Transport sensor and state data"| Bridge
    Bridge -->|"Gazebo Transport drive command"| Gazebo
    Bridge -->|"/camera/image_raw"| Lane
    Bridge -->|"/ultrasonic/rays (Task 2)"| Sonar["ultrasonic_sim"]
    Sonar -->|"/ultrasonic/range"| Obstacle
    Bridge -->|"/imu/raw"| Heading["imu_heading"]
    Heading -->|"/imu/data"| Control
    Bridge -->|"/odom/exact"| Encoder["encoder_sim"]
    Encoder -->|"/odom"| Control
    Lane -->|"/lane/center"| Control
    Obstacle -->|"/obstacles/detected"| Control
    Control -->|"/cmd_vel"| Bridge
    Control -->|"/task1/pose, or /task2/pose and /task2/state"| Diagnostics
    Bridge -->|"/joint_states and /clock"| State
    State -->|"/robot_description, /tf and /tf_static"| RViz
    Bridge -->|"/camera/image_raw, /tf and /clock"| RViz
    Bridge -->|"/sim/ground_truth"| Measure
```

Ground truth feeds the validation measurements. The driving controllers use
the camera, IMU and wheel odometry, with ultrasonic detections added in Task 2.
With the simulation running, verify the connections with
`ros2 node info /lane_controller` or `ros2 node info /task2_controller`.

## Run the simulation on ROS 2 Jazzy

Jazzy needs Ubuntu 24.04, so on this PC it runs in its own WSL named
`Ubuntu-24.04`. Open it from Windows with `wsl -d Ubuntu-24.04`, then:

```bash
cd ~/autonmous/ros2_ws    # or wherever you cloned this repository
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch mct443s_simulation track.launch.py lane_following:=true gui:=true
```

Add `rviz:=true` for RViz. Leave out `gui:=true` to run without a window.
Leave out `lane_following:=true` to drive from your own node on `/cmd_vel`.
Stop the launch with Ctrl+C.

| Launch argument | Default | Use |
| --- | --- | --- |
| `task` | `1` | `1` for lane following, `2` for lane changes. |
| `obstacle_sensor` | `ultrasonic` | Task 2 sensor, `ultrasonic` or `lidar`. |
| `camera_pitch_deg` | `15.0` | How far the camera points below horizontal. |
| `sensor_noise` | `true` | Set `false` for ideal sensors. |
| `noise_seed` | `0` | A number above 0 repeats the same encoder errors and gyro bias. `0` gives new ones on each run. |
| `estimator` | `ekf` | `ekf` or `fixed_gain`, see Position estimate. |
| `forward_speed` | `0.15` | Speed in m/s. |
| `start_y`, `start_yaw` | lane center, `0.0` | Start offset in m and rad. |

### Camera angle

The simulated lens is 7.9 cm above the floor and points 15 degrees down. This
was chosen for the simulation and is not where the CAD or the real car has it:

| | Height | Angle below horizontal |
| --- | ---: | ---: |
| Simulation | 7.9 cm | 15 degrees |
| CAD (`caster cad for ros.iam`) | 10.3 cm | 55 degrees |

`camera_pitch_deg` changes the angle, and `CAMERA_HEIGHT` in
`track.launch.py` changes the height. The launch file works out which image
rows to use and rejects an angle that cannot see both tapes. It assumes a flat
floor. The view is 56.1 degrees wide and 16:9, as measured on the real webcam.
The picture is 320x180, half the car's 640x360, so ROS does not drop frames.
Lens bending is not modeled. The webcam itself is drawn
where the CAD has it, so the picture shows it at the CAD height and angle.

From 7.9 cm and 15 degrees, this view shows both tapes from about 0.53 m ahead
of the lens. In the last 0.9 m the tape has already left the view, so the car
holds its lane with the gyro and wheel odometry. In a Task 2 run of the earlier 4 wheel car, both tapes were in
view whenever the car followed a lane. They were not both in view for parts of
each lane change, which the car drives on gyro and wheel odometry:

| Both tapes not seen | 56 degrees | 85 degrees |
| --- | ---: | ---: |
| First lane change, longest stretch | 0.67 m | 0.26 m |
| Second lane change, longest stretch | 0.54 m | 0.47 m |
| Before the finish | 0.87 m | 0.57 m |

### Car model

The model in `mct443s_description` was made from the Autodesk Inventor
assembly `caster cad for ros.iam` on 2026-12-23. It is about 31 cm long and
25 cm wide, with two driven 65 mm wheels at the back and one ball caster at the
front, 149 mm ahead of the wheels. The total mass of 1.6 kg is a guess. The
simulated ultrasonic is at the HC-SR04's place in the CAD, and its rays are level.

The caster has no swivel: its 8 mm radius ball rolls in every direction. In Gazebo it is
a real ball on a free ball joint. Friction inside the caster's cup is not
modeled. RViz shows the ball as fixed, because URDF has no ball joint.

The CAD draws the ball 6.1 mm above the bottom of the wheels, so the car rests
2.4 degrees nose down. Lowering the caster 6.1 mm on its bolts would make it
level. The simulated camera keeps its 7.9 cm and 15 degrees relative to the floor.

### Encoder noise

Gazebo's wheel odometry is exact, so the `encoder_sim` node turns it into what two
encoders would count and publishes that as `/odom`. The controllers use `/odom`.
The exact version is `/odom/exact`, and scoring uses Gazebo's true position.

| Error | Value |
| --- | --- |
| Counting in whole ticks | 374 ticks per wheel turn, 0.55 mm each |
| Constant error of each wheel, new on each run | 0.3% standard deviation |
| Random slip | 2 mm standard deviation over 1 m |

These are estimates, not measurements of the real car. The 0.3% assumes a
calibrated wheel size. A wheel size that is 1 mm wrong already gives 1.5%.
The launch prints the error it drew. Over 10 m the distance error is about
24 mm (one standard deviation), so both controllers aim 8 cm past the finish line.
`sensor_noise:=false` turns the encoder errors off too. The `/tf` pose shown in RViz is still exact.

### Position estimate

The wheels and gyro give the car's position and heading, and the camera corrects them.
`estimator` picks how much each camera reading counts. The code of both is in
[pose_estimators.py](src/mct443s_navigation/mct443s_navigation/pose_estimators.py).

| `estimator` | Method |
| --- | --- |
| `fixed_gain` | The same share of each camera error is always added to the estimate. |
| `ekf` (default) | An extended Kalman filter works out the share from how uncertain it is. |

To use the older method:

```bash
ros2 launch mct443s_simulation track.launch.py task:=2 lane_following:=true gui:=true estimator:=fixed_gain
```

The EKF state is $(x, y, \theta)$ of the rear axle midpoint. With wheel travel $d$, gyro heading
change $\Delta\theta$, lane center $y_{lane}$ and view distance $L$ ahead of the axle:

$$
x \leftarrow x + d\cos\theta,\qquad y \leftarrow y + d\sin\theta,\qquad
\theta \leftarrow \theta + \Delta\theta,\qquad
z = y - y_{lane} + L\sin\theta
$$

$z$ is how far left of the lane center the camera looks. It says nothing about $x$, so neither
method corrects the distance along the track.

In Task 1, `fixed_gain` steers straight from the camera and gyro, with no position estimate. `ekf`
steers from the filter instead and assumes the car starts centered and straight. The
filter then corrects a small start offset. It publishes `/task1/pose`.

Both methods were given the same recorded sensor data, two Task 1 runs and
three Task 2 runs, and compared with Gazebo's true position. For Task 1, `fixed_gain` here means the
Task 2 method applied to that data.

| Average RMS error of the estimate | `fixed_gain` | `ekf` |
| --- | ---: | ---: |
| Task 1 sideways | 4.8 mm | 2.4 mm |
| Task 1 heading | 0.61 degrees | 0.34 degrees |
| Task 2 sideways | 14.8 mm | 7.7 mm |
| Task 2 heading | 0.92 degrees | 0.79 degrees |

In Task 2, much of the sideways gain comes from tracking the rear axle, not from the filter. `fixed_gain`
with that change alone gives 10.3 mm. The EKF's heading noise was tuned on one of the
Task 2 runs. With the first, smaller value the EKF was no better than `fixed_gain` in heading.

The graph is [ekf_comparison.png](results/plots/ekf_comparison.png), and its data is in
`results/data/ekf_comparison/`.

### Sensor noise

The camera, gyro and obstacle sensors have Gaussian noise, and the gyro also has a bias
that changes on each run and drifts. The levels are estimates for this class
of sensor, not measurements of yours. They are in `config/gazebo.xml` and
`config/task2_lidar.xml`, and in `ultrasonic_sim.py` for the ultrasonic.

The MPU6050 has no compass, so its heading must be integrated from the gyro.
The `imu_heading` node does this. It measures the gyro bias for two seconds
at the start, so keep the car still. The car waits until this is done.

### Measure a run

In a second terminal with the same setup, start this before or just after the launch:

```bash
ros2 run mct443s_simulation measure_run.py --task 1
```

It prints the time, lane error, tape clearance and obstacle clearance from
Gazebo ground truth, and `"passed": true` when the run meets the task.

### Task 1 validation

Headless runs on Jazzy at 0.15 m/s with sensor and encoder noise, two with each method. They started
2 cm off center and 0.02 rad off heading, one to each side, with `noise_seed` 1 and 2.

| Metric | `ekf`, seed 1 | `ekf`, seed 2 | `fixed_gain`, seed 1 | `fixed_gain`, seed 2 |
| --- | ---: | ---: | ---: | ---: |
| Completion time (simulation) | 66.9 s | 66.85 s | 66.85 s | 66.9 s |
| Maximum lateral error, including the start offset | 20.0 mm | 20.0 mm | 20.0 mm | 20.0 mm |
| RMS lateral error | 5.0 mm | 4.8 mm | 6.9 mm | 6.2 mm |
| Minimum clearance from the tape | 46.8 mm | 46.8 mm | 46.8 mm | 46.8 mm |
| Final stop position from the start | 10.043 m | 10.071 m | 10.050 m | 10.074 m |

## Gazebo Task 2

Use the same terminal setup as Task 1. Add the task number to launch the
two-lane course:

    ros2 launch mct443s_simulation track.launch.py task:=2 lane_following:=true rviz:=true gui:=true

The car starts in the right lane. Both lanes are 40 cm wide and 10 m long,
with a shared tape boundary. The right obstacle is at 4 m and the left obstacle
is at 8 m. These are positions in the Gazebo world. The controller begins each
lane change when the ultrasonic sensor sees an obstacle 1.1 m ahead.

| ROS 2 topic | Task 2 use |
| --- | --- |
| /ultrasonic/range | Nearest echo as Range. It is infinite when nothing echoes. |
| /scan | LiDAR scan, only with `obstacle_sensor:=lidar`. |
| /obstacles/detected | Obstacle positions in the sensor frame as PoseArray. An ultrasonic echo is placed straight ahead. Empty messages indicate a clear scan. |
| /lane/center | Camera measurement used for steering between lane changes. |
| /task2/pose | Course-relative estimate from wheel odometry, IMU yaw and the camera. |
| /task2/state | Controller state, including switching_left, switching_right, and finished. |
| /cmd_vel | Speed and steering commands to the Gazebo differential drive. |

The controller steers toward a smooth lateral path during each lane change,
then resumes lane keeping. Between lane changes the camera corrects the
position and heading estimate, which cancels gyro drift. The world ground-truth topic is
available for measuring performance and is independent of the controller.

### Ultrasonic sensor

The simulated HC-SR04 has a 30 degree beam, a 4 m range, 3 mm noise and 2%
missed echoes. These are typical values, not measurements of yours. Like the
real sensor, it gives a distance and no direction. From the lane center its
beam reaches the other lane's obstacle beyond about 1.2 m, so the lane change
starts at 1.1 m. With an obstacle only in the other lane, the car drove past
without changing lanes in two runs. The simulation does not model weak echoes
from soft or angled surfaces.

### Task 2 validation

Headless runs on Jazzy at 0.15 m/s with sensor and encoder noise, three with each method, starting
centered in the right lane. The number is the `noise_seed`.

| Metric | `ekf` 1 | `ekf` 2 | `ekf` 3 | `fixed_gain` 1 | `fixed_gain` 2 | `fixed_gain` 3 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Completion time (simulation) | 67.8 s | 67.75 s | 67.75 s | 67.85 s | 67.9 s | 67.8 s |
| Final stop position from the start | 10.038 m | 10.062 m | 10.063 m | 10.035 m | 10.057 m | 10.072 m |
| Minimum conservative obstacle clearance | 51.0 mm | 53.7 mm | 52.7 mm | 83.3 mm | 78.2 mm | 68.9 mm |
| Minimum clearance from the outer tape | 34.9 mm | 40.0 mm | 61.3 mm | 22.6 mm | 19.6 mm | 37.9 mm |

With the EKF the car stayed further from the outer tape, but passed closer to the obstacles.

The wheels cross the shared center tape during both lane changes. The controller
aims to stop 8 cm past the finish line, to cover odometry error.
