# MCT443s ROS 2 workspace

This workspace starts Task 1 with two ROS 2 nodes for black-tape lane detection and IMU-assisted steering. The first integration target is Ubuntu 24.04 with ROS 2 Jazzy. The controller publishes a forward velocity and yaw-rate setpoint, which a simulator or vehicle driver can consume.

## Build and launch

From `ros2_ws` in a Bash terminal with ROS 2 Jazzy, colcon and rosdep installed:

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

Launch arguments `image_topic`, `imu_topic`, `cmd_vel_topic`, and `forward_speed` let you adapt the launch to the simulator or sensor publishers. Start with the robot aligned down the straight lane. The controller captures the initial IMU heading on the first valid camera and IMU pair, then corrects toward that heading and the tape center. It publishes zero velocity on stale sensor data during normal lane following. The tape threshold, search band, and expected tape separation are startup parameters on `lane_detector` and need calibration with real or simulated images.

The Gazebo car and track use simulated wheel odometry, camera and IMU data. Physical actuation and hardware testing remain open. The `package.xml` maintainer address and license are placeholders for the team to update before sharing the package.

## Differential-drive motion equations

The two rear wheels are driven independently and the front wheels roll
freely. The [Gazebo drive configuration](src/mct443s_simulation/config/gazebo.xml)
uses a wheel radius of $r = 0.034\,\mathrm{m}$ and a center-to-center rear
track width of $b = 0.2246\,\mathrm{m}$. Let $\omega_L$ and $\omega_R$ be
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
base frame is 0.062 m ahead of this midpoint along the vehicle's forward axis.

**Velocity commands to wheels.** The `/cmd_vel` message carries $v$ in
`linear.x` and $\Omega$ in `angular.z`. The corresponding rear-wheel targets are

$$
\omega_L = \frac{v-b\Omega/2}{r},\qquad
\omega_R = \frac{v+b\Omega/2}{r}.
$$

For the 0.15 m/s straight test command, both wheel targets are 4.41 rad/s
(about 42.1 rpm).

**Wheel odometry.** For wheel angle increments $\Delta\phi_L$ and
$\Delta\phi_R$, the axle midpoint travels
$\Delta s=r(\Delta\phi_L+\Delta\phi_R)/2$ and changes heading by
$\Delta\theta=r(\Delta\phi_R-\Delta\phi_L)/b$. Task 1 uses forward progress
from wheel odometry to stop at the finish. Task 2 projects incremental wheel
travel using IMU yaw to maintain its course-relative pose estimate.

## ROS 2 node and topic diagram

The launch selects one motion controller. The LiDAR and obstacle detector are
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
    Diagnostics["Task 2 diagnostics"]

    Gazebo -->|"Gazebo Transport sensor and state data"| Bridge
    Bridge -->|"Gazebo Transport drive command"| Gazebo
    Bridge -->|"/camera/image_raw"| Lane
    Bridge -->|"/scan (Task 2)"| Obstacle
    Bridge -->|"/imu/data and /odom"| Control
    Lane -->|"/lane/center"| Control
    Obstacle -->|"/obstacles/detected"| Control
    Control -->|"/cmd_vel"| Bridge
    Control -->|"/task2/pose and /task2/state"| Diagnostics
    Bridge -->|"/joint_states and /clock"| State
    State -->|"/robot_description, /tf and /tf_static"| RViz
    Bridge -->|"/camera/image_raw, /tf and /clock"| RViz
    Bridge -->|"/sim/ground_truth"| Measure
```

Ground truth feeds the validation measurements. The driving controllers use
the camera, IMU and wheel odometry, with LiDAR detections added in Task 2.
With the simulation running, verify the connections with
`ros2 node info /lane_controller` or `ros2 node info /task2_controller`.

## Gazebo black-tape test on Ubuntu 26.04

This setup was tested on ROS 2 Lyrical with Gazebo Jetty. Task 1 uses two
10 m-long, 18 mm-wide tape strips with centerlines 40 cm apart. The
simulation pitches the optical axis 8.6 degrees downward and processes
rows 44–55% of the image. The CAD camera geometry and its mount are kept
as modeled. Calibrate the physical camera separately. The chassis and
wheel inertias are simulation estimates.

The car follows the camera lane center with IMU heading correction. Near
the finish, it holds its last visually guided heading if the tape leaves
the camera view. Wheel odometry is required for the finish and the
controller commands zero speed after 10 m of forward progress.

Build the workspace after sourcing Lyrical. The simulation uses the ROS
`ros_gz_sim` and `ros_gz_bridge` packages. This WSL installation uses a
loopback-only Zenoh router for ROS discovery.

In one Ubuntu terminal, start the router:

```bash
source /opt/ros/lyrical/setup.bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
ZENOH_CONFIG_OVERRIDE='listen/endpoints=["tcp/127.0.0.1:17447"]' \
  ros2 run rmw_zenoh_cpp rmw_zenohd
```

In a second Ubuntu terminal, launch the car, lane follower, and RViz:

```bash
cd ~/autonmous/ros2_ws
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install
source install/setup.bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export ZENOH_CONFIG_OVERRIDE='connect/endpoints=["tcp/127.0.0.1:17447"]'
ros2 launch mct443s_simulation track.launch.py lane_following:=true rviz:=true
```

Omit `rviz:=true` for headless operation. Add `gui:=true` to open the
Gazebo window. Start without `lane_following:=true` to drive from a
separate ROS node. Use the same ROS middleware and router settings in
that node's terminal. The rear wheels receive `/cmd_vel`; the front wheels
rotate freely. The simulator publishes `/camera/image_raw`,
`/camera/camera_info`, `/imu/data`, `/joint_states`, `/odom` and
`/sim/ground_truth`. Stop the launch with Ctrl+C.

### Task 1 validation

One headless Gazebo run at a commanded 0.15 m/s started with a 2 cm lateral
offset and 0.02 rad initial yaw offset. The time is simulation time from the
first forward command to the ground-truth pose crossing x = 10 m.

| Metric | Result |
| --- | ---: |
| Completion time | 66.77 s |
| Maximum lateral error, including the start offset | 19.8 mm |
| RMS lateral error | 5.9 mm |
| Wheel–tape contacts | 0 |
| Minimum wheel clearance from the tape | 43.4 mm |
| Final stop position from the start | 10.014 m |

Lateral error is the chassis center's distance from the lane centerline.
Wheel clearance was checked by projecting conservative tire bounds onto the
ground and comparing them with the tape bounds at 1,337 Gazebo ground-truth
poses. The controller used camera, IMU, and wheel odometry.

## Gazebo Task 2

Use the same Zenoh router and terminal setup as Task 1. Add the task number to
launch the two-lane course:

    ros2 launch mct443s_simulation track.launch.py task:=2 lane_following:=true rviz:=true gui:=true

The car starts in the right lane. Both lanes are 40 cm wide and 10 m long,
with a shared tape boundary. The right obstacle is at 4 m and the left obstacle
is at 8 m. These are positions in the Gazebo world. The controller begins each
lane change when LiDAR confirms an obstacle in the current lane.

| ROS 2 topic | Task 2 use |
| --- | --- |
| /scan | Forward planar LiDAR geometry as LaserScan. |
| /obstacles/detected | Cluster positions in the LiDAR frame as PoseArray. Empty messages indicate a clear scan. |
| /lane/center | Camera measurement used for steering between lane changes. |
| /task2/pose | Course-relative estimate from incremental wheel odometry and IMU yaw. |
| /task2/state | Controller state, including switching_left, switching_right, and finished. |
| /cmd_vel | Speed and steering commands to the Gazebo differential drive. |

The controller steers toward a smooth lateral path during each lane change,
then resumes camera-assisted lane keeping. The world ground-truth topic is
available for measuring performance and is independent of the controller.

### Task 2 validation

In one headless Gazebo run, the car started centered in the right lane at a
commanded 0.15 m/s. LiDAR triggered the left switch at x = 1.908 m with a
1.817 m forward range and the right switch at x = 5.906 m with a 1.812 m
forward range. The car was established in the new lane by x = 3.356 m and
x = 7.362 m, respectively.

| Metric | Result |
| --- | ---: |
| Completion time in simulation | 67.79 s |
| Final stop position from the start | 10.011 m |
| Obstacle overlap samples | 0 |
| Minimum conservative obstacle clearance | 183.9 mm |
| Outer tape contacts | 0 |
| Minimum outer tape clearance | 51.3 mm |
| Shared center tape contacts | 8 wheel crossings |

Time is measured from the first forward command to the chassis crossing x = 10 m.
Clearances and contacts were evaluated from conservative car and tire footprints
at 1,389 Gazebo ground-truth poses. Each of the four wheels crossed the shared
center tape during both lane changes.
