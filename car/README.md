# The car: MCT443s autonomous lane-following car

A Raspberry Pi 5 with a camera sees the lane tapes and decides how to steer. An ESP32
drives the two motors, reads the wheel encoders, the gyro (MPU6050) and the ultrasonic
sensor (HC-SR04), and sends those readings to the Pi over USB serial (115200 baud).

```
car/
  pi/                 everything that runs on the Pi (copy it to ~/Desktop/auto)
    lane_follow.py    Task 1: follow one lane (also two lanes), without ROS
    task2.py          Task 2: lane changes around two obstacles, without ROS
    ekf.py            Kalman filter: where the car is (x, y, yaw) from wheels, gyro and camera
    lane_detector.py  finds the tapes in a camera picture, with live camera tilt correction
    camera_lanes.py   camera program: runs the detector and records pictures for the video
    lens.py, camera_lens.py, calibrate_from_lane.py   camera calibration
    make_video.py     makes the run video from the recorded pictures
    web_view.py, camera_view.py   camera in a web browser (the Pi has no screen)
    start_stop.py     the first simple start/stop program
    lane_calibration.json, lens_calibration.json, lane_center.json   current calibrations
    ros2/car_ros/     the ROS 2 package (5 nodes), see below
    ros2/car.sh       runs the ROS 2 car
    bench/            simulator: a fake ESP32 and course, to test without motors
    ros2_node_graph.png
  esp32/
    lane_follow_v2/   ESP32 sketch for Task 1 (speed and gyro turn control)
    task2_ultrasonic/ the same plus the ultrasonic sensor; works for Task 1 and Task 2
  ros_link/           old link code, replaced by pi/ros2/car_ros (see ros_link/README.md)
```

## The ESP32

Upload `esp32/task2_ultrasonic/task2_ultrasonic.ino` with the Arduino IDE (board: ESP32
Dev Module, library Adafruit MPU6050). It works for both tasks.

The Pi sends one command line, repeated at least every 300 ms (otherwise the motors stop):
`V <speed ticks/s> <turn deg/s>` (left turn is positive). The ESP32 sends:

- `T,time_ms,left_count,right_count,left_speed,right_speed,yaw,yaw_rate,left_pwm,right_pwm` every 50 ms
- `U,time_ms,distance_cm` after each ultrasonic reading (-1 = no echo)

### Pins

| Part | Signal | ESP32 pin |
|---|---|---|
| MPU6050 (I2C, address 0x68) | SDA / SCL | 16 / 17 |
| Left motor (driver) | ENA / IN1 / IN2 | 21 / 26 / 27 |
| Right motor (driver) | ENB / IN3 / IN4 | 22 / 18 / 19 |
| Left encoder | A / B | 32 / 33 |
| Right encoder | A / B | 25 / 23 |
| HC-SR04 ultrasonic (5 V) | TRIG | 13 |
| HC-SR04 ultrasonic | ECHO, through a voltage divider to 3.3 V | 34 (input only) |

The motors can do about 760 ticks/s. Above about 600 both motors are at full power and
the car cannot steer any more, so all programs limit the speed to 600.

## Running without ROS

```
cd ~/Desktop/auto
python3 lane_follow.py --lanes 1 --speed 400     # Task 1
python3 task2.py                                 # Task 2 (default speed 250)
```

Type `start`, `stop` or `quit`. Closing the window or SSH also stops the car. Each run
saves a log in `logs/` and a video made from the camera pictures.

## Running with ROS 2

The Pi runs Ubuntu 26.10, which has no ROS 2 packages, so ROS 2 Jazzy runs in a Docker
container. Create it once:

```
docker run -d --name ros2_car --network host --ipc host \
  -v /dev:/dev --device-cgroup-rule='c 188:* rmw' --device-cgroup-rule='c 81:* rmw' \
  -v ~/Desktop/auto:/root/auto -v /dev/shm:/dev/shm \
  ros:jazzy-ros-base sleep infinity
docker exec ros2_car bash -c "apt-get update && apt-get install -y python3-opencv graphviz"
docker exec ros2_car bash -c "mkdir -p /root/car_ws/src && ln -s /root/auto/ros2/car_ros /root/car_ws/src/car_ros"
./ros2/car.sh build
```

Then:

```
./ros2/car.sh task1 [speed]     # start all nodes for Task 1 (default 400)
./ros2/car.sh task2 [speed]     # start all nodes for Task 2 (default 250)
```

Type `start`, `stop` or `quit` in the same window. From a second window,
`./ros2/car.sh start` and `./ros2/car.sh stop` do the same. `nodes` and `topics` list
what runs, and `graph` saves `ros2_node_graph.png`. The car stops on stop, quit, Ctrl+C,
or when the window or SSH connection closes.

### Nodes

| Node | Does | Publishes |
|---|---|---|
| robot_driver | talks to the ESP32 over serial | /wheel/ticks, /imu/data, /ultrasonic/range |
| lane_detection | camera and tape detection | /lane/measurement |
| obstacle_detection (Task 2) | median of the last 3 ultrasonic readings | /obstacle/ahead |
| localization | Kalman filter: x, y, yaw | /pose, /pose/camera_lane |
| motion_controller | lane following, lane changes, all stop rules | /cmd_vel, /controller/state |

`console` (the keyboard) and `command` (second window) publish /controller/command.
The full topic list with units is at the top of `ros2/car_ros/car_ros/common.py`.

## Testing without motors

`bench/course_sim.py` pretends to be the ESP32 on a fake serial port and drives a
simulated car on the course with obstacles. `bench/run_task2.sh` runs task2.py on it;
`bench/ros_bench.sh` and `bench/ros_bench_task1.sh` run the ROS nodes on it inside the
container. The ROS tests use `ROS_DOMAIN_ID=42`, so they can never reach the real car.
