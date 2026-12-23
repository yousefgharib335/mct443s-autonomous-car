# Test results

Run on 23 December 2026 in MATLAB and Simulink R2026b, at 0.15 m/s unless noted,
with the EKF, which is the default.
The Simulink model was then exported to R2024b. The exported file was run in
R2026b, not in R2024b itself.

| | Task 1 scripts | Task 1 Simulink | Task 2 scripts | Task 2 Simulink |
| --- | ---: | ---: | ---: | ---: |
| Time to 10 m | 66.67 s | 66.72 s | 67.64 s | 67.70 s |
| Lateral error, RMS | 6.9 mm | 6.9 mm | 2.2 mm | 2.0 mm |
| Smallest gap to the outer tape | 33.2 mm | 32.9 mm | 54.8 mm | 55.1 mm |
| Smallest gap to an obstacle | | | 161 mm | 163 mm |
| Lane changes | | | 2 | 2 |
| Collisions, outer tape touches | 0, 0 | 0, 0 | 0, 0 | 0, 0 |

Task 1 starts 3 cm off center, and most of its error is that start.

These runs include wheel encoder errors: the encoders read 0.2 % too far (2 cm in
10 m), plus random slip of 1.4 mm after 1 m.

| Other tests | Result |
| --- | --- |
| Task 1 from 5 cm off center, from 3 degrees off heading, and with more IMU noise | Pass |
| Task 2 with the obstacles moved to 4.5 m and 8.5 m | Pass, both lane changes start about 0.5 m later |
| Task 2 with a constant IMU error of +1, -1 and +2 degrees | Pass |
| Task 2 with the wheel encoders reading 0.6 % too far, and 0.6 % too short | Pass |
| Task 2 with the LiDAR | Pass |
| Both tasks in Simulink with a constant IMU error of 1 degree | Pass |
| Both tasks at 0.10, 0.15, 0.20 and 0.25 m/s | Pass. At 0.25 m/s: 40.0 s and 40.6 s |
| Obstacle sensor stops working during the drive | The car stops |

## Fixed gains or EKF

`compareEstimators.m` gives both methods the same sensor data in 20 runs with
different noise and compares them with the true position. Average RMS error:

| | Fixed gains | EKF |
| --- | ---: | ---: |
| Task 1 sideways | 5.8 mm | 3.2 mm |
| Task 1 heading | 0.39 degrees | 0.25 degrees |
| Task 2 sideways | 1.1 mm | 1.2 mm |
| Task 2 heading | 0.19 degrees | 0.18 degrees |

- In Task 1 both methods start with an unknown 3 cm offset. The EKF finds it faster, and that is most of its gain. Fixed gains here means the Task 2 method on Task 1 data: normally Task 1 steers without an estimate.
- In Task 2 there is no real difference. The results are alike with the IMU 1 degree off, and with IMU drift and camera noise.
- The EKF numbers come from ROS and were not tuned here. A check of 11 other settings, on separate seeds, gave no clear gain in Task 2.
- Neither method corrects the distance along the road. It is about 19 mm off at the finish.
- The car passed both tasks with each method in all 24 script runs, and once per task in Simulink.
- By default the MATLAB camera has no noise and the IMU does not drift, so this is an easier test than Gazebo.

## Limits

- **The caster does not change the motion here.** The model moves the car from its two driven wheels only, and treats the front as a free support. A version with two front wheels would give the same numbers. The Gazebo simulation is the one that models the ball.
- The car moves ideally: no wheel slip and no friction in the caster. The encoder errors are only in the readings.
- Motor values, IMU noise, encoder errors and ultrasonic noise are assumptions, not measurements of the car.
- Counting whole encoder ticks is left out. One tick is 0.5 mm and the error does not add up.
- The camera picture is a simple perspective drawing of the tape, with no lens bending, shadows or glare. The tape does not end at the finish line.
- The car body is treated as centered on the driven axle. On the real car the axle is about 6 cm behind the middle, so the front swings wider in a lane change and the real gaps are smaller. Gazebo gave about 80 mm to an obstacle.
- The wheels cross the center tape in both lane changes. The outer tape gap does not count that.
