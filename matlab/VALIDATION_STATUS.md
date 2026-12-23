# Test results

Run on 23 December 2026 in MATLAB and Simulink R2026b, at 0.15 m/s unless noted.
The Simulink model was then exported to R2024b. The exported file was run in
R2026b, not in R2024b itself.

| | Task 1 scripts | Task 1 Simulink | Task 2 scripts | Task 2 Simulink |
| --- | ---: | ---: | ---: | ---: |
| Time to 10 m | 66.67 s | 66.72 s | 67.64 s | 67.70 s |
| Lateral error, RMS | 7.2 mm | 7.2 mm | 2.3 mm | 1.3 mm |
| Smallest gap to the outer tape | 33.5 mm | 33.4 mm | 57.1 mm | 56.3 mm |
| Smallest gap to an obstacle | | | 163 mm | 165 mm |
| Lane changes | | | 2 | 2 |
| Collisions, outer tape touches | 0, 0 | 0, 0 | 0, 0 | 0, 0 |

Task 1 starts 3 cm off center, and most of its error is that start.

| Other tests | Result |
| --- | --- |
| Task 1 from 5 cm off center, from 3 degrees off heading, and with more IMU noise | Pass |
| Task 2 with the obstacles moved to 4.5 m and 8.5 m | Pass, both lane changes start about 0.5 m later |
| Task 2 with a constant IMU error of +1, -1 and +2 degrees | Pass |
| Task 2 with wheel encoder noise | Pass |
| Task 2 with the LiDAR | Pass |
| Both tasks in Simulink with a constant IMU error of 1 degree | Pass |
| Both tasks at 0.10, 0.15, 0.20 and 0.25 m/s | Pass. At 0.25 m/s: 40.0 s and 40.6 s |
| Obstacle sensor stops working during the drive | The car stops |

## Limits

- The car moves ideally: no wheel slip, and no scrubbing of the front wheels.
- Motor values, IMU noise and ultrasonic noise are assumptions, not measurements of the car.
- The camera picture is a simple perspective drawing of the tape, with no lens bending, shadows or glare. The tape does not end at the finish line.
- The car body is treated as centered on the driven axle. On the real car the axle is about 6 cm behind the middle, so the front swings wider in a lane change and the real gaps are smaller. Gazebo gave about 72 mm to an obstacle.
- The wheels cross the center tape in both lane changes. The outer tape gap does not count that.
