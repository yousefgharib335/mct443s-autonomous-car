# Simulation results, caster version, 23 December 2026

One recorded run of each task in Gazebo with ROS 2 Jazzy, at 0.15 m/s with
sensor and encoder noise on. The position estimate comes from the EKF, the
default method. Task 1 started 2 cm off center and 0.02 rad
(1.1 degrees) off heading, to show the correction. Both runs passed.

| | Task 1 | Task 2 |
| --- | ---: | ---: |
| Time to the 10 m line | 66.85 s | 67.7 s |
| Smallest gap from a tire or the caster to an outer tape | 46.8 mm | 64.0 mm |
| Distance from the lane center, RMS | 4.7 mm | |
| Distance from the lane center, largest (the start offset) | 20.0 mm | |
| Smallest gap to an obstacle | | 48.5 mm |
| Largest error of the position estimate, along the track | 28.3 mm | 8.7 mm |
| Largest error of the position estimate, sideways | 20.0 mm | 28.2 mm |

The estimate errors are up to the 10 m line. The sideways 20.0 mm in Task 1 is the start
offset, because the EKF assumes a centered start.

## EKF compared with the fixed-gain method

![Errors of the EKF and the fixed-gain method](plots/ekf_comparison.png)

Both methods were given the same recorded sensor data, two runs of Task 1 and three of
Task 2, and compared with Gazebo's true position. These are the average RMS errors:

| | Fixed gains | Fixed gains, rear axle correction | EKF |
| --- | ---: | ---: | ---: |
| Task 1, sideways | 4.8 mm | 4.9 mm | 2.4 mm |
| Task 1, heading | 0.61 degrees | 0.60 degrees | 0.34 degrees |
| Task 2, sideways | 14.8 mm | 10.3 mm | 7.7 mm |
| Task 2, heading | 0.92 degrees | 0.92 degrees | 0.79 degrees |

- The fixed-gain method treats the car's base point as if it were on the rear axle. The
  middle column corrects that, so the rest of the EKF's gain comes from the filter.
- One EKF setting, the heading noise, was tuned on the Task 2 run with seed 1.
- In Task 1, the fixed-gain option of the simulation steers without a position
  estimate. The numbers here apply its Task 2 method to the Task 1 data.
- Neither method corrects the distance along the track.
- The top two panels show the Task 2 run with seed 2.

## Files

- `video/`: each run from behind the car, with the car's own camera, the live
  values and a map. The follow camera was added only for the recording and the
  car does not use it.
- `plots/`: figures for the report.
- `data/ekf_comparison/`: the errors of each method in each compared run, and
  `summary.csv`. The rear axle correction is `fixed_gain_rear_axle`.
- `data/`: the recorded values as CSV, one file per topic. `t` is simulation
  time in seconds. Positions are in m and angles in rad. `results.json` has
  the scores.
- `node_communication/`: the node graph drawn by `rqt_graph`, and which node
  sends each topic to which node, with rates and sample messages. Recorded in
  separate runs while the car was driving.

## Read the plots with care

- Wheel odometry has encoder errors added. They are drawn at random on each run
  and were 0.56% and -0.09% in Task 1, and -0.01% and 0.28% in Task 2, left and
  right wheel.
  Their usual size is 0.3% per wheel, which is an estimate for a calibrated
  car and not measured on the real one.
- Errors are measured against Gazebo's true position, which the car never uses.
- The wheels cross the shared center tape in both lane changes of Task 2. The
  tape gap above is for the outer tapes only.
- The gyro noise and drift are estimates for this type of sensor.
