# Simulation results, caster version, 23 December 2026

One recorded run of each task in Gazebo with ROS 2 Jazzy, at 0.15 m/s with
sensor and encoder noise on. Task 1 started 2 cm off center and 0.02 rad
(1.1 degrees) off heading, to show the correction. Both runs passed.

| | Task 1 | Task 2 |
| --- | ---: | ---: |
| Time to the 10 m line | 66.9 s | 67.75 s |
| Smallest gap from a tire or the caster to an outer tape | 46.8 mm | 56.1 mm |
| Distance from the lane center, RMS | 4.7 mm | |
| Distance from the lane center, largest (the start offset) | 20.0 mm | |
| Smallest gap to an obstacle | | 75.4 mm |
| Largest error of the position estimate, along the track | | 17.4 mm |
| Largest error of the position estimate, sideways | | 29.5 mm |

## Files

- `video/`: each run from behind the car, with the car's own camera, the live
  values and a map. The follow camera was added only for the recording and the
  car does not use it.
- `plots/`: figures for the report.
- `data/`: the recorded values as CSV, one file per topic. `t` is simulation
  time in seconds. Positions are in m and angles in rad. `results.json` has
  the scores.
- `node_communication/`: the node graph drawn by `rqt_graph`, and which node
  sends each topic to which node, with rates and sample messages. Recorded in
  separate runs while the car was driving.

## Read the plots with care

- Wheel odometry has encoder errors added. They are drawn at random on each run
  and were small in these two: at most 0.03% in Task 1 and 0.13% in Task 2.
  Their usual size is 0.3% per wheel, which is an estimate for a calibrated
  car and not measured on the real one.
- Errors are measured against Gazebo's true position, which the car never uses.
- The wheels cross the shared center tape in both lane changes of Task 2. The
  tape gap above is for the outer tapes only.
- The gyro noise and drift are estimates for this type of sensor.
