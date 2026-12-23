# MATLAB and Simulink simulation

The optional MATLAB/Simulink part of the project. It simulates Task 1 (lane
following) and Task 2 (obstacle avoidance with two lane changes) twice: as plain
MATLAB scripts and as a Simulink model. Both use the same algorithm files.

This is the **caster version**: two driven wheels at the back and a ball caster at
the front. The caster is drawn in the videos but does not change the motion, because
this model has no front wheel physics.

Videos: [Task 1](videos/task1_matlab_caster_ekf.mp4), [Task 2](videos/task2_matlab_caster_ekf.mp4)

The position is estimated with an **Extended Kalman Filter**. The older fixed-gain
method is still available, and `results/estimator_comparison/` compares the two.

## Run it

In MATLAB, open this folder and type:

```matlab
runSanityChecks       % quick checks of the main functions
runTask1              % Task 1, scripts
runTask2              % Task 2, scripts
runTask2(struct('showDashboard',true))        % with live camera and sensor view
runTask2(struct('obstacleSensor','lidar'))    % LiDAR in place of the ultrasonic
runTask2(struct('poseEstimator','fixed'))     % fixed camera gains in place of the EKF
compareEstimators     % both methods on the same sensor data, about 7 minutes
runSimulinkTasks      % both tasks in MCT443s_AMR_Final.slx
runRobustnessTests    % start offsets, sensor errors, moved obstacles
runSpeedTests         % 0.10 to 0.25 m/s
runFinalMasterSuite   % everything, about 10 minutes
recordVideo(2)        % video of the last saved Task 2 run, about 5 minutes
```

The scripts need only MATLAB. The model needs Simulink. It is saved for R2024b,
so it opens in R2024b and later.

## How it works

| Step | File |
| --- | --- |
| Car motion, differential drive | `vehicleModel.m` |
| Wheel speed PI control and motor lag | `wheelSpeedPI.m` |
| Camera picture, and lane detection from it | `cameraSensor.m`, `laneDetection.m` |
| Heading sensor | `imuSensor.m` |
| Obstacle sensor and detection | `obstacleSensor.m`, `obstacleDetection.m` |
| Position from wheel encoders and IMU | `stateEstimation.m` |
| Camera correction of that position | `laneCorrection.m` |
| The same with an Extended Kalman Filter, the default | `ekfCorrection.m`, `task1EkfController.m` |
| Task 1 control: camera and heading | `task1Controller.m` |
| Task 2 control: states, lane change, pure pursuit | `task2Controller.m`, `pursuitController.m`, `laneChangeTrajectory.m` |
| All numbers | `parameters.m` |

In Task 2 the car changes lane after two readings in a row show an obstacle
in its lane, within 1.10 m for the ultrasonic or 1.83 m for the LiDAR. The
obstacle positions are never given to the controller. To use the LiDAR in
Simulink, set `p.obstacleSensor = 'lidar'` in `parameters.m`.

To use the fixed gains in Simulink, set `p.poseEstimator = 'fixed'` in `parameters.m`.

Results are in `results/` (scripts) and `simulink_results/` (Simulink).
`VALIDATION_STATUS.md` lists them with the limits of the model.
