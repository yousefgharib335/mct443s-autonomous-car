% MCT443s Autonomous Mobile Robot
% Parameters match the ROS 2 (Jazzy) / Gazebo simulation and the built car.
% Values labelled ASSUMPTION are MATLAB modelling choices, not ROS measurements.

p.trackLength = 10.0;          % m
p.laneWidth = 0.40;            % m, width of one lane
p.tapeWidth = 0.018;           % m, black-tape width assumption for footprint checks

% Differential-drive geometry (URDF / Gazebo)
p.r = 0.0325;                  % m, wheel radius
p.b = 0.2214;                  % m, rear wheel centre separation
p.vehicleLength = 0.306;       % m, full car length including the front sensors
p.vehicleWidth = 0.250;        % m, full car width across the tires

% Ball caster at the front, from "caster cad for ros.iam". The motion model
% treats it as a free support, so these numbers are only used to draw the car.
p.casterX = 0.087;             % m, ball centre ahead of the car centre
p.casterRadius = 0.008;        % m
p.bodyPitch = deg2rad(2.4);    % nose down, because the ball sits 6.1 mm high in the CAD

% Multi-rate simulation scheduler.
% 300 Hz is a common integer base for 20/50/30/15 Hz sensor/control rates.
p.simHz = 300;
p.Ts = 1/p.simHz;              % s, integration step (not the ROS controller period)
p.controlHz = 20;
p.controlPeriodSteps = round(p.simHz/p.controlHz);
p.cameraHz = 20;
p.cameraPeriodSteps = round(p.simHz/p.cameraHz);
p.imuHz = 50;
p.imuPeriodSteps = round(p.simHz/p.imuHz);
p.odomHz = 30;
p.odomPeriodSteps = round(p.simHz/p.odomHz);
p.lidarHz = 15;
p.lidarPeriodSteps = round(p.simHz/p.lidarHz);
p.Tmax = 120;                  % s, chosen simulation timeout (not a ROS parameter)
p.maxOmega = 0.8;              % rad/s, ROS Task 2 limit
p.vRef = 0.15;                 % m/s, ROS forward-speed default
p.Klateral = 0.9;              % ROS lane_math.py
p.Kheading = 0.5;              % ROS lane_math.py
p.lookahead = 0.22;             % m, ROS Task 2 controller

% Camera correction of the position estimate (ROS task2_controller.py).
% Applied once per camera frame while the car follows a lane.
p.cameraPositionGain = 0.025;
p.cameraHeadingGain = 0.075;   % rad per m
p.maxCameraError = 0.10;       % m
p.finishMargin = 0.08;         % m, drive past the line to cover odometry error

% Position estimate: 'ekf' (Extended Kalman Filter, ekfCorrection.m, the default
% as in ROS) or 'fixed' (the camera gains above). In Task 1, 'fixed' steers straight
% from the camera and IMU, and 'ekf' steers from the estimate.
p.poseEstimator = 'ekf';
% The EKF numbers are the ones in ROS (EkfEstimator in pose_estimators.py), not tuned here.
p.ekfInitialStd = [0.01 0.02 0.03]; % m, m, rad, how well the start pose is known
p.ekfDistanceStd = 0.004;      % m after 1 m of travel
p.ekfSidewaysStd = 0.002;      % m after 1 m of travel
p.ekfHeadingStd = 0.005;       % rad after 1 s
p.ekfCameraStd = 0.003;        % m, camera offset
p.ekfGate = 5;                 % ignore a camera reading this many standard deviations off
p.ekfMaxRejected = 10;         % but accept it after this many in a row

% Simplified closed-loop wheel-speed actuator model.
% These are tunable MATLAB assumptions; motor electrical constants were not
% present in the uploaded ROS files.
p.motorTimeConstant = 0.12;    % s, first-order wheel-speed response assumption
p.speedKp = 0.15;              % proportional PI gain (normalized speed-servo model)
p.speedKi = 0.50;              % integral PI gain
p.maxWheelSpeed = 10.0;        % rad/s, actuator saturation assumption

% Lane centres in course coordinates (positive y is the left lane)
p.rightLane = -0.20;
p.leftLane = 0.20;

% Camera parameters from gazebo.xml and lane_detector.py
p.cameraWidth = 320;
p.cameraHeight = 240;
p.cameraFOV = 0.9791;           % rad, 56 deg horizontal, the real webcam
p.darkThreshold = 70;
p.cameraRowStart = 0.65;
p.cameraRowEnd = 0.90;
p.minLaneWidthFraction = 0.20;
p.maxLaneWidthFraction = 0.85;
p.cameraMountX = 0.173;         % m, lens ahead of the car centre
p.cameraFarDistance = 0.94;     % m, floor distance from the lens at the top detection row
p.cameraNearDistance = 0.53;    % m, floor distance from the lens at the bottom detection row
p.expectedLaneWidthFraction = 0.55; % image-pair preference, synthetic-camera assumption

% IMU / encoder noise: configurable simulation assumptions
p.randomSeed = 1;              % same seed, same noise
p.cameraNoiseStd = 0;          % error of the detected lane centre, share of half the image width
p.imuNoiseStd = deg2rad(0.2);
p.imuBias = 0;
% Encoder errors, the same sizes as encoder_sim.py in ROS (0.3 % and 2 mm per
% wheel), for the average of the two wheels.
p.encoderScaleError = 0.002;   % the encoders read 0.2 % too far, like a slightly wrong wheel radius
p.encoderSlipStd = 0.0014;     % m after 1 m of travel, random slip

% Obstacle sensor for Task 2: 'ultrasonic' (the default in ROS) or 'lidar'.
p.obstacleSensor = 'ultrasonic';

% Ultrasonic (HC-SR04) parameters from task2_ultrasonic.xml and ultrasonic_sim.py.
% The sensor gives one distance, to the nearest echo in its beam, and no direction.
p.ultrasonicMountX = 0.1398;    % m
p.ultrasonicBeamAngle = 0.5236; % rad, full beam width (30 deg)
p.ultrasonicRays = 31;
p.ultrasonicMinRange = 0.02;    % m
p.ultrasonicMaxRange = 4.0;     % m
p.ultrasonicNoiseStd = 0.003;   % m
p.ultrasonicMissedRate = 0.02;  % share of pings with no echo
p.ultrasonicSwitchRange = 1.10; % m, later than the LiDAR because the wide beam
                                % reaches the next lane's obstacle beyond about 1.2 m

% LiDAR parameters from task2_lidar.xml. lidarHz also times the ultrasonic (both 15 Hz).
p.lidarMaxRange = 2.5;
p.lidarMinRange = 0.06;
p.lidarMountX = 0.185;          % m
p.lidarSamples = 161;
p.lidarMinAngle = -0.7;
p.lidarMaxAngle = 0.7;
p.lidarClusterJump = 0.12;      % m, obstacle_detector.py
p.lidarMinClusterPoints = 3;

% Task 2 parameters from task2_controller.py and two_lane.sdf
p.lidarSwitchRange = 1.83;       % m
p.switchLength = 1.45;           % m
p.obstacles = [4.0 -0.20; 8.0 0.20]; % [x y] obstacle centres
p.obstacleLength = 0.19;         % m
p.obstacleWidth = 0.18;          % m
p.obstacleHeight = 0.15;          % m
p.closeObstacleX = 0.23;
p.closeObstacleY = 0.13;
p.laneObstacleTolerance = 0.15;
p.laneChangeCompletionTolerance = 0.045;
p.headingCompletionTolerance = 0.20;
p.sensorTimeout = 0.45;

% Success checks are stricter than merely reaching x=10 m.
p.completionTolerance = 0.02;
p.finalLateralTolerance = 0.04;  % m, MATLAB validation threshold
p.finalHeadingTolerance = deg2rad(5); % MATLAB validation threshold
p.initialPoseTask1 = [0; 0.03; 0]; % baseline [x; y; heading], MATLAB test condition
p.initialPoseTask2 = [0; -0.20; 0]; % required right-lane start
p.stopOnCollision = true;

% Graphics and outputs
p.animate = true;
p.showDashboard = false;       % optional Task 2 camera/LiDAR/status dashboard
p.animationPeriodSteps = p.controlPeriodSteps;
p.resultsDir = fullfile(fileparts(mfilename('fullpath')), 'results');

lightFigures;                  % readable saved plots on a dark desktop theme
