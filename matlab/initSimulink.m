% INITSIMULINK Initialize shared parameters and sample times for MCT443s_AMR_Final.slx.
% Single source of truth: reads parameters.m from this exact folder.

projectDir = fileparts(mfilename('fullpath'));
addpath(projectDir, '-begin');

parameters;
rng(1);

% Select scenario: 1 or 2 (preserve caller-supplied taskID if already set)
if ~exist('taskID', 'var') || isempty(taskID)
    taskID = 1;
end

if taskID == 1
    initialPose = p.initialPoseTask1(:);
else
    initialPose = p.initialPoseTask2(:);
end

% Multi-rate sample times (exact match to parameters.m)
Ts       = p.Ts;              % 1/300 s (300 Hz) - Plant, PI Motors, Encoders, Estimator base
Tcamera  = 1 / p.cameraHz;    % 0.05  s (20 Hz)  - Camera & Lane Detection
Timu     = 1 / p.imuHz;       % 0.02  s (50 Hz)  - IMU
Todom    = 1 / p.odomHz;      % 1/30  s (30 Hz)  - Odometry fusion update rate
Tlidar   = 1 / p.lidarHz;     % 1/15  s (15 Hz)  - LiDAR & Obstacle Detection
Tcontrol = 1 / p.controlHz;   % 0.05  s (20 Hz)  - Navigation Controller & IK

% Vehicle and simulation constants for native Simulink blocks
r             = p.r;
b             = p.b;
vRef          = p.vRef;
Tstop         = p.Tmax;
trackLength   = p.trackLength;
sensorTimeout = p.sensorTimeout;
imuNoiseStd   = p.imuNoiseStd;
imuBias       = p.imuBias;
Kp            = p.speedKp;
Ki            = p.speedKi;
motorTau      = p.motorTimeConstant;
maxWheelSpeed = p.maxWheelSpeed;
odomSteps     = p.odomPeriodSteps;
cameraHeight  = p.cameraHeight;
cameraWidth   = p.cameraWidth;
lidarSamples  = p.lidarSamples;
maxClusters   = 54;
