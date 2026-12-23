function [logData, metrics, p] = runTask1(parameterOverrides)
%RUNTASK1 Camera-based lane following with IMU heading feedback.
% Optional scalar struct overrides make repeatable robustness tests possible.
    if nargin < 1, parameterOverrides = struct(); end
    projectDir = fileparts(mfilename('fullpath'));
    addpath(projectDir);
    parameters;
    p = applyParameterOverrides(p, parameterOverrides);
rng(p.randomSeed);                                  % reproducible sensor noise
if ~exist(p.resultsDir, 'dir'), mkdir(p.resultsDir); end

pose = p.initialPoseTask1(:);             % [x; y; heading], configurable test condition
referenceYaw = 0;
createTrack(1, p);
ax = gca; hold(ax, 'on');
[robotX, robotY] = vehicleFootprintVertices(pose, p.vehicleLength, p.vehicleWidth);
robot = patch(ax, robotX, robotY, [0.20 0.45 0.85], ...
    'EdgeColor', [0.05 0.15 0.35], 'LineWidth', 1.1);
trajectory = animatedline(ax, 'Color', 'b', 'LineWidth', 1.5);

N = ceil(p.Tmax/p.Ts);
logData = initialiseTask1Log(N, pose);

% Sensor values and controller references are held between scheduled updates.
cameraError = 0; cameraFound = false;
yawMeasured = imuSensor(pose(3), p);
vCommand = 0; omegaCommand = 0;
wLeftReference = 0; wRightReference = 0;
wLeft = 0; wRight = 0;
iLeft = 0; iRight = 0;
boundaryWasViolated = false;
useEkf = strcmp(p.poseEstimator,'ekf');    % then the pose estimate steers the car
estimate = [pose(1:2); 0]; ekfState = []; distance = 0;

for k = 1:N
    simulationTime = (k-1)*p.Ts;

    if mod(k-1, p.cameraPeriodSteps) == 0
        imageGray = cameraSensor(pose, p, 1);
        [cameraError, cameraFound] = laneDetection(imageGray, p);
    end
    if mod(k-1, p.imuPeriodSteps) == 0
        yawMeasured = imuSensor(pose(3), p);
    end

    if mod(k-1, p.controlPeriodSteps) == 0
        if cameraFound && useEkf
            [vCommand, omegaCommand, ekfState] = task1EkfController( ...
                estimate, cameraError, cameraFound, yawMeasured, ekfState, p);
        elseif cameraFound
            [vCommand, omegaCommand] = task1Controller( ...
                cameraError, yawMeasured, referenceYaw, p);
        else
            vCommand = 0;
            omegaCommand = 0;             % safe stop if lane markings are lost
        end
        wRightReference = (vCommand+p.b*omegaCommand/2)/p.r;
        wLeftReference  = (vCommand-p.b*omegaCommand/2)/p.r;
    end

    [wLeft, iLeft] = wheelSpeedPI(wLeftReference, wLeft, iLeft, p);
    [wRight, iRight] = wheelSpeedPI(wRightReference, wRight, iRight, p);
    pose = vehicleModel(pose, wLeft, wRight, p);
    actualSpeed = p.r*(wRight+wLeft)/2;
    actualYawRate = p.r*(wRight-wLeft)/p.b;
    distance = distance+actualSpeed*p.Ts;
    if useEkf && mod(k, p.odomPeriodSteps) == 0
        estimate = stateEstimation(estimate, distance, yawMeasured, p);
        distance = 0;
    end

    [boundaryNow, ~, boundaryClearance] = trackBoundaryCheck(pose, 1, p);
    if boundaryNow && ~boundaryWasViolated
        logData.boundaryViolationCount = logData.boundaryViolationCount+1;
    end
    if boundaryNow
        logData.boundaryViolationSamples = logData.boundaryViolationSamples+1;
    end
    boundaryWasViolated = boundaryNow;

    idx = k+1;
    logData.time(idx) = simulationTime+p.Ts;
    logData.x(idx) = pose(1); logData.y(idx) = pose(2);
    logData.yaw(idx) = pose(3); logData.speed(idx) = actualSpeed;
    logData.omega(idx) = actualYawRate;
    logData.speedReference(idx) = p.r*(wRightReference+wLeftReference)/2;
    logData.cameraError(idx) = cameraError;
    logData.cameraFound(idx) = cameraFound;
    logData.obstacleCount(idx) = 0;
    logData.wLeft(idx) = wLeft; logData.wRight(idx) = wRight;
    logData.yReference(idx) = 0;
    if ~isempty(ekfState)
        logData.estimateX(idx) = ekfState.pose(1); logData.estimateY(idx) = ekfState.pose(2);
        logData.estimateYaw(idx) = ekfState.pose(3);
    end
    logData.boundaryClearance(idx) = boundaryClearance;

    if p.animate && mod(k, p.animationPeriodSteps) == 0
        addpoints(trajectory, pose(1), pose(2));
        [robotX, robotY] = vehicleFootprintVertices(pose, p.vehicleLength, p.vehicleWidth);
        set(robot, 'XData', robotX, 'YData', robotY);
        drawnow limitrate;
    end
    if pose(1) >= p.trackLength
        break;
    end
end

logData = trimTask1Log(logData, idx);
logData.collisionCount = 0;
save(fullfile(p.resultsDir, 'task1_results.mat'), 'logData', 'p');
metrics = plotResults(logData, p, 1);
save(fullfile(p.resultsDir, 'task1_metrics.mat'), 'metrics');
fprintf('\nTask 1 files saved in: %s\n', p.resultsDir);
end

function logData = initialiseTask1Log(N, pose)
    logData.time = zeros(N+1,1);
    logData.x = zeros(N+1,1); logData.y = zeros(N+1,1);
    logData.yaw = zeros(N+1,1); logData.speed = zeros(N+1,1);
    logData.omega = zeros(N+1,1); logData.cameraError = zeros(N+1,1);
    logData.speedReference = zeros(N+1,1);
    logData.cameraFound = false(N+1,1); logData.obstacleCount = zeros(N+1,1);
    logData.wLeft = zeros(N+1,1); logData.wRight = zeros(N+1,1);
    logData.yReference = zeros(N+1,1);
    logData.estimateX = nan(N+1,1); logData.estimateY = nan(N+1,1); % filled with the EKF only
    logData.estimateYaw = nan(N+1,1);
    logData.boundaryClearance = zeros(N+1,1);
    logData.x(1) = pose(1); logData.y(1) = pose(2); logData.yaw(1) = pose(3);
    logData.collisionCount = 0;
    logData.boundaryViolationCount = 0;
    logData.boundaryViolationSamples = 0;
end

function logData = trimTask1Log(logData, lastIndex)
    fields = fieldnames(logData);
    for i = 1:numel(fields)
        value = logData.(fields{i});
        if (isnumeric(value) || islogical(value)) && isvector(value) && numel(value)>1
            logData.(fields{i}) = value(1:lastIndex);
        end
    end
end
