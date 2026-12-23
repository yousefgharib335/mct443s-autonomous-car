function [logData, metrics, p] = runTask2(parameterOverrides)
%RUNTASK2 Sensor-triggered obstacle avoidance with two lane changes.
% Optional parameter overrides support obstacle-relocation/noise tests.
    if nargin < 1, parameterOverrides = struct(); end
    projectDir = fileparts(mfilename('fullpath'));
    addpath(projectDir);
    parameters;
    p = applyParameterOverrides(p, parameterOverrides);
rng(p.randomSeed);                                  % reproducible sensor noise
if ~exist(p.resultsDir, 'dir'), mkdir(p.resultsDir); end

pose = p.initialPoseTask2(:);              % true pose; required right-lane start
estimate = pose;                          % IMU + wheel-odometry estimate
state = [];
createTrack(2, p);
ax = gca; hold(ax, 'on');
[robotX, robotY] = vehicleFootprintVertices(pose, p.vehicleLength, p.vehicleWidth);
robot = patch(ax, robotX, robotY, [0.20 0.45 0.85], ...
    'EdgeColor', [0.05 0.15 0.35], 'LineWidth', 1.1);
trajectory = animatedline(ax, 'Color', 'b', 'LineWidth', 1.5);

% Optional live perception/control dashboard (base MATLAB graphics only).
if p.showDashboard
    dashboardFigure = figure('Color','w','Name','AMR Task 2 Live Dashboard');
    dashboardCameraAxes = subplot(2,2,1,'Parent',dashboardFigure);
    initialImage = cameraSensor(pose,p,2);
    cameraHandle = imagesc(dashboardCameraAxes,initialImage);
    colormap(dashboardCameraAxes,gray(256));
    axis(dashboardCameraAxes,'image');
    title(dashboardCameraAxes,'Virtual camera - full road view');
    xlabel(dashboardCameraAxes,'Pixel'); ylabel(dashboardCameraAxes,'Pixel');

    dashboardLidarAxes = subplot(2,2,2,'Parent',dashboardFigure);
    initialScan = obstacleSensor(pose,p);
    initialLidarX = initialScan.ranges.*cos(initialScan.angles);
    initialLidarY = initialScan.ranges.*sin(initialScan.angles);
    lidarHandle = plot(dashboardLidarAxes,initialLidarX,initialLidarY,'.','MarkerSize',12);
    grid(dashboardLidarAxes,'on'); axis(dashboardLidarAxes,'equal');
    xlim(dashboardLidarAxes,[0 initialScan.rangeMax]);
    ylim(dashboardLidarAxes,[-1.2 1.2]);
    title(dashboardLidarAxes,['Obstacle sensor: ' p.obstacleSensor ' (sensor frame)']);
    xlabel(dashboardLidarAxes,'Forward (m)'); ylabel(dashboardLidarAxes,'Lateral (m)');

    dashboardStatusAxes = subplot(2,2,[3 4],'Parent',dashboardFigure);
    axis(dashboardStatusAxes,'off');
    dashboardStatusText = text(dashboardStatusAxes,0.02,0.90, ...
        'Initializing sensors...','Units','normalized','Interpreter','none','FontName','Consolas', ...
        'FontSize',12,'VerticalAlignment','top');
    title(dashboardStatusAxes,'Controller and safety status');
else
    dashboardFigure = []; cameraHandle = []; lidarHandle = [];
    dashboardStatusText = [];
end

N = ceil(p.Tmax/p.Ts);
logData = initialiseTask2Log(N, pose, p);

cameraError = 0; cameraFound = false;
yawMeasured = imuSensor(pose(3), p);
obstacleClusters = zeros(0,2);
lastCameraTime = -inf; lastImuTime = -inf;
lastOdomTime = 0; lastLidarTime = -inf; % initial pose is the t=0 odometry sample
lidarSequence = 0; lastControlLidarSequence = 0;
encoderDistanceAccumulated = 0;
vCommand = 0; omegaCommand = 0; actualSpeed = 0;
wLeftReference = 0; wRightReference = 0;
wLeft = 0; wRight = 0;
iLeft = 0; iRight = 0;
collisionWasActive = false(size(p.obstacles,1),1);
boundaryWasViolated = false;
lastIndex = 1;

for k = 1:N
    simulationTime = (k-1)*p.Ts;

    % Independent sensor schedules: 20 Hz camera, 50 Hz IMU, 30 Hz odometry,
    % and 15 Hz obstacle sensor. The controller itself runs at 20 Hz.
    if mod(k-1, p.cameraPeriodSteps) == 0
        imageGray = cameraSensor(pose, p, 2); % entire two-lane road view
        [cameraError, cameraFound] = laneDetection(imageGray, p);
        lastCameraTime = simulationTime;
        if p.showDashboard && isgraphics(cameraHandle)
            set(cameraHandle,'CData',imageGray);
        end
    end
    if mod(k-1, p.imuPeriodSteps) == 0
        yawMeasured = imuSensor(pose(3), p);
        lastImuTime = simulationTime;
    end
    if mod(k-1, p.lidarPeriodSteps) == 0
        scan = obstacleSensor(pose, p);
        obstacleClusters = obstacleDetection(scan, p);
        lastLidarTime = simulationTime;
        lidarSequence = lidarSequence+1;
        if p.showDashboard && isgraphics(lidarHandle)
            set(lidarHandle,'XData',scan.ranges.*cos(scan.angles), ...
                'YData',scan.ranges.*sin(scan.angles));
        end
    end

    if mod(k-1, p.controlPeriodSteps) == 0
        newLidarScan = lidarSequence > lastControlLidarSequence;
        lastControlLidarSequence = lidarSequence;
        % The narrow camera loses the tape for a moment in a lane change. That is
        % not a sensor failure, and task2Controller handles it with cameraFound.
        sensorsFresh = (simulationTime-lastCameraTime <= p.sensorTimeout) && ...
                       (simulationTime-lastImuTime <= p.sensorTimeout) && ...
                       (simulationTime-lastOdomTime <= p.sensorTimeout) && ...
                       (simulationTime-lastLidarTime <= p.sensorTimeout);
        [vCommand, omegaCommand, state, info] = task2Controller( ...
            estimate, cameraError, cameraFound, yawMeasured, obstacleClusters, ...
            state, p, newLidarScan, sensorsFresh);
        wRightReference = (vCommand+p.b*omegaCommand/2)/p.r;
        wLeftReference  = (vCommand-p.b*omegaCommand/2)/p.r;
        if p.showDashboard && isgraphics(dashboardStatusText)
            statusText = sprintf(['State: %s\n' ...
                'Current lane: %s\n' ...
                'Vehicle speed: %.3f m/s\n' ...
                'Reference speed: %.3f m/s\n' ...
                'Lane changes: %d / 2\n' ...
                'Collision events: %d\n' ...
                'Boundary events: %d\n' ...
                'Camera detected lane: %s'], ...
                state.label,state.lane,actualSpeed,p.r*(wRightReference+wLeftReference)/2, ...
                state.changesCompleted,logData.collisionCount, ...
                logData.boundaryViolationCount,logicalTextForDashboard(cameraFound));
            set(dashboardStatusText,'String',statusText);
            drawnow limitrate;
        end
    end

    [wLeft, iLeft] = wheelSpeedPI(wLeftReference, wLeft, iLeft, p);
    [wRight, iRight] = wheelSpeedPI(wRightReference, wRight, iRight, p);
    pose = vehicleModel(pose, wLeft, wRight, p);
    actualSpeed = p.r*(wRight+wLeft)/2;
    actualYawRate = p.r*(wRight-wLeft)/p.b;
    encoderDistanceAccumulated = encoderDistanceAccumulated+actualSpeed*p.Ts;

    % Wheel odometry is sampled at 30 Hz and fused with the latest IMU yaw.
    if mod(k, p.odomPeriodSteps) == 0
        estimate = stateEstimation(estimate, encoderDistanceAccumulated, yawMeasured, p);
        encoderDistanceAccumulated = 0;
        lastOdomTime = simulationTime+p.Ts;
    end

    [boundaryNow, ~, boundaryClearance] = trackBoundaryCheck(pose, 2, p);
    if boundaryNow && ~boundaryWasViolated
        logData.boundaryViolationCount = logData.boundaryViolationCount+1;
    end
    if boundaryNow
        logData.boundaryViolationSamples = logData.boundaryViolationSamples+1;
    end
    boundaryWasViolated = boundaryNow;

    collisionNow = false(size(p.obstacles,1),1);
    minimumClearance = inf;
    for j = 1:size(p.obstacles,1)
        obstacleCentre = p.obstacles(j,:);
        collisionNow(j) = rectanglesOverlap(pose, p.vehicleLength, p.vehicleWidth, ...
            obstacleCentre, p.obstacleLength, p.obstacleWidth);
        obstacleClearance = rectangleClearance(pose, p.vehicleLength, p.vehicleWidth, ...
            obstacleCentre, p.obstacleLength, p.obstacleWidth);
        minimumClearance = min(minimumClearance, obstacleClearance);
    end
    newCollisionEvents = collisionNow & ~collisionWasActive;
    logData.collisionCount = logData.collisionCount+sum(newCollisionEvents);
    if any(collisionNow), logData.collisionSamples = logData.collisionSamples+1; end
    collisionWasActive = collisionNow;

    idx = k+1; lastIndex = idx;
    logData.time(idx) = simulationTime+p.Ts;
    logData.x(idx) = pose(1); logData.y(idx) = pose(2);
    logData.yaw(idx) = pose(3); logData.speed(idx) = actualSpeed;
    logData.speedReference(idx) = p.r*(wRightReference+wLeftReference)/2;
    logData.omega(idx) = actualYawRate;
    logData.cameraError(idx) = cameraError;
    logData.cameraFound(idx) = cameraFound;
    logData.estimateX(idx) = info.pose(1); logData.estimateY(idx) = info.pose(2);
    logData.estimateYaw(idx) = info.pose(3);
    logData.obstacleCount(idx) = size(obstacleClusters,1);
    logData.wLeft(idx) = wLeft; logData.wRight(idx) = wRight;
    if state.changeActive
        logData.yReference(idx) = laneChangeTrajectory(pose(1), state.changeStartX, ...
            state.changeStartY, state.changeTargetY, p);
    else
        logData.yReference(idx) = state.laneCenter;
    end
    logData.laneChangesCompleted(idx) = state.changesCompleted;
    logData.stateLabel{idx} = state.label;
    logData.boundaryClearance(idx) = boundaryClearance;
    logData.minimumObstacleClearance(idx) = minimumClearance;

    if p.animate && mod(k, p.animationPeriodSteps) == 0
        addpoints(trajectory, pose(1), pose(2));
        [robotX, robotY] = vehicleFootprintVertices(pose, p.vehicleLength, p.vehicleWidth);
        set(robot, 'XData', robotX, 'YData', robotY);
        title(ax, sprintf('Task 2 - %s', state.label));
        drawnow limitrate;
    end

    if p.stopOnCollision && any(collisionNow)
        break;
    end
    if state.finished || pose(1) >= p.trackLength
        break;
    end
end

logData = trimTask2Log(logData, lastIndex);
save(fullfile(p.resultsDir, 'task2_results.mat'), 'logData', 'p');
metrics = plotResults(logData, p, 2);
save(fullfile(p.resultsDir, 'task2_metrics.mat'), 'metrics');
fprintf('\nTask 2 files saved in: %s\n', p.resultsDir);
end

function logData = initialiseTask2Log(N, pose, p)
    logData.time = zeros(N+1,1);
    logData.x = zeros(N+1,1); logData.y = zeros(N+1,1);
    logData.yaw = zeros(N+1,1); logData.speed = zeros(N+1,1);
    logData.omega = zeros(N+1,1); logData.cameraError = zeros(N+1,1);
    logData.cameraFound = false(N+1,1); logData.obstacleCount = zeros(N+1,1);
    logData.wLeft = zeros(N+1,1); logData.wRight = zeros(N+1,1);
    logData.speedReference = zeros(N+1,1);
    logData.yReference = p.rightLane*ones(N+1,1);
    logData.laneChangesCompleted = zeros(N+1,1);
    logData.stateLabel = repmat({''},N+1,1);
    logData.boundaryClearance = zeros(N+1,1);
    logData.minimumObstacleClearance = inf(N+1,1);
    logData.estimateX = pose(1)*ones(N+1,1); logData.estimateY = pose(2)*ones(N+1,1);
    logData.estimateYaw = pose(3)*ones(N+1,1);
    logData.x(1) = pose(1); logData.y(1) = pose(2); logData.yaw(1) = pose(3);
    logData.collisionCount = 0; logData.collisionSamples = 0;
    logData.boundaryViolationCount = 0;
    logData.boundaryViolationSamples = 0;
end


function value = logicalTextForDashboard(condition)
    if condition, value = 'YES'; else, value = 'NO'; end
end

function logData = trimTask2Log(logData, lastIndex)
    fields = fieldnames(logData);
    for i = 1:numel(fields)
        value = logData.(fields{i});
        if (isnumeric(value) || islogical(value)) && isvector(value) && numel(value)>1
            logData.(fields{i}) = value(1:lastIndex);
        elseif iscell(value) && isvector(value) && numel(value)>1
            logData.(fields{i}) = value(1:lastIndex);
        end
    end
end
