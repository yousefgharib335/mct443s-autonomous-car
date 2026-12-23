function [v, omega, state, info] = task2Controller(estimate, cameraError, cameraFound, ...
    yaw, obstacleClusters, state, p, newLidarScan, sensorsFresh)
%TASK2CONTROLLER Obstacle-triggered finite-state controller for Task 2.
% A lane change is initiated only after two fresh consecutive sensor readings
% identify an obstacle ahead in the currently occupied lane.

    if nargin < 8, newLidarScan = true; end
    if nargin < 9, sensorsFresh = true; end
    if isempty(state)
        state.lane = 'right';
        state.laneCenter = p.rightLane;
        state.changeActive = false;
        state.changeStartX = NaN;
        state.changeStartY = NaN;
        state.changeTargetY = NaN;
        state.changesCompleted = 0;
        state.inLaneObstacleCount = 0;
        state.finished = false;
        state.label = 'initializing';
        state.position = [estimate(1); estimate(2)];
        state.previousEstimate = estimate(:);
        state.headingCorrection = 0;
    end

    v = 0;
    omega = 0;
    % ESTIMATE holds the IMU yaw of the last odometry step; use the newest yaw.
    useCamera = sensorsFresh && cameraFound && ~state.changeActive && ~state.finished;
    [pose, state] = laneCorrection([estimate(1); estimate(2); yaw], ...
        cameraError, useCamera, state, p);
    x = pose(1);
    y = pose(2);
    yaw = pose(3);
    [sensorMountX, switchRange] = obstacleSensorSettings(p);
    info = struct('label', state.label, 'obstacleDetected', false, ...
        'lane', state.lane, 'laneCenter', state.laneCenter, ...
        'yReference', state.laneCenter, 'yGoal', state.laneCenter, ...
        'changesCompleted', state.changesCompleted, 'pose', pose);

    if x >= p.trackLength+p.finishMargin || state.finished
        state.finished = true;
        state.label = 'finished';
        info.label = state.label;
        return;
    end

    if ~sensorsFresh
        state.label = 'waiting_for_sensors';
        info.label = state.label;
        return;
    end

    % Emergency stop for a measured obstacle very close in front.
    if ~isempty(obstacleClusters)
        closeMask = obstacleClusters(:,1) > 0 & ...
                    obstacleClusters(:,1) < p.closeObstacleX & ...
                    abs(obstacleClusters(:,2)) < p.closeObstacleY;
        if any(closeMask)
            state.label = 'stopped_for_close_obstacle';
            info.label = state.label;
            return;
        end
    end

    % Check whether a detected obstacle lies ahead in the currently occupied lane.
    inLane = false;
    for i = 1:size(obstacleClusters,1)
        localX = obstacleClusters(i,1);
        localY = obstacleClusters(i,2);
        obstacleWorldY = y + (localX+sensorMountX)*sin(yaw) ...
                           + localY*cos(yaw);
        if localX > 0 && localX <= switchRange && ...
           abs(obstacleWorldY-state.laneCenter) < p.laneObstacleTolerance
            inLane = true;
            break;
        end
    end
    info.obstacleDetected = inLane;

    if newLidarScan
        if state.changeActive
            state.inLaneObstacleCount = 0;
        elseif inLane
            state.inLaneObstacleCount = state.inLaneObstacleCount+1;
        else
            state.inLaneObstacleCount = 0;
        end
    end

    % Confirm transition only after position, heading, and camera are stable.
    if state.changeActive && x >= state.changeStartX+p.switchLength && ...
       abs(y-state.changeTargetY) < p.laneChangeCompletionTolerance && ...
       abs(atan2(sin(yaw),cos(yaw))) < p.headingCompletionTolerance && cameraFound
        state.changeActive = false;
        state.changesCompleted = state.changesCompleted+1;
    end

    % Sensor-triggered lane change: no fixed x=4 m / x=8 m conditions.
    if ~state.changeActive && state.inLaneObstacleCount >= 2
        if state.changesCompleted >= 2
            state.label = 'stopped_for_extra_obstacle';
            info.label = state.label;
            return;
        end
        state.changeStartX = x;
        state.changeStartY = y;
        if strcmp(state.lane, 'right')
            state.lane = 'left';
            state.laneCenter = p.leftLane;
        else
            state.lane = 'right';
            state.laneCenter = p.rightLane;
        end
        state.changeTargetY = state.laneCenter;
        state.changeActive = true;
        state.inLaneObstacleCount = 0;
    end

    if state.changeActive
        state.label = ['switching_' state.lane];
        % Pure Pursuit uses a lookahead target, while performance evaluation
        % uses the desired path at the vehicle's current x position.
        yGoal = laneChangeTrajectory(x+p.lookahead, state.changeStartX, ...
            state.changeStartY, state.changeTargetY, p);
        yReference = laneChangeTrajectory(x, state.changeStartX, ...
            state.changeStartY, state.changeTargetY, p);
    elseif cameraFound
        state.label = ['following_' state.lane];
        yGoal = state.laneCenter;
        yReference = state.laneCenter;
    elseif state.changesCompleted == 2 && p.trackLength-x <= 0.85
        state.label = 'approaching_finish';
        yGoal = state.laneCenter;
        yReference = state.laneCenter;
    else
        state.label = 'waiting_for_lane';
        info.label = state.label;
        return;
    end

    v = p.vRef;
    omega = pursuitController(yGoal, y, yaw, v, p);
    info.label = state.label;
    info.lane = state.lane;
    info.laneCenter = state.laneCenter;
    info.yReference = yReference;
    info.yGoal = yGoal;
    info.changesCompleted = state.changesCompleted;
end
