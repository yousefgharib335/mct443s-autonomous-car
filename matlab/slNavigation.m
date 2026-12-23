function [v, omega, yRef, nChanges, mode] = slNavigation( ...
    task, estimate, cameraError, cameraFound, yaw, ...
    clusters, count, newScan, sensorsFresh, reset)
%SLNAVIGATION Normal-mode Simulink wrapper for Task 1 & Task 2 controllers.
% Uses the unified task2Controller.m which already outputs current-position
% info.yReference separately from the Pure Pursuit lookahead target info.yGoal.
%
% Mode codes:
%   0 - Initializing
%   1 - Following Right / Task 1 Lane Following
%   2 - Switching Left
%   3 - Following Left
%   4 - Switching Right
%   5 - Finished
%   6 - Waiting / Safety Stop

    persistent state pCached
    if isempty(pCached) || reset
        parameters;
        pCached = p;
    end
    if reset
        state = [];
    end

    v = 0.0;
    omega = 0.0;
    yRef = 0.0;
    nChanges = 0.0;
    mode = 0.0;

    if task == 1
        if cameraFound && sensorsFresh && strcmp(pCached.poseEstimator,'ekf')
            [v, omega, state] = task1EkfController( ...
                estimate, cameraError, true, yaw, state, pCached);
            mode = 1.0;
        elseif cameraFound && sensorsFresh
            [v, omega] = task1Controller(cameraError, yaw, 0, pCached);
            mode = 1.0;
        else
            mode = 6.0;
        end
    else
        nValid = max(0, min(54, round(count)));
        if nValid > 0
            validClusters = clusters(1:nValid, :);
        else
            validClusters = zeros(0, 2);
        end
        [v, omega, state, info] = task2Controller( ...
            estimate, cameraError, logical(cameraFound), yaw, ...
            validClusters, state, pCached, logical(newScan), logical(sensorsFresh));

        nChanges = double(state.changesCompleted);
        % task2Controller.m already provides the desired
        % reference at the vehicle's current x position in info.yReference.
        yRef = double(info.yReference);

        switch state.label
            case 'initializing'
                mode = 0.0;
            case 'following_right'
                mode = 1.0;
            case 'switching_left'
                mode = 2.0;
            case 'following_left'
                mode = 3.0;
            case 'switching_right'
                mode = 4.0;
            case 'finished'
                mode = 5.0;
            otherwise
                mode = 6.0;
        end
    end

    v = double(v);
    omega = double(omega);
    yRef = double(yRef);
end
