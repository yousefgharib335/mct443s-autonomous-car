function metrics = plotResults(logData, p, task)
%PLOTRESULTS Create plots, calculate validation metrics, and save a PNG.

    t = logData.time(:);
    if task == 1
        targetY = zeros(size(logData.y));
        taskName = 'Task 1 - Lane Following';
        laneChanges = 0;
    elseif task == 2
        targetY = logData.yReference(:);
        taskName = 'Task 2 - Obstacle Avoidance';
        if isfield(logData, 'laneChangesCompleted') && ~isempty(logData.laneChangesCompleted)
            laneChanges = logData.laneChangesCompleted(end);
        else
            laneChanges = 0;
        end
    else
        error('plotResults:InvalidTask', 'task must be 1 or 2.');
    end
    lateralError = logData.y(:)-targetY(:);
    finiteErrors = lateralError(isfinite(lateralError));
    if isempty(finiteErrors)
        rmse = NaN; maximumError = NaN;
    else
        rmse = sqrt(mean(finiteErrors.^2));
        maximumError = max(abs(finiteErrors));
    end

    figure('Color','w','Name',[taskName ' - Performance']);
    subplot(3,2,1);
    plot(logData.x,logData.y,'b','LineWidth',1.4); hold on; grid on;
    plot(logData.x,targetY,'r--','LineWidth',1.1);
    xlabel('X (m)'); ylabel('Y (m)'); title('Actual trajectory vs reference');
    legend('Actual','Reference','Location','best');

    subplot(3,2,2);
    plot(t,lateralError,'LineWidth',1.2); grid on;
    xlabel('Time (s)'); ylabel('Lateral error (m)'); title('Lateral tracking error');

    subplot(3,2,3);
    plot(t,rad2deg(logData.yaw),'LineWidth',1.2); grid on;
    xlabel('Time (s)'); ylabel('Heading (deg)'); title('Heading angle');

    subplot(3,2,4);
    plot(t,logData.speed,'b','LineWidth',1.2); hold on;
    if isfield(logData,'speedReference')
        plot(t,logData.speedReference,'r--','LineWidth',1.1);
        speedReference = logData.speedReference(:);
    else
        speedReference = p.vRef*ones(size(logData.speed(:)));
    end
    grid on; xlabel('Time (s)'); ylabel('Speed (m/s)');
    title('Vehicle speed tracking'); legend('Actual','Reference','Location','best');

    subplot(3,2,5);
    plot(t,logData.obstacleCount,'LineWidth',1.2); grid on;
    xlabel('Time (s)'); ylabel('Detected clusters'); title('Detected obstacles');

    subplot(3,2,6);
    plot(t,logData.wLeft,'LineWidth',1.1); hold on;
    plot(t,logData.wRight,'--','LineWidth',1.1); grid on;
    xlabel('Time (s)'); ylabel('Wheel speed (rad/s)'); title('Wheel angular velocities');
    legend('Left','Right','Location','best');

    speedError = logData.speed(:)-speedReference(:);
    speedError = speedError(isfinite(speedError));
    if isempty(speedError)
        speedRMSE = NaN; maxSpeedError = NaN;
    else
        speedRMSE = sqrt(mean(speedError.^2));
        maxSpeedError = max(abs(speedError));
    end

    metrics.RMSE_Lateral = rmse;
    metrics.RMSE_Speed = speedRMSE;
    metrics.MaxAbsSpeedError = maxSpeedError;
    metrics.MaxAbsLateralError = maximumError;
    metrics.CollisionCount = logData.collisionCount;
    metrics.BoundaryViolationCount = logData.boundaryViolationCount;
    metrics.BoundaryViolationSamples = logData.boundaryViolationSamples;
    metrics.LaneChangesCompleted = laneChanges;
    metrics.CompletionTime = t(end);
    metrics.FinalX = logData.x(end);
    metrics.FinalY = logData.y(end);
    metrics.FinalHeadingDeg = rad2deg(logData.yaw(end));
    metrics.CourseReached = metrics.FinalX >= p.trackLength-p.completionTolerance;

    if isfield(logData,'minimumObstacleClearance')
        clearances = logData.minimumObstacleClearance(isfinite(logData.minimumObstacleClearance));
        if isempty(clearances), metrics.MinimumObstacleClearance = NaN;
        else, metrics.MinimumObstacleClearance = min(clearances); end
    else
        metrics.MinimumObstacleClearance = NaN;
    end

    metrics.Success = metrics.CourseReached && metrics.CollisionCount == 0 && ...
                      metrics.BoundaryViolationCount == 0;
    if task == 1
        metrics.Success = metrics.Success && ...
            abs(metrics.FinalY) <= p.finalLateralTolerance && ...
            abs(logData.yaw(end)) <= p.finalHeadingTolerance;
    else
        metrics.Success = metrics.Success && metrics.LaneChangesCompleted == 2 && ...
            abs(metrics.FinalY-p.rightLane) <= p.laneChangeCompletionTolerance;
    end

    if ~exist(p.resultsDir,'dir'), mkdir(p.resultsDir); end
    saveas(gcf, fullfile(p.resultsDir, sprintf('task%d_performance.png',task)));

    fprintf('\n%s performance summary\n',taskName);
    fprintf('  Course reached:             %s\n', logicalText(metrics.CourseReached));
    fprintf('  Final x / y:                %.3f m / %.3f m\n', metrics.FinalX, metrics.FinalY);
    fprintf('  Lateral RMSE:               %.4f m\n', metrics.RMSE_Lateral);
    fprintf('  Maximum |lateral error|:    %.4f m\n', metrics.MaxAbsLateralError);
    fprintf('  Speed tracking RMSE:        %.4f m/s\n', metrics.RMSE_Speed);
    fprintf('  Collision events:           %d\n', metrics.CollisionCount);
    fprintf('  Boundary violation events:  %d\n', metrics.BoundaryViolationCount);
    fprintf('  Boundary violation samples: %d\n', metrics.BoundaryViolationSamples);
    fprintf('  Lane changes completed:     %d\n', metrics.LaneChangesCompleted);
    if isfinite(metrics.MinimumObstacleClearance)
        fprintf('  Minimum obstacle clearance: %.4f m\n', metrics.MinimumObstacleClearance);
    end
    fprintf('  Completion time:            %.2f s\n', metrics.CompletionTime);
    fprintf('  VALIDATION SUCCESS:         %s\n', logicalText(metrics.Success));
end

function value = logicalText(condition)
    if condition, value = 'PASS'; else, value = 'FAIL'; end
end
