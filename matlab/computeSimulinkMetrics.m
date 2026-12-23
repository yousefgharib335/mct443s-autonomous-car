function metrics = computeSimulinkMetrics(simOut, p, taskID, verbose)
%COMPUTESIMULINKMETRICS Compute validation metrics from a Simulink SimulationOutput.
% Reports both synchronized 20 Hz control-instant lateral error and 300 Hz ZOH
% lateral error, plus speed tracking RMSE, localization RMSE, and stop reason.
    if nargin < 4
        verbose = true;
    end

    poseTS = simOut.get('poseSL');
    t = poseTS.Time(:);
    pose = squeeze(poseTS.Data);
    if size(pose, 1) == 3 && size(pose, 2) ~= 3
        pose = pose';
    elseif size(pose, 1) == 3 && size(pose, 2) == 3 && numel(t) == 3
        pose = pose';
    end
    x = pose(:, 1);
    y = pose(:, 2);
    yaw = pose(:, 3);

    yRefTS = simOut.get('yRefSL');
    tRef = yRefTS.Time(:);
    yRefData = double(squeeze(yRefTS.Data));
    yRefData = yRefData(:);

    if taskID == 1
        yRefAligned = zeros(size(t));
        yAtRef = y;
        yRefAtRef = zeros(size(t));
    else
        yRefAligned = interp1(tRef, yRefData, t, 'previous', 'extrap');
        validMask = tRef <= t(end) + 1e-12;
        tSync = tRef(validMask);
        yRefAtRef = yRefData(validMask);
        yAtRef = interp1(t, y, tSync, 'nearest', 'extrap');
    end

    latErrZOH = y - yRefAligned;
    finZOH = latErrZOH(isfinite(latErrZOH));
    rmseZOH = sqrt(mean(finZOH.^2));
    maxErrZOH = max(abs(finZOH));

    latErr20 = yAtRef - yRefAtRef;
    fin20 = latErr20(isfinite(latErr20));
    rmse20 = sqrt(mean(fin20.^2));
    maxErr20 = max(abs(fin20));

    colTS = simOut.get('collisionSL');
    colData = logical(squeeze(colTS.Data)); colData = colData(:);
    colEvents = sum(diff([false; colData]) == 1);
    colSamples = sum(colData);

    bndTS = simOut.get('boundarySL');
    bndData = logical(squeeze(bndTS.Data)); bndData = bndData(:);
    bndEvents = sum(diff([false; bndData]) == 1);
    bndSamples = sum(bndData);

    bndClrTS = simOut.get('boundaryClearanceSL');
    bndClrData = double(squeeze(bndClrTS.Data));
    minBndClr = min(bndClrData(isfinite(bndClrData)));
    if isempty(minBndClr), minBndClr = NaN; end

    clrTS = simOut.get('clearanceSL');
    clrData = double(squeeze(clrTS.Data));
    finClr = clrData(isfinite(clrData));
    if isempty(finClr), minObsClr = NaN; else, minObsClr = min(finClr); end

    chgTS = simOut.get('changesSL');
    chgData = double(squeeze(chgTS.Data));
    laneChanges = chgData(end);

    reachedTS = simOut.get('reachedSL');
    reachedData = logical(squeeze(reachedTS.Data));
    courseReached = any(reachedData) || (x(end) >= p.trackLength - p.completionTolerance);

    if any(colData)
        stopReason = 'Collision';
    elseif any(bndData)
        stopReason = 'Boundary Violation';
    elseif any(reachedData) || x(end) >= p.trackLength - p.completionTolerance
        stopReason = 'Course Completed';
    elseif t(end) >= p.Tmax - 1e-6
        stopReason = 'Timeout (Tmax)';
    else
        stopReason = 'Stopped Early';
    end

    estTS = simOut.get('estimateSL');
    est = squeeze(estTS.Data);
    if size(est, 1) == 3 && size(est, 2) ~= 3
        est = est';
    end
    estErrXY = hypot(est(:,1) - x, est(:,2) - y);
    estRMSE_XY = sqrt(mean(estErrXY.^2));

    spdTS = simOut.get('speedSL');
    spd = double(squeeze(spdTS.Data)); spd = spd(:);
    spdRefTS = simOut.get('speedRefSL');
    spdRef = interp1(spdRefTS.Time(:), double(squeeze(spdRefTS.Data(:))), ...
                     spdTS.Time(:), 'previous', 'extrap');
    spdRMSE = sqrt(mean((spd - spdRef).^2));

    % Separate center-line touch tracking for Task 2 (informational; crossing
    % the center divider is required twice during lane-switch maneuvers).
    if taskID == 2
        centerHalfWidth = abs(cos(yaw))*p.vehicleWidth/2 + abs(sin(yaw))*p.vehicleLength/2;
        centerTouch = abs(y) <= (centerHalfWidth + p.tapeWidth/2);
        centerCrossings = sum(diff([false; centerTouch]) == 1);
    else
        centerCrossings = 0;
    end

    metrics.TaskID = taskID;
    metrics.StopReason = stopReason;
    metrics.CourseReached = courseReached;
    metrics.FinalX = x(end);
    metrics.FinalY = y(end);
    metrics.FinalHeadingDeg = rad2deg(yaw(end));
    metrics.CompletionTime = t(end);
    metrics.RMSE_Lateral = rmseZOH;
    metrics.MaxAbsLateralError = maxErrZOH;
    metrics.RMSE_Lateral_20Hz = rmse20;
    metrics.MaxAbsLateralError_20Hz = maxErr20;
    metrics.CollisionCount = colEvents;
    metrics.CollisionSamples = colSamples;
    metrics.BoundaryViolationCount = bndEvents;
    metrics.BoundaryViolationSamples = bndSamples;
    metrics.CenterLineCrossings = centerCrossings;
    metrics.MinBoundaryClearance = minBndClr;
    metrics.MinimumObstacleClearance = minObsClr;
    metrics.LaneChangesCompleted = laneChanges;
    metrics.LocalizationRMSE_XY = estRMSE_XY;
    metrics.SpeedTrackingRMSE = spdRMSE;

    metrics.Success = courseReached && colEvents == 0 && bndEvents == 0;
    if taskID == 1
        metrics.Success = metrics.Success && ...
            abs(metrics.FinalY) <= p.finalLateralTolerance && ...
            abs(yaw(end)) <= p.finalHeadingTolerance;
    else
        metrics.Success = metrics.Success && laneChanges == 2 && ...
            abs(metrics.FinalY - p.rightLane) <= p.laneChangeCompletionTolerance;
    end

    if verbose
        fprintf('\nSimulink Task %d performance summary\n', taskID);
        fprintf('  Stop reason:                %s\n', metrics.StopReason);
        fprintf('  Course reached:             %s\n', passFail(metrics.CourseReached));
        fprintf('  Final x / y / yaw:          %.4f m / %.4f m / %.2f deg\n', ...
            metrics.FinalX, metrics.FinalY, metrics.FinalHeadingDeg);
        fprintf('  Lateral RMSE (20 Hz sync):  %.4f m  (max %.4f m)\n', rmse20, maxErr20);
        fprintf('  Lateral RMSE (300 Hz ZOH):  %.4f m  (max %.4f m)\n', rmseZOH, maxErrZOH);
        fprintf('  Collision events/samples:   %d / %d\n', colEvents, colSamples);
        fprintf('  Outer bnd events/samples:   %d / %d\n', bndEvents, bndSamples);
        if taskID == 2
            fprintf('  Center-line crossings:      %d (expected 2 for lane switches)\n', centerCrossings);
        end
        fprintf('  Min boundary clearance:     %.4f m\n', metrics.MinBoundaryClearance);
        if isfinite(metrics.MinimumObstacleClearance)
            fprintf('  Min obstacle clearance:     %.4f m\n', metrics.MinimumObstacleClearance);
        end
        fprintf('  Lane changes completed:     %d\n', metrics.LaneChangesCompleted);
        fprintf('  Odometry RMSE (XY):         %.4f m\n', metrics.LocalizationRMSE_XY);
        fprintf('  Speed tracking RMSE:        %.4f m/s\n', metrics.SpeedTrackingRMSE);
        fprintf('  Completion time:            %.3f s\n', metrics.CompletionTime);
        fprintf('  VALIDATION SUCCESS:         %s\n', passFail(metrics.Success));
    end
end

function txt = passFail(cond)
    if cond, txt = 'PASS'; else, txt = 'FAIL'; end
end
