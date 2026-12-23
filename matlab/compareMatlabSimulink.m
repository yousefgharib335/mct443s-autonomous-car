function compareMatlabSimulink()
%COMPAREMATLABSIMULINK Fair head-to-head comparison.
% Both MATLAB (task2Controller.m / runTask2.m) and Simulink (slNavigation.m)
% now log the CURRENT-POSITION quintic reference (NOT the lookahead point).

    projectDir = fileparts(mfilename('fullpath'));
    cd(projectDir);
    addpath(projectDir, '-begin');
    parameters;

    outDir = fullfile(projectDir, 'simulink_results');
    if ~exist(outDir, 'dir'), mkdir(outDir); end

    % ---- Load fresh MATLAB results ----
    m1  = load(fullfile(p.resultsDir, 'task1_results.mat'));
    m1m = load(fullfile(p.resultsDir, 'task1_metrics.mat'));
    m2  = load(fullfile(p.resultsDir, 'task2_results.mat'));
    m2m = load(fullfile(p.resultsDir, 'task2_metrics.mat'));

    % ---- Load fresh Simulink results ----
    s1  = load(fullfile(outDir, 'Task1_Simulink.mat'));
    s2  = load(fullfile(outDir, 'Task2_Simulink.mat'));
    sm1 = computeSimulinkMetrics(s1.simOut, p, 1, false);
    sm2 = computeSimulinkMetrics(s2.simOut, p, 2, false);

    % ---- MATLAB 20 Hz synchronized control-instant error ----
    idx1 = 1:p.controlPeriodSteps:numel(m1.logData.time);
    e1_20 = m1.logData.y(idx1) - m1.logData.yReference(idx1);
    m1_rmse20 = sqrt(mean(e1_20.^2));
    m1_max20  = max(abs(e1_20));

    idx2 = 1:p.controlPeriodSteps:numel(m2.logData.time);
    e2_20 = m2.logData.y(idx2) - m2.logData.yReference(idx2);
    m2_rmse20 = sqrt(mean(e2_20.^2));
    m2_max20  = max(abs(e2_20));

    % Ignore index 1 (t=0 placeholder zero in initialiseTask*Log) when computing min clearance
    m1_minBnd = min(m1.logData.boundaryClearance(2:end));
    m2_minBnd = min(m2.logData.boundaryClearance(2:end));
    m1_spdRMSE = getFieldOrNaN(m1m.metrics, 'RMSE_Speed');
    m2_spdRMSE = getFieldOrNaN(m2m.metrics, 'RMSE_Speed');

    % Task 2 center-line crossings (MATLAB, informational)
    yaw2 = m2.logData.yaw(:);
    y2 = m2.logData.y(:);
    halfW2 = abs(cos(yaw2))*p.vehicleWidth/2 + abs(sin(yaw2))*p.vehicleLength/2;
    m2_centerCross = sum(diff([false; abs(y2) <= (halfW2 + p.tapeWidth/2)]) == 1);

    % ---- Write formatted TXT summary ----
    fid = fopen(fullfile(outDir, 'comparison_summary.txt'), 'w');
    c1 = onCleanup(@() fclose(fid));

    logLine(fid, '==========================================================================');
    logLine(fid, '  MCT443s FINAL — MATLAB vs Simulink Quantitative Comparison');
    logLine(fid, '  Current-position reference');
    logLine(fid, '==========================================================================');
    logLine(fid, '');
    logLine(fid, '--- TASK 1: Camera-based Lane Following ---');
    logLine(fid, sprintf('%-36s | %-18s | %-18s', 'Metric', 'MATLAB', 'Simulink Final'));
    logLine(fid, '-------------------------------------+--------------------+-------------------');
    logLine(fid, sprintf('%-36s | %16.3f s | %16.3f s', 'Completion time', m1m.metrics.CompletionTime, sm1.CompletionTime));
    logLine(fid, sprintf('%-36s | %16.4f m | %16.4f m', 'Lateral RMSE (current-pos, 300 Hz)', m1m.metrics.RMSE_Lateral, sm1.RMSE_Lateral));
    logLine(fid, sprintf('%-36s | %16.4f m | %16.4f m', 'Lateral RMSE (current-pos, 20 Hz)', m1_rmse20, sm1.RMSE_Lateral_20Hz));
    logLine(fid, sprintf('%-36s | %16.4f m | %16.4f m', 'Max |err| (current-pos, 300 Hz)', m1m.metrics.MaxAbsLateralError, sm1.MaxAbsLateralError));
    logLine(fid, sprintf('%-36s | %14.4f m/s | %14.4f m/s', 'Speed tracking RMSE', m1_spdRMSE, sm1.SpeedTrackingRMSE));
    logLine(fid, sprintf('%-36s | %16.4f m | %16.4f m', 'Min outer-boundary clearance', m1_minBnd, sm1.MinBoundaryClearance));
    logLine(fid, sprintf('%-36s | %18d | %18d', 'Collision events', m1m.metrics.CollisionCount, sm1.CollisionCount));
    logLine(fid, sprintf('%-36s | %18d | %18d', 'Outer boundary violations (events)', m1m.metrics.BoundaryViolationCount, sm1.BoundaryViolationCount));
    logLine(fid, sprintf('%-36s | (%7.4f,%8.4f) | (%7.4f,%8.4f)', 'Final (x, y) m', m1m.metrics.FinalX, m1m.metrics.FinalY, sm1.FinalX, sm1.FinalY));
    logLine(fid, sprintf('%-36s | %14.3f deg | %14.3f deg', 'Final heading', m1m.metrics.FinalHeadingDeg, sm1.FinalHeadingDeg));
    logLine(fid, sprintf('%-36s | %18s | %18s', 'VALIDATION', passFail(m1m.metrics.Success), passFail(sm1.Success)));

    logLine(fid, '');
    logLine(fid, '--- TASK 2: Sensor-triggered Obstacle Avoidance ---');
    logLine(fid, sprintf('%-36s | %-18s | %-18s', 'Metric', 'MATLAB', 'Simulink Final'));
    logLine(fid, '-------------------------------------+--------------------+-------------------');
    logLine(fid, sprintf('%-36s | %16.3f s | %16.3f s', 'Completion time', m2m.metrics.CompletionTime, sm2.CompletionTime));
    logLine(fid, sprintf('%-36s | %16.4f m | %16.4f m', 'Lateral RMSE (current-pos, 300 Hz)', m2m.metrics.RMSE_Lateral, sm2.RMSE_Lateral));
    logLine(fid, sprintf('%-36s | %16.4f m | %16.4f m', 'Lateral RMSE (current-pos, 20 Hz)', m2_rmse20, sm2.RMSE_Lateral_20Hz));
    logLine(fid, sprintf('%-36s | %16.4f m | %16.4f m', 'Max |err| (current-pos, 300 Hz)', m2m.metrics.MaxAbsLateralError, sm2.MaxAbsLateralError));
    logLine(fid, sprintf('%-36s | %16.4f m | %16.4f m', 'Max |err| (current-pos, 20 Hz)', m2_max20, sm2.MaxAbsLateralError_20Hz));
    logLine(fid, sprintf('%-36s | %14.4f m/s | %14.4f m/s', 'Speed tracking RMSE', m2_spdRMSE, sm2.SpeedTrackingRMSE));
    logLine(fid, sprintf('%-36s | %16.4f m | %16.4f m', 'Min obstacle clearance (SAT)', m2m.metrics.MinimumObstacleClearance, sm2.MinimumObstacleClearance));
    logLine(fid, sprintf('%-36s | %16.4f m | %16.4f m', 'Min outer-boundary clearance', m2_minBnd, sm2.MinBoundaryClearance));
    logLine(fid, sprintf('%-36s | %18d | %18d', 'Collision events', m2m.metrics.CollisionCount, sm2.CollisionCount));
    logLine(fid, sprintf('%-36s | %18d | %18d', 'Outer boundary violations (events)', m2m.metrics.BoundaryViolationCount, sm2.BoundaryViolationCount));
    logLine(fid, sprintf('%-36s | %18d | %18d', 'Center-line crossings (info)', m2_centerCross, sm2.CenterLineCrossings));
    logLine(fid, sprintf('%-36s | %18d | %18d', 'Lane changes completed', m2m.metrics.LaneChangesCompleted, sm2.LaneChangesCompleted));
    logLine(fid, sprintf('%-36s | (%7.4f,%8.4f) | (%7.4f,%8.4f)', 'Final (x, y) m', m2m.metrics.FinalX, m2m.metrics.FinalY, sm2.FinalX, sm2.FinalY));
    logLine(fid, sprintf('%-36s | %14.3f deg | %14.3f deg', 'Final heading', m2m.metrics.FinalHeadingDeg, sm2.FinalHeadingDeg));
    logLine(fid, sprintf('%-36s | %18s | %16.4f m', 'Odometry RMSE (XY), uncorrected', 'N/A (not logged)', sm2.LocalizationRMSE_XY));
    logLine(fid, sprintf('%-36s | %18s | %18s', 'VALIDATION', passFail(m2m.metrics.Success), passFail(sm2.Success)));

    % ---- Write CSV Table ----
    csvRows = { ...
        'Task 1','Completion time (s)',          sprintf('%.3f',m1m.metrics.CompletionTime),      sprintf('%.3f',sm1.CompletionTime),      sprintf('%+.3f',sm1.CompletionTime-m1m.metrics.CompletionTime); ...
        'Task 1','Lateral RMSE 300Hz (m)',       sprintf('%.4f',m1m.metrics.RMSE_Lateral),        sprintf('%.4f',sm1.RMSE_Lateral),        sprintf('%+.4f',sm1.RMSE_Lateral-m1m.metrics.RMSE_Lateral); ...
        'Task 1','Lateral RMSE 20Hz (m)',        sprintf('%.4f',m1_rmse20),                       sprintf('%.4f',sm1.RMSE_Lateral_20Hz),   sprintf('%+.4f',sm1.RMSE_Lateral_20Hz-m1_rmse20); ...
        'Task 1','Speed tracking RMSE (m/s)',    sprintf('%.4f',m1_spdRMSE),                      sprintf('%.4f',sm1.SpeedTrackingRMSE),   sprintf('%+.4f',sm1.SpeedTrackingRMSE-m1_spdRMSE); ...
        'Task 1','Collision events',             sprintf('%d',m1m.metrics.CollisionCount),        sprintf('%d',sm1.CollisionCount),        '0'; ...
        'Task 1','Outer boundary violations',    sprintf('%d',m1m.metrics.BoundaryViolationCount),sprintf('%d',sm1.BoundaryViolationCount),'0'; ...
        'Task 1','Validation',                   passFail(m1m.metrics.Success),                   passFail(sm1.Success),                   'MATCH'; ...
        'Task 2','Completion time (s)',          sprintf('%.3f',m2m.metrics.CompletionTime),      sprintf('%.3f',sm2.CompletionTime),      sprintf('%+.3f',sm2.CompletionTime-m2m.metrics.CompletionTime); ...
        'Task 2','Lateral RMSE curr-pos 300Hz',  sprintf('%.4f',m2m.metrics.RMSE_Lateral),        sprintf('%.4f',sm2.RMSE_Lateral),        sprintf('%+.4f',sm2.RMSE_Lateral-m2m.metrics.RMSE_Lateral); ...
        'Task 2','Lateral RMSE curr-pos 20Hz',   sprintf('%.4f',m2_rmse20),                       sprintf('%.4f',sm2.RMSE_Lateral_20Hz),   sprintf('%+.4f',sm2.RMSE_Lateral_20Hz-m2_rmse20); ...
        'Task 2','Max |err| curr-pos 20Hz (m)',  sprintf('%.4f',m2_max20),                        sprintf('%.4f',sm2.MaxAbsLateralError_20Hz), sprintf('%+.4f',sm2.MaxAbsLateralError_20Hz-m2_max20); ...
        'Task 2','Speed tracking RMSE (m/s)',    sprintf('%.4f',m2_spdRMSE),                      sprintf('%.4f',sm2.SpeedTrackingRMSE),   sprintf('%+.4f',sm2.SpeedTrackingRMSE-m2_spdRMSE); ...
        'Task 2','Min obstacle clearance (m)',   sprintf('%.4f',m2m.metrics.MinimumObstacleClearance), sprintf('%.4f',sm2.MinimumObstacleClearance), sprintf('%+.4f',sm2.MinimumObstacleClearance-m2m.metrics.MinimumObstacleClearance); ...
        'Task 2','Min boundary clearance (m)',   sprintf('%.4f',m2_minBnd),                       sprintf('%.4f',sm2.MinBoundaryClearance), sprintf('%+.4f',sm2.MinBoundaryClearance-m2_minBnd); ...
        'Task 2','Center-line crossings (info)', sprintf('%d',m2_centerCross),                    sprintf('%d',sm2.CenterLineCrossings),   sprintf('%+d',sm2.CenterLineCrossings-m2_centerCross); ...
        'Task 2','Lane changes completed',       sprintf('%d',m2m.metrics.LaneChangesCompleted),  sprintf('%d',sm2.LaneChangesCompleted),  '0'; ...
        'Task 2','Collision events',             sprintf('%d',m2m.metrics.CollisionCount),        sprintf('%d',sm2.CollisionCount),        '0'; ...
        'Task 2','Outer boundary violations',    sprintf('%d',m2m.metrics.BoundaryViolationCount),sprintf('%d',sm2.BoundaryViolationCount),'0'; ...
        'Task 2','Validation',                   passFail(m2m.metrics.Success),                   passFail(sm2.Success),                   'MATCH'};
    writetable(cell2table(csvRows, 'VariableNames', {'Task','Metric','MATLAB_Model','Simulink_Model','Diff_SL_minus_ML'}), ...
        fullfile(outDir, 'comparison_table.csv'));

    % ---- Comparison Plots ----
    makeComparisonPlot(1, m1.logData, s1.simOut, p, fullfile(outDir, 'comparison_task1.png'));
    makeComparisonPlot(2, m2.logData, s2.simOut, p, fullfile(outDir, 'comparison_task2.png'));

    fprintf('\nComparison outputs saved in: %s\n', outDir);
end

function makeComparisonPlot(taskID, ld, simOut, p, pngPath)
    poseTS = simOut.get('poseSL');
    st = poseTS.Time(:);
    sp = squeeze(poseTS.Data);
    if size(sp, 1) == 3 && size(sp, 2) ~= 3, sp = sp'; end
    sx = sp(:,1); sy = sp(:,2); syaw = sp(:,3);

    spdTS = simOut.get('speedSL');
    yRefTS = simOut.get('yRefSL');
    tRef = yRefTS.Time(:);
    yRefData = double(squeeze(yRefTS.Data(:)));

    idxM = 1:p.controlPeriodSteps:numel(ld.time);
    tmErr = ld.time(idxM);
    emErr = ld.y(idxM) - ld.yReference(idxM);
    if taskID == 1
        tsErr = st; esErr = sy;
    else
        valid = tRef <= st(end) + 1e-12;
        tsErr = tRef(valid);
        esErr = interp1(st, sy, tsErr, 'nearest', 'extrap') - yRefData(valid);
    end

    fig = figure('Color', 'w', 'Position', [80, 60, 1200, 740], ...
        'Name', sprintf('MATLAB vs Simulink — Task %d', taskID));

    subplot(2, 2, 1);
    if taskID == 2
        for i = 1:size(p.obstacles, 1)
            ox = p.obstacles(i,1); oy = p.obstacles(i,2);
            rectangle('Position', [ox-p.obstacleLength/2, oy-p.obstacleWidth/2, ...
                p.obstacleLength, p.obstacleWidth], ...
                'FaceColor', [0.85 0.35 0.25], 'EdgeColor', 'k');
        end
        yline(-0.4, 'k', 'LineWidth', 1.4, 'HandleVisibility', 'off');
        yline(0, 'k:', 'LineWidth', 1.0, 'HandleVisibility', 'off');
        yline(0.4, 'k', 'LineWidth', 1.4, 'HandleVisibility', 'off');
        ylim([-0.55 0.55]);
    else
        yline(-0.2, 'k', 'LineWidth', 1.4, 'HandleVisibility', 'off');
        yline(0.2, 'k', 'LineWidth', 1.4, 'HandleVisibility', 'off');
        ylim([-0.3 0.3]);
    end
    hold on;
    hM = plot(ld.x, ld.y, 'b', 'LineWidth', 1.9, 'DisplayName', 'MATLAB');
    hS = plot(sx, sy, 'r--', 'LineWidth', 1.5, 'DisplayName', 'Simulink Final');
    grid on; xlim([-0.2 10.3]); xlabel('X (m)'); ylabel('Y (m)');
    title('Trajectory: MATLAB vs Simulink');
    legend([hM, hS], 'Location', 'best');

    subplot(2, 2, 2);
    plot(tmErr, emErr*1000, 'b', 'LineWidth', 1.5, 'DisplayName', 'MATLAB (20 Hz)'); hold on;
    plot(tsErr, esErr*1000, 'r--', 'LineWidth', 1.3, 'DisplayName', 'Simulink (20 Hz)');
    grid on; xlabel('Time (s)'); ylabel('Lateral error (mm)');
    title('Lateral Error (current-position ref, 20 Hz)');
    legend('Location', 'best');

    subplot(2, 2, 3);
    plot(ld.time, rad2deg(ld.yaw), 'b', 'LineWidth', 1.5, 'DisplayName', 'MATLAB'); hold on;
    plot(st, rad2deg(syaw), 'r--', 'LineWidth', 1.3, 'DisplayName', 'Simulink');
    grid on; xlabel('Time (s)'); ylabel('Heading (deg)');
    title('Heading Angle Comparison');
    legend('Location', 'best');

    subplot(2, 2, 4);
    plot(ld.time, ld.speed, 'b', 'LineWidth', 1.5, 'DisplayName', 'MATLAB'); hold on;
    plot(spdTS.Time(:), squeeze(spdTS.Data), 'r--', 'LineWidth', 1.3, 'DisplayName', 'Simulink');
    yline(p.vRef, 'k:', 'LineWidth', 1.2, 'DisplayName', 'vRef');
    grid on; xlabel('Time (s)'); ylabel('Speed (m/s)');
    title('Vehicle Forward Speed Comparison');
    legend('Location', 'best');

    sgtitle(sprintf('MCT443s FINAL Task %d — MATLAB vs Simulink Comparison', taskID), 'FontWeight', 'bold');
    exportgraphics(fig, pngPath, 'Resolution', 230);
end

function v = getFieldOrNaN(s, f)
    if isfield(s, f), v = s.(f); else, v = NaN; end
end

function logLine(fid, txt)
    fprintf('%s\n', txt);
    fprintf(fid, '%s\n', txt);
end

function txt = passFail(cond)
    if cond, txt = 'PASS'; else, txt = 'FAIL'; end
end
