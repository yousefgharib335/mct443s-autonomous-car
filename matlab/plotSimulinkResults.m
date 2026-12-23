function metrics = plotSimulinkResults(task, saveFigs)
%PLOTSIMULINKRESULTS Plot clean trajectory & 3x2 dashboard for Simulink Task 1 or 2.
    if nargin < 2
        saveFigs = true;
    end
    projectDir = fileparts(mfilename('fullpath'));
    addpath(projectDir, '-begin');
    parameters;

    resultsDir = fullfile(projectDir, 'simulink_results');
    file = fullfile(resultsDir, sprintf('Task%d_Simulink.mat', task));
    data = load(file);
    out = data.simOut;

    metrics = computeSimulinkMetrics(out, p, task, true);

    poseTS = out.get('poseSL');
    t = poseTS.Time(:);
    pose = squeeze(poseTS.Data);
    if size(pose, 1) == 3 && size(pose, 2) ~= 3, pose = pose'; end
    x = pose(:, 1); y = pose(:, 2); yaw = pose(:, 3);

    estTS = out.get('estimateSL');
    est = squeeze(estTS.Data);
    if size(est, 1) == 3 && size(est, 2) ~= 3, est = est'; end

    yRefTS = out.get('yRefSL');
    tRef = yRefTS.Time(:);
    yRefData = double(squeeze(yRefTS.Data(:)));
    if task == 1
        tErr = t; yRefPlot = zeros(size(t)); latErrPlot = y;
        errTitle = sprintf('Lateral Tracking Error (RMSE = %.4f m)', metrics.RMSE_Lateral_20Hz);
    else
        yRefPlot = interp1(tRef, yRefData, t, 'previous', 'extrap');
        valid = tRef <= t(end) + 1e-12;
        tErr = tRef(valid);
        latErrPlot = interp1(t, y, tErr, 'nearest', 'extrap') - yRefData(valid);
        errTitle = sprintf('Lateral Error at 20 Hz Control Instants (RMSE = %.4f m)', metrics.RMSE_Lateral_20Hz);
    end

    spdTS = out.get('speedSL');
    spdRefTS = out.get('speedRefSL');
    wLTS = out.get('wLeftSL');
    wRTS = out.get('wRightSL');
    stTS = out.get('stateSL');
    obsTS = out.get('obstacleCountSL');

    % Figure 1: Track Trajectory (clean legend without data1/data2/data3)
    createTrack(task, p);
    figTrack = gcf;
    figTrack.Position = [100, 200, 1100, 340];
    hold on;
    hTrue = plot(x, y, 'b', 'LineWidth', 2.0, 'DisplayName', 'True trajectory');
    hEst  = plot(est(:,1), est(:,2), 'g--', 'LineWidth', 1.3, 'DisplayName', 'Odometry + IMU, before camera correction');
    if task == 2
        hRef = plot(x, yRefPlot, 'r:', 'LineWidth', 1.3, 'DisplayName', 'Reference Y');
        legend([hTrue, hEst, hRef], 'Location', 'northeastoutside');
    else
        legend([hTrue, hEst], 'Location', 'northeastoutside');
    end
    title(sprintf('Simulink Task %d - Actual Trajectory (%s)', task, metrics.StopReason));

    % Figure 2: 3x2 Performance Dashboard
    figPerf = figure('Color', 'w', 'Name', sprintf('Simulink Task %d - Performance', task), ...
                     'Position', [100, 60, 1200, 800]);

    subplot(3, 2, 1);
    plot(t, y, 'b', 'LineWidth', 1.5); hold on;
    plot(t, est(:,2), 'g--', 'LineWidth', 1.1);
    plot(t, yRefPlot, 'r:', 'LineWidth', 1.3); grid on;
    ylabel('Y position (m)'); title('Lateral Position & Reference (current-x)');
    legend('True Y', 'Odometry Y', 'Reference Y', 'Location', 'best');

    subplot(3, 2, 2);
    plot(tErr, latErrPlot*1000, 'b', 'LineWidth', 1.3); grid on;
    ylabel('Lateral error (mm)'); title(errTitle);

    subplot(3, 2, 3);
    plot(t, rad2deg(yaw), 'LineWidth', 1.3); grid on;
    ylabel('Heading (deg)'); title('Vehicle Heading');

    subplot(3, 2, 4);
    plot(spdTS.Time(:), squeeze(spdTS.Data), 'b', 'LineWidth', 1.4); hold on;
    stairs(spdRefTS.Time(:), squeeze(spdRefTS.Data), 'r--', 'LineWidth', 1.1); grid on;
    ylabel('Speed (m/s)'); title('Speed Tracking (Ref vs Actual)');
    legend('Actual', 'Reference', 'Location', 'best');

    subplot(3, 2, 5);
    plot(wLTS.Time(:), squeeze(wLTS.Data), 'LineWidth', 1.2); hold on;
    plot(wRTS.Time(:), squeeze(wRTS.Data), '--', 'LineWidth', 1.2); grid on;
    xlabel('Time (s)'); ylabel('Wheel speed (rad/s)'); title('PI Motor Wheel Responses');
    legend('Left', 'Right', 'Location', 'best');

    subplot(3, 2, 6);
    yyaxis left;
    stairs(stTS.Time(:), squeeze(stTS.Data), 'b', 'LineWidth', 1.4);
    ylabel('FSM Mode Code'); ylim([-0.5 6.5]); yticks(0:6);
    yticklabels({'0:Init','1:FolR','2:SwL','3:FolL','4:SwR','5:Fin','6:Wait'});
    yyaxis right;
    stairs(obsTS.Time(:), squeeze(obsTS.Data), 'm--', 'LineWidth', 1.1);
    ylabel('Obstacles seen');
    xlabel('Time (s)'); title('Controller State & Obstacle Clusters');
    grid on;

    sgtitle(sprintf('MCT443s Simulink Task %d — %s (t = %.2f s)', ...
        task, passFail(metrics.Success), metrics.CompletionTime), 'FontWeight', 'bold');

    if saveFigs
        if ~exist(resultsDir, 'dir'), mkdir(resultsDir); end
        exportgraphics(figTrack, fullfile(resultsDir, sprintf('simulink_task%d_trajectory.png', task)), 'Resolution', 220);
        exportgraphics(figPerf,  fullfile(resultsDir, sprintf('simulink_task%d_performance.png', task)), 'Resolution', 220);
        save(fullfile(resultsDir, sprintf('Task%d_Simulink_metrics.mat', task)), 'metrics');
    end
end

function txt = passFail(cond)
    if cond, txt = 'PASS'; else, txt = 'FAIL'; end
end
