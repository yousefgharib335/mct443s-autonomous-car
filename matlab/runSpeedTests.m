function resultsTable = runSpeedTests()
%RUNSPEEDTESTS Optional speed sweep [0.10, 0.15, 0.20, 0.25] m/s on MATLAB.
% Keeps nominal p.vRef = 0.15 m/s unchanged. Identifies fastest passing speed.

    projectDir = fileparts(mfilename('fullpath'));
    addpath(projectDir, '-begin');
    parameters;

    speeds = [0.10, 0.15, 0.20, 0.25];
    baseDir = fullfile(p.resultsDir, 'speed_tests');
    if ~exist(baseDir, 'dir'), mkdir(baseDir); end

    rows = cell(numel(speeds)*2, 8);
    k = 0;
    for i = 1:numel(speeds)
        for task = 1:2
            outSub = fullfile(baseDir, sprintf('task%d_speed_%.2f', task, speeds(i)));
            cfg = struct('vRef', speeds(i), 'animate', false, 'resultsDir', outSub);
            close all;
            if task == 1
                [~, metrics] = runTask1(cfg);
            else
                [~, metrics] = runTask2(cfg);
            end
            k = k + 1;
            rows(k, :) = {task, speeds(i), metrics.CompletionTime, metrics.RMSE_Lateral, ...
                metrics.CollisionCount, metrics.BoundaryViolationCount, ...
                metrics.MinimumObstacleClearance, logical(metrics.Success)};
            fprintf('Task %d | Speed %.2f m/s | Time %.2f s | RMSE %.4f m | Success %d\n', ...
                task, speeds(i), metrics.CompletionTime, metrics.RMSE_Lateral, metrics.Success);
        end
    end

    resultsTable = cell2table(rows, 'VariableNames', ...
        {'Task','Speed_mps','CompletionTime_s','LateralRMSE_m', ...
         'Collisions','BoundaryViolations','MinObsClearance_m','Pass'});
    writetable(resultsTable, fullfile(baseDir, 'speed_summary.csv'));
    save(fullfile(baseDir, 'speed_summary.mat'), 'resultsTable');

    % Summary chart
    fig = figure('Color', 'w', 'Position', [100, 100, 1040, 420], 'Name', 'Speed Sweep Results');
    t1 = resultsTable(resultsTable.Task == 1, :);
    t2 = resultsTable(resultsTable.Task == 2, :);
    subplot(1, 2, 1);
    plot(t1.Speed_mps, t1.CompletionTime_s, 'b-o', 'LineWidth', 1.6, 'DisplayName', 'Task 1'); hold on;
    plot(t2.Speed_mps, t2.CompletionTime_s, 'r--s', 'LineWidth', 1.6, 'DisplayName', 'Task 2');
    xlabel('Reference speed v_{ref} (m/s)'); ylabel('Completion time (s)');
    title('Completion Time vs Reference Speed'); legend('Location', 'best'); grid on;

    subplot(1, 2, 2);
    plot(t1.Speed_mps, t1.LateralRMSE_m*1000, 'b-o', 'LineWidth', 1.6, 'DisplayName', 'Task 1'); hold on;
    plot(t2.Speed_mps, t2.LateralRMSE_m*1000, 'r--s', 'LineWidth', 1.6, 'DisplayName', 'Task 2');
    xlabel('Reference speed v_{ref} (m/s)'); ylabel('Lateral RMSE (mm)');
    title('Tracking Error vs Reference Speed'); legend('Location', 'best'); grid on;

    sgtitle('MCT443s Speed Optimization Sweep (MATLAB)', 'FontWeight', 'bold');
    exportgraphics(fig, fullfile(baseDir, 'speed_optimization.png'), 'Resolution', 220);
    close(fig);
    disp(resultsTable);
end
