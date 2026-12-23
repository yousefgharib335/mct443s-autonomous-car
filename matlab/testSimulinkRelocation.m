function res = testSimulinkRelocation()
%TESTSIMULINKRELOCATION Test Task 2 obstacle relocation (4.5 / 8.5 m) on Simulink.
% Safely backs up parameters.m in memory and ALWAYS restores it via onCleanup
% so no temporary edits remain in the project folder.

    projectDir = fileparts(mfilename('fullpath'));
    cd(projectDir);
    addpath(projectDir, '-begin');

    extraDir = fullfile(projectDir, 'simulink_results', 'extra_tests');
    if ~exist(extraDir, 'dir'), mkdir(extraDir); end

    nomFile = fullfile(projectDir, 'simulink_results', 'Task2_Simulink.mat');
    assert(exist(nomFile, 'file') == 2, 'Run nominal Simulink Task 2 first.');
    nomData = load(nomFile);
    [nomFirstX, nomSecondX] = extractSwitchPositionsSL(nomData.simOut);

    paramFile = fullfile(projectDir, 'parameters.m');
    origText = fileread(paramFile);
    cleanupRestore = onCleanup(@() restoreParams(paramFile, origText));

    % Temporarily relocate obstacles from [4.0, 8.0] m to [4.5, 8.5] m
    needle = 'p.obstacles = [4.0 -0.20; 8.0 0.20];';
    assert(contains(origText, needle), 'Expected p.obstacles line not found in parameters.m.');
    newText = strrep(origText, needle, 'p.obstacles = [4.5 -0.20; 8.5 0.20];');
    fid = fopen(paramFile, 'w');
    assert(fid ~= -1, 'Could not write temporary parameters.m.');
    fwrite(fid, newText, 'char');
    fclose(fid);
    clear parameters;
    rehash;
    pause(0.1);

    % Clear loaded model & ALL persistent caches so wrappers reload new p.obstacles
    bdclose('all');
    clear slCamera slImu slObstacleSensor slLaneDetection slObstacleDetection ...
          slEstimator slNavigation slSafety;

    p = struct(); %#ok<NASGU>
    run(paramFile);
    assert(isequal(p.obstacles, [4.5 -0.20; 8.5 0.20]), 'Obstacle override failed.');

    model = 'MCT443s_AMR_Final';
    load_system(model);
    rng(1);
    simIn = Simulink.SimulationInput(model);
    simIn = simIn.setVariable('taskID', 2);
    simIn = simIn.setVariable('initialPose', p.initialPoseTask2(:));
    simIn = simIn.setModelParameter('StopTime', num2str(p.Tmax), ...
        'ReturnWorkspaceOutputs', 'on', 'SimulationMode', 'normal');
    simOut = sim(simIn);

    metrics = computeSimulinkMetrics(simOut, p, 2, true);
    [relFirstX, relSecondX] = extractSwitchPositionsSL(simOut);

    firstShift  = relFirstX  - nomFirstX;
    secondShift = relSecondX - nomSecondX;

    fprintf('\n--- Simulink Obstacle Relocation Test (4.0/8.0 -> 4.5/8.5 m) ---\n');
    fprintf('  Nominal switches:   first = %.4f m | second = %.4f m\n', nomFirstX, nomSecondX);
    fprintf('  Relocated switches: first = %.4f m | second = %.4f m\n', relFirstX, relSecondX);
    fprintf('  Displacement shift: d1    = %+.4f m | d2     = %+.4f m (expected ~ +0.50 m)\n', ...
        firstShift, secondShift);

    save(fullfile(extraDir, 'Task2_Relocated_Simulink.mat'), ...
        'simOut', 'metrics', 'nomFirstX', 'nomSecondX', 'relFirstX', 'relSecondX', ...
        'firstShift', 'secondShift');

    % Plot overlay
    fig = figure('Color', 'w', 'Position', [100, 120, 1120, 380], ...
        'Name', 'Simulink Obstacle Relocation Test');
    psN = nomData.simOut.get('poseSL'); pN = squeeze(psN.Data); if size(pN,1)==3, pN=pN'; end
    psR = simOut.get('poseSL');         pR = squeeze(psR.Data); if size(pR,1)==3, pR=pR'; end
    hold on; grid on;
    for i = 1:2
        ox = [4.0 -0.20; 8.0 0.20];
        rectangle('Position', [ox(i,1)-p.obstacleLength/2, ox(i,2)-p.obstacleWidth/2, ...
            p.obstacleLength, p.obstacleWidth], 'FaceColor', [0.65 0.78 0.95], 'EdgeColor', 'b', 'LineStyle', '--');
        rx = [4.5 -0.20; 8.5 0.20];
        rectangle('Position', [rx(i,1)-p.obstacleLength/2, rx(i,2)-p.obstacleWidth/2, ...
            p.obstacleLength, p.obstacleWidth], 'FaceColor', [0.95 0.65 0.55], 'EdgeColor', 'r');
    end
    yline(-0.4,'k','LineWidth',1.4,'HandleVisibility','off');
    yline(0,'k:','LineWidth',1.0,'HandleVisibility','off');
    yline(0.4,'k','LineWidth',1.4,'HandleVisibility','off');
    h1 = plot(pN(:,1), pN(:,2), 'b', 'LineWidth', 1.8, 'DisplayName', 'Nominal (4.0 / 8.0 m)');
    h2 = plot(pR(:,1), pR(:,2), 'r--', 'LineWidth', 1.8, 'DisplayName', 'Relocated (4.5 / 8.5 m)');
    plot(nomFirstX, -0.20, 'bo', 'MarkerFaceColor', 'b', 'HandleVisibility', 'off');
    plot(relFirstX, -0.20, 'ro', 'MarkerFaceColor', 'r', 'HandleVisibility', 'off');
    plot(nomSecondX, 0.20, 'bo', 'MarkerFaceColor', 'b', 'HandleVisibility', 'off');
    plot(relSecondX, 0.20, 'ro', 'MarkerFaceColor', 'r', 'HandleVisibility', 'off');
    xlim([-0.2 10.3]); ylim([-0.55 0.55]);
    xlabel('X (m)'); ylabel('Y (m)');
    title(sprintf('Simulink Obstacle Relocation — Shifts: \\Delta x_1 = %+.3f m, \\Delta x_2 = %+.3f m', ...
        firstShift, secondShift));
    legend([h1 h2], 'Location', 'best');
    exportgraphics(fig, fullfile(extraDir, 'obstacle_relocation_comparison.png'), 'Resolution', 220);

    % Force cleanup now and verify byte-for-byte restore
    clear cleanupRestore;
    assert(strcmp(fileread(paramFile), origText), 'parameters.m restore mismatch!');
    fprintf('[PASS] parameters.m restored cleanly (4.0 / 8.0 m).\n');

    assert(metrics.Success, 'Relocated Simulink Task 2 failed validation.');
    assert(firstShift > 0.35 && firstShift < 0.65, ...
        sprintf('Unexpected first switch shift: %.4f m', firstShift));
    assert(secondShift > 0.35 && secondShift < 0.65, ...
        sprintf('Unexpected second switch shift: %.4f m', secondShift));
    fprintf('[PASS] Simulink obstacle relocation test PASSED.\n');

    res = struct('Pass', true, 'nomFirstX', nomFirstX, 'nomSecondX', nomSecondX, ...
        'relFirstX', relFirstX, 'relSecondX', relSecondX, ...
        'firstShift', firstShift, 'secondShift', secondShift, 'metrics', metrics);
end

function restoreParams(paramFile, origText)
    bdclose('all');
    fid = fopen(paramFile, 'w');
    if fid ~= -1
        fwrite(fid, origText, 'char');
        fclose(fid);
    end
    clear parameters;
    rehash;
    pause(0.1);
    clear slCamera slImu slObstacleSensor slLaneDetection slObstacleDetection ...
          slEstimator slNavigation slSafety;
end

function [firstX, secondX] = extractSwitchPositionsSL(simOut)
    st = simOut.get('stateSL');
    ps = simOut.get('poseSL');
    states = squeeze(st.Data);
    pose = squeeze(ps.Data);
    if size(pose, 1) == 3 && size(pose, 2) ~= 3, pose = pose'; end
    i1 = find(states == 2, 1, 'first');
    i2 = find(states == 4, 1, 'first');
    assert(~isempty(i1) && ~isempty(i2), 'Expected lane changes (states 2 and 4) not detected.');
    firstX  = interp1(ps.Time(:), pose(:, 1), st.Time(i1));
    secondX = interp1(ps.Time(:), pose(:, 1), st.Time(i2));
end
