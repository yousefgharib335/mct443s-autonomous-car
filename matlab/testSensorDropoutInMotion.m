function res = testSensorDropoutInMotion()
%TESTSENSORDROPOUTINMOTION Inject a live obstacle sensor freeze at t = 5.0 s during Task 2.
% Uses a SEPARATE copy (simulink_results/extra_tests/MCT443s_AMR_FaultTest.slx)
% so the nominal MCT443s_AMR_Final.slx model remains completely untouched.
% Freezes lidarTime at 5.0 s AND freezes ranges & lidarSeq via causal Unit Delay
% + Switch blocks (zero algebraic loops).

    projectDir = fileparts(mfilename('fullpath'));
    cd(projectDir);
    addpath(projectDir, '-begin');

    extraDir = fullfile(projectDir, 'simulink_results', 'extra_tests');
    if ~exist(extraDir, 'dir'), mkdir(extraDir); end

    nomModel   = 'MCT443s_AMR_Final';
    faultModel = 'MCT443s_AMR_FaultTest';
    faultSlx   = fullfile(extraDir, [faultModel '.slx']);

    initSimulink;
    bdclose(faultModel);
    if exist(faultSlx, 'file'), delete(faultSlx); end
    copyfile(fullfile(projectDir, [nomModel '.slx']), faultSlx);

    load_system(faultSlx);
    lidarSub = [faultModel '/02_Sensor_Simulation/Obstacle_Sensor'];

    % Common fault trigger: Step 0 -> 1 at t = 5.0 s (15 Hz)
    add_block('simulink/Sources/Step', [lidarSub '/Fault_Step'], ...
        'Time', '5.0', 'Before', '0', 'After', '1', 'SampleTime', 'Tlidar', ...
        'Position', [100, 365, 135, 395]);

    % 1) Freeze lidarTime at Constant(5.0) after t = 5.0 s
    delete_line(lidarSub, 'LiDAR_Clock/1', 'lidarTime/1');
    add_block('simulink/Sources/Constant', [lidarSub '/Frozen_Time'], ...
        'Value', '5.0', 'SampleTime', 'Tlidar', 'Position', [240, 360, 280, 390]);
    add_block('simulink/Signal Routing/Switch', [lidarSub '/Time_Fault_Switch'], ...
        'Threshold', '0.5', 'Position', [345, 315, 380, 365]);
    add_line(lidarSub, 'Frozen_Time/1',      'Time_Fault_Switch/1', 'autorouting', 'smart');
    add_line(lidarSub, 'Fault_Step/1',       'Time_Fault_Switch/2', 'autorouting', 'smart');
    add_line(lidarSub, 'LiDAR_Clock/1',      'Time_Fault_Switch/3', 'autorouting', 'smart');
    add_line(lidarSub, 'Time_Fault_Switch/1','lidarTime/1',         'autorouting', 'smart');

    % 2) Freeze lidarSeq at last pre-fault value using Unit Delay + Switch
    delete_line(lidarSub, 'Seq_Add/1', 'lidarSeq/1');
    add_block('simulink/Discrete/Unit Delay', [lidarSub '/Seq_Hold'], ...
        'InitialCondition', '0', 'SampleTime', 'Tlidar', 'Position', [300, 225, 330, 255]);
    add_block('simulink/Signal Routing/Switch', [lidarSub '/Seq_Fault_Switch'], ...
        'Threshold', '0.5', 'Position', [350, 175, 385, 225]);
    add_line(lidarSub, 'Seq_Hold/1',        'Seq_Fault_Switch/1', 'autorouting', 'smart');
    add_line(lidarSub, 'Fault_Step/1',      'Seq_Fault_Switch/2', 'autorouting', 'smart');
    add_line(lidarSub, 'Seq_Add/1',         'Seq_Fault_Switch/3', 'autorouting', 'smart');
    add_line(lidarSub, 'Seq_Fault_Switch/1','Seq_Hold/1',         'autorouting', 'smart');
    add_line(lidarSub, 'Seq_Fault_Switch/1','lidarSeq/1',         'autorouting', 'smart');

    % 3) Freeze ranges at last pre-fault scan using Unit Delay + Switch
    delete_line(lidarSub, 'Obstacle_Ranging/1', 'ranges/1');
    add_block('simulink/Discrete/Unit Delay', [lidarSub '/Ranges_Hold'], ...
        'InitialCondition', '4*ones(161,1)', 'SampleTime', 'Tlidar', ...
        'Position', [385, 115, 415, 145]);
    add_block('simulink/Signal Routing/Switch', [lidarSub '/Ranges_Fault_Switch'], ...
        'Threshold', '0.5', 'Position', [380, 50, 415, 100]);
    add_line(lidarSub, 'Ranges_Hold/1',        'Ranges_Fault_Switch/1', 'autorouting', 'smart');
    add_line(lidarSub, 'Fault_Step/1',         'Ranges_Fault_Switch/2', 'autorouting', 'smart');
    add_line(lidarSub, 'Obstacle_Ranging/1',    'Ranges_Fault_Switch/3', 'autorouting', 'smart');
    add_line(lidarSub, 'Ranges_Fault_Switch/1','Ranges_Hold/1',         'autorouting', 'smart');
    add_line(lidarSub, 'Ranges_Fault_Switch/1','ranges/1',              'autorouting', 'smart');

    save_system(faultModel, faultSlx);

    % Run Task 2 for 10.0 seconds with live obstacle sensor failure at t = 5.0 s
    rng(1);
    clear slCamera slImu slObstacleSensor slLaneDetection slObstacleDetection ...
          slEstimator slNavigation slSafety;
    simIn = Simulink.SimulationInput(faultModel);
    simIn = simIn.setVariable('taskID', 2);
    simIn = simIn.setVariable('initialPose', p.initialPoseTask2(:));
    simIn = simIn.setModelParameter('StopTime', '10.0', ...
        'ReturnWorkspaceOutputs', 'on', 'SimulationMode', 'normal');
    simOut = sim(simIn);

    freshTS  = simOut.get('sensorsFreshSL');
    stateTS  = simOut.get('stateSL');
    spdRefTS = simOut.get('speedRefSL');
    spdTS    = simOut.get('speedSL');
    poseTS   = simOut.get('poseSL');
    colTS    = simOut.get('collisionSL');

    tF = freshTS.Time(:);  fresh  = logical(squeeze(freshTS.Data));
    tS = stateTS.Time(:);  states = double(squeeze(stateTS.Data));
    tR = spdRefTS.Time(:); spdRef = double(squeeze(spdRefTS.Data));
    tV = spdTS.Time(:);    spd    = double(squeeze(spdTS.Data));
    tP = poseTS.Time(:);   pose   = squeeze(poseTS.Data);
    if size(pose, 1) == 3 && size(pose, 2) ~= 3, pose = pose'; end
    cols = logical(squeeze(colTS.Data));

    preFaultSpeed = max(spd(tV < 5.0));
    idxStale = find(tF > 5.0 & ~fresh, 1, 'first');
    assert(~isempty(idxStale), 'Controller never detected stale obstacle sensor!');
    staleTime = tF(idxStale);
    postMaskF = tF >= 5.6;
    postMaskS = tS >= 5.6;
    postMaskR = tR >= 5.6;
    finalSpeed = spd(end);
    finalX = pose(end, 1);

    fprintf('\n--- In-Motion Obstacle Sensor Dropout Test (freeze at t = 5.0 s, timeout = %.2f s) ---\n', p.sensorTimeout);
    fprintf('  Pre-fault peak speed:      %.4f m/s\n', preFaultSpeed);
    fprintf('  Stale detected at:         %.3f s (expected ~5.45-5.50 s)\n', staleTime);
    fprintf('  Final speed at t = 10 s:   %.6f m/s (target < 0.005 m/s)\n', finalSpeed);
    fprintf('  Stopped X position:        %.4f m (Obstacle 1 at 4.0 m)\n', finalX);
    fprintf('  Collision samples:         %d\n', sum(cols));

    % Save figure
    fig = figure('Color', 'w', 'Position', [90, 70, 1100, 680], ...
        'Name', 'In-Motion Obstacle Sensor Dropout Test');
    subplot(4, 1, 1);
    stairs(tF, double(fresh), 'b', 'LineWidth', 1.6); xline(5.0,'r--','Fault t=5s');
    xline(staleTime,'k:','Detected'); ylim([-0.2 1.3]); yticks([0 1]); yticklabels({'Stale','Fresh'});
    ylabel('Fresh'); title('Obstacle Sensor Failure at t = 5.0 s — Real-Time Freshness Detection'); grid on;

    subplot(4, 1, 2);
    stairs(tS, states, 'm', 'LineWidth', 1.6); xline(5.0,'r--'); xline(staleTime,'k:');
    ylim([0 6.8]); yticks([1 6]); yticklabels({'1:FolR','6:Wait/Stop'});
    ylabel('FSM Mode'); grid on;

    subplot(4, 1, 3);
    plot(tV, spd, 'b', 'LineWidth', 1.6, 'DisplayName', 'Actual speed'); hold on;
    stairs(tR, spdRef, 'r--', 'LineWidth', 1.3, 'DisplayName', 'Commanded vRef');
    xline(5.0,'r--','HandleVisibility','off'); xline(staleTime,'k:','HandleVisibility','off');
    ylabel('Speed (m/s)'); legend('Location', 'best'); grid on;

    subplot(4, 1, 4);
    plot(tP, pose(:, 1), 'Color', [0.1 0.6 0.2], 'LineWidth', 1.6); hold on;
    yline(4.0, 'r:', 'LineWidth', 1.2, 'DisplayName', 'Obstacle 1 (4.0 m)');
    xline(5.0,'r--','HandleVisibility','off'); xline(staleTime,'k:','HandleVisibility','off');
    xlabel('Time (s)'); ylabel('X position (m)'); ylim([0 4.3]); grid on;

    sgtitle(sprintf('MCT443s In-Motion Obstacle Sensor Dropout — Safe Stop at x = %.3f m (v_{end} = %.4f m/s)', ...
        finalX, finalSpeed), 'FontWeight', 'bold');
    exportgraphics(fig, fullfile(extraDir, 'sensor_dropout_in_motion.png'), 'Resolution', 220);

    save(fullfile(extraDir, 'Task2_FaultTest_Simulink.mat'), ...
        'simOut', 'preFaultSpeed', 'staleTime', 'finalSpeed', 'finalX');

    close_system(faultModel, 0);

    assert(preFaultSpeed > 0.14, 'Robot did not reach cruise speed before fault.');
    assert(staleTime >= 5.40 && staleTime <= 5.65, ...
        sprintf('Unexpected stale detection time: %.3f s', staleTime));
    assert(all(~fresh(postMaskF)), 'sensorsFresh did not stay false after dropout.');
    assert(all(states(postMaskS) == 6), 'FSM state did not hold mode 6 after dropout.');
    assert(all(spdRef(postMaskR) == 0), 'vCmd did not drop to zero after dropout.');
    assert(abs(finalSpeed) < 0.005, sprintf('Robot did not stop: v_end = %.6f m/s', finalSpeed));
    assert(finalX < 3.5 && ~any(cols), 'Robot did not stop safely before Obstacle 1!');

    fprintf('[PASS] In-motion obstacle sensor dropout safety test PASSED.\n');
    res = struct('Pass', true, 'staleTime', staleTime, ...
        'finalSpeed', finalSpeed, 'finalX', finalX);
end
