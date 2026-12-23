function resTable = testFinishLineStopping()
%TESTFINISHLINESTOPPING Measure real finish-line coast-down stopping behavior.
% Uses a SEPARATE copy (simulink_results/extra_tests/MCT443s_AMR_StopTest.slx)
% so nominal MCT443s_AMR_Final.slx remains untouched.
% Commands vCmd = 0, omegaCmd = 0 once x >= trackLength, lets the PI motor
% lag decelerate the robot, and stops when speed < 0.005 m/s.

    projectDir = fileparts(mfilename('fullpath'));
    cd(projectDir);
    addpath(projectDir, '-begin');

    extraDir = fullfile(projectDir, 'simulink_results', 'extra_tests');
    if ~exist(extraDir, 'dir'), mkdir(extraDir); end

    nomModel  = 'MCT443s_AMR_Final';
    stopModel = 'MCT443s_AMR_StopTest';
    stopSlx   = fullfile(extraDir, [stopModel '.slx']);

    initSimulink;
    bdclose(stopModel);
    if exist(stopSlx, 'file'), delete(stopSlx); end
    copyfile(fullfile(projectDir, [nomModel '.slx']), stopSlx);

    load_system(stopSlx);

    % 1) Modify 09_Safety_and_Validation so Stop_OR stops on:
    %    collision OR boundary OR (reached AND |speed| < 0.005)
    saf = [stopModel '/09_Safety_and_Validation'];
    add_block('simulink/Sources/In1', [saf '/speed'], 'Port', '4', 'Position', [30, 325, 60, 339]);
    delete_line(saf, 'Finish_Detection/1', 'Stop_OR/3');
    add_block('simulink/Math Operations/Abs', [saf '/Abs_Speed'], ...
        'Position', [175, 315, 215, 345]);
    add_block('simulink/Logic and Bit Operations/Compare To Constant', ...
        [saf '/Near_Zero_Speed'], 'relop', '<', 'const', '0.005', ...
        'OutDataTypeStr', 'boolean', 'Position', [265, 315, 345, 345]);
    add_block('simulink/Logic and Bit Operations/Logical Operator', ...
        [saf '/Reached_And_Stopped'], 'Operator', 'AND', 'Inputs', '2', ...
        'Position', [395, 250, 425, 295]);
    add_line(saf, 'speed/1',               'Abs_Speed/1',           'autorouting', 'smart');
    add_line(saf, 'Abs_Speed/1',           'Near_Zero_Speed/1',     'autorouting', 'smart');
    add_line(saf, 'Finish_Detection/1',    'Reached_And_Stopped/1', 'autorouting', 'smart');
    add_line(saf, 'Near_Zero_Speed/1',     'Reached_And_Stopped/2', 'autorouting', 'smart');
    add_line(saf, 'Reached_And_Stopped/1', 'Stop_OR/3',             'autorouting', 'smart');

    % 2) Wire speed into 09_Safety_and_Validation/4
    add_line(stopModel, '08_Differential_Drive_Plant/2', '09_Safety_and_Validation/4', 'autorouting', 'smart');

    % 3) Gate vCmd & omegaCmd to 0 once reached is true (using causal Unit Delay latch)
    add_block('simulink/Discrete/Unit Delay', [stopModel '/Reached_Delay'], ...
        'InitialCondition', 'false', 'SampleTime', 'Ts', 'Position', [1225, 325, 1255, 355]);
    add_line(stopModel, '09_Safety_and_Validation/5', 'Reached_Delay/1', 'autorouting', 'smart');

    % Replace vCmd -> IK/1 and omegaCmd -> IK/2 with Switch gates (zero when Reached_Delay==true)
    delete_line(stopModel, '05_Navigation_Controller/1', '06_Inverse_Kinematics/1');
    delete_line(stopModel, '05_Navigation_Controller/2', '06_Inverse_Kinematics/2');

    add_block('simulink/Sources/Constant', [stopModel '/Zero_Cmd'], ...
        'Value', '0', 'SampleTime', 'Ts', 'Position', [1220, 125, 1250, 145]);
    add_block('simulink/Signal Routing/Switch', [stopModel '/Stop_Gate_V'], ...
        'Criteria', 'u2 ~= 0', 'Position', [1270, 175, 1300, 225]);
    add_block('simulink/Signal Routing/Switch', [stopModel '/Stop_Gate_W'], ...
        'Criteria', 'u2 ~= 0', 'Position', [1270, 250, 1300, 300]);
    add_block('simulink/Signal Attributes/Rate Transition', [stopModel '/RT_vCmd_Stop'], ...
        'OutPortSampleTime', 'Ts', 'Position', [1185, 200, 1215, 230]);
    add_block('simulink/Signal Attributes/Rate Transition', [stopModel '/RT_wCmd_Stop'], ...
        'OutPortSampleTime', 'Ts', 'Position', [1185, 275, 1215, 305]);

    add_line(stopModel, '05_Navigation_Controller/1', 'RT_vCmd_Stop/1', 'autorouting', 'smart');
    add_line(stopModel, '05_Navigation_Controller/2', 'RT_wCmd_Stop/1', 'autorouting', 'smart');
    add_line(stopModel, 'Zero_Cmd/1',     'Stop_Gate_V/1', 'autorouting', 'smart');
    add_line(stopModel, 'Reached_Delay/1','Stop_Gate_V/2', 'autorouting', 'smart');
    add_line(stopModel, 'RT_vCmd_Stop/1', 'Stop_Gate_V/3', 'autorouting', 'smart');
    add_line(stopModel, 'Zero_Cmd/1',     'Stop_Gate_W/1', 'autorouting', 'smart');
    add_line(stopModel, 'Reached_Delay/1','Stop_Gate_W/2', 'autorouting', 'smart');
    add_line(stopModel, 'RT_wCmd_Stop/1', 'Stop_Gate_W/3', 'autorouting', 'smart');
    add_line(stopModel, 'Stop_Gate_V/1',  '06_Inverse_Kinematics/1', 'autorouting', 'smart');
    add_line(stopModel, 'Stop_Gate_W/1',  '06_Inverse_Kinematics/2', 'autorouting', 'smart');

    save_system(stopModel, stopSlx);

    rows = cell(2, 6);
    fig = figure('Color', 'w', 'Position', [100, 80, 1140, 520], ...
        'Name', 'Finish-Line Stopping Behavior');

    for taskID = 1:2
        rng(1);
        clear slCamera slImu slObstacleSensor slLaneDetection slObstacleDetection ...
              slEstimator slNavigation slSafety;
        if taskID == 1, initPose = p.initialPoseTask1(:);
        else,           initPose = p.initialPoseTask2(:); end

        simIn = Simulink.SimulationInput(stopModel);
        simIn = simIn.setVariable('taskID', taskID);
        simIn = simIn.setVariable('initialPose', initPose);
        simIn = simIn.setModelParameter('StopTime', '90', ...
            'ReturnWorkspaceOutputs', 'on', 'SimulationMode', 'normal');
        simOut = sim(simIn);

        ps = simOut.get('poseSL'); tP = ps.Time(:);
        pose = squeeze(ps.Data); if size(pose,1)==3 && size(pose,2)~=3, pose=pose'; end
        vs = simOut.get('speedSL'); tV = vs.Time(:); spd = double(squeeze(vs.Data));

        iReach = find(pose(:,1) >= p.trackLength, 1, 'first');
        assert(~isempty(iReach), 'Task %d did not reach 10 m.', taskID);
        reachTime = tP(iReach);
        fullStopTime = tV(end);
        stopDuration = fullStopTime - reachTime;
        stopDistance = pose(end, 1) - p.trackLength;
        finalSpeed = spd(end);

        fprintf('\nTask %d Finish-Line Stopping Test:\n', taskID);
        fprintf('  Reach time (x >= 10 m):  %.3f s\n', reachTime);
        fprintf('  Full-stop time:          %.3f s\n', fullStopTime);
        fprintf('  Stopping duration:       %.3f s\n', stopDuration);
        fprintf('  Stopping overshoot dist: %.4f m\n', stopDistance);
        fprintf('  Final speed:             %.6f m/s (|v| < 0.005 m/s)\n', finalSpeed);
        assert(abs(finalSpeed) < 0.005, 'Task %d did not decelerate below |0.005| m/s.', taskID);

        rows(taskID, :) = {taskID, reachTime, fullStopTime, stopDuration, stopDistance, finalSpeed};

        subplot(2, 2, (taskID-1)*2 + 1);
        mask = tV >= reachTime - 0.5;
        plot(tV(mask), spd(mask), 'b', 'LineWidth', 1.6, 'DisplayName', 'Actual speed'); hold on;
        xline(reachTime, 'r--', 'LineWidth', 1.2, 'DisplayName', 'Cross x=10 m');
        yline(0.005, 'k:', 'LineWidth', 1.1, 'DisplayName', '0.005 m/s threshold');
        ylabel('Speed (m/s)'); xlabel('Time (s)');
        title(sprintf('Task %d Deceleration (\\Delta t = %.3f s)', taskID, stopDuration));
        legend('Location', 'best'); grid on;

        subplot(2, 2, (taskID-1)*2 + 2);
        maskP = tP >= reachTime - 0.5;
        plot(tP(maskP), pose(maskP, 1), 'Color', [0.1 0.55 0.2], 'LineWidth', 1.6); hold on;
        yline(10.0, 'r--', 'LineWidth', 1.2);
        ylabel('X position (m)'); xlabel('Time (s)');
        title(sprintf('Task %d Overshoot = %.4f m', taskID, stopDistance));
        grid on;
    end

    sgtitle('MCT443s Finish-Line Stopping Verification (|v_{stop}| < 0.005 m/s)', 'FontWeight', 'bold');
    exportgraphics(fig, fullfile(extraDir, 'finish_line_stopping.png'), 'Resolution', 220);

    resTable = cell2table(rows, 'VariableNames', ...
        {'Task','ReachTime_s','FullStopTime_s','StoppingDuration_s','StoppingDistance_m','FinalSpeed_mps'});
    writetable(resTable, fullfile(extraDir, 'stop_test_summary.csv'));
    close_system(stopModel, 0);
    fprintf('[PASS] Finish-line stopping test PASSED for both tasks.\n');
end
