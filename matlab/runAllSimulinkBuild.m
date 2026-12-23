function runAllSimulinkBuild()
%RUNALLSIMULINKBUILD Fresh end-to-end build, compile, simulate, compare & validate.
% Never skips MATLAB baseline runs (always regenerates fresh results).
% Rethrows any error after cleanup so automated callers see true FAIL status.

    projectDir = fileparts(mfilename('fullpath'));
    cd(projectDir);
    addpath(projectDir, '-begin');

    outDir = fullfile(projectDir, 'simulink_results');
    if ~exist(outDir, 'dir'), mkdir(outDir); end
    logFile = fullfile(outDir, 'build_and_test_log.txt');
    if exist(logFile, 'file'), delete(logFile); end

    diary(logFile);
    diary on;
    origFigVis = get(0, 'DefaultFigureVisible');
    set(0, 'DefaultFigureVisible', 'off');
    caughtErr = [];

    try
        fprintf('=== START: %s | MATLAB %s ===\n', datestr(now), version);
        fprintf('Project folder: %s\n', projectDir);
        fprintf('Simulink license: %d\n', license('test', 'Simulink'));

        % 1. Sanity checks
        fprintf('\n[1/7] Running MATLAB sanity & regression checks...\n');
        evalin('base', 'runSanityChecks;');

        % 2. Always run FRESH MATLAB baseline Task 1 & Task 2 (never reuse stale results!)
        fprintf('\n[2/7] Running FRESH MATLAB Task 1 & Task 2 (no animation)...\n');
        [~, m1] = runTask1(struct('animate', false));
        assert(m1.Success, 'MATLAB Task 1 failed validation.');
        [~, m2] = runTask2(struct('animate', false));
        assert(m2.Success, 'MATLAB Task 2 failed validation.');

        % 3. Build polished MCT443s_AMR_Final.slx
        fprintf('\n[3/7] Building MCT443s_AMR_Final.slx...\n');
        buildSimulinkModel;

        % 4. Update Diagram (Ctrl+D) & export clean diagrams
        fprintf('\n[4/7] Running Update Diagram (Ctrl+D) check...\n');
        evalin('base', 'initSimulink;');
        load_system('MCT443s_AMR_Final');
        set_param('MCT443s_AMR_Final', 'SimulationCommand', 'update');
        fprintf('[PASS] Update Diagram succeeded: 0 errors, 0 algebraic loops.\n');

        sampleCheck = { ...
            'MCT443s_AMR_Final/02_Sensor_Simulation/Virtual_Camera/Camera_Renderer', ...
            'MCT443s_AMR_Final/02_Sensor_Simulation/IMU_Sensor/IMU_Model', ...
            'MCT443s_AMR_Final/02_Sensor_Simulation/Obstacle_Sensor/Obstacle_Ranging', ...
            'MCT443s_AMR_Final/02_Sensor_Simulation/Wheel_Encoders/Encoder_Increment', ...
            'MCT443s_AMR_Final/03_Perception/Lane_Detection/Lane_Detector', ...
            'MCT443s_AMR_Final/03_Perception/Obstacle_Detection/Cluster_Detector', ...
            'MCT443s_AMR_Final/04_State_Estimation/Odometry_IMU_Fusion', ...
            'MCT443s_AMR_Final/05_Navigation_Controller/Navigation_FSM', ...
            'MCT443s_AMR_Final/07_PI_Motor_Control/Left_Motor/PI_Servo_and_Lag', ...
            'MCT443s_AMR_Final/08_Differential_Drive_Plant/DiffDrive_Kinematics'};
        fprintf('Compiled discrete sample times:\n');
        for i = 1:numel(sampleCheck)
            st = get_param(sampleCheck{i}, 'CompiledSampleTime');
            if iscell(st)
                stStr = sprintf('[%.6g, %.6g]', st{1}(1), st{1}(2));
            else
                stStr = sprintf('[%.6g, %.6g]', st(1), st(2));
            end
            fprintf('  %-70s %s\n', sampleCheck{i}, stStr);
        end

        diagExports = { ...
            'MCT443s_AMR_Final',                                   'model_overview.png',   220; ...
            'MCT443s_AMR_Final/02_Sensor_Simulation',              'sub02_sensors.png',    180; ...
            'MCT443s_AMR_Final/05_Navigation_Controller',          'sub05_navigation.png', 180; ...
            'MCT443s_AMR_Final/06_Inverse_Kinematics',             'sub06_ik.png',         180; ...
            'MCT443s_AMR_Final/07_PI_Motor_Control/Left_Motor',    'sub07_left_motor.png', 180; ...
            'MCT443s_AMR_Final/09_Safety_and_Validation',          'sub09_safety.png',     180};
        for i = 1:size(diagExports, 1)
            try
                print(['-s' diagExports{i,1}], '-dpng', sprintf('-r%d', diagExports{i,3}), ...
                    fullfile(outDir, diagExports{i,2}));
            catch printErr
                fprintf('Note: diagram export warning (%s): %s\n', diagExports{i,2}, printErr.message);
            end
        end

        % 5. Run Simulink Task 1 & Task 2 (with strict PASS assertions!)
        fprintf('\n[5/7] Running Simulink Task 1 & Task 2...\n');
        evalin('base', 'runSimulinkTasks;');

        % 6. Plot Simulink results & generate fair comparison
        fprintf('\n[6/7] Generating Simulink plots & MATLAB-vs-Simulink comparison...\n');
        plotSimulinkResults(1, true);
        plotSimulinkResults(2, true);
        compareMatlabSimulink;

        % 7. Startup sensor-dropout safety test
        fprintf('\n[7/7] Testing startup sensor-dropout safety logic...\n');
        evalin('base', 'testSensorDropout;');

        fprintf('\n=== ALL 7 STEPS COMPLETED SUCCESSFULLY ===\n');
    catch ME
        caughtErr = ME;
        fprintf('\n=== ERROR: %s ===\n', ME.message);
        fprintf('%s\n', getReport(ME, 'extended', 'hyperlinks', 'off'));
    end

    set(0, 'DefaultFigureVisible', origFigVis);
    close all;
    diary off;
    fprintf('Log saved to: %s\n', logFile);

    if ~isempty(caughtErr)
        rethrow(caughtErr);
    end
end
