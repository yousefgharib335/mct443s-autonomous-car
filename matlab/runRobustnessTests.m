function resultsTable = runRobustnessTests()
%RUNROBUSTNESSTESTS Run offset, heading, IMU-noise, obstacle relocation and dropout tests.
% This suite runs MATLAB simulations; it does not pre-fill or assume PASS results.
    projectDir = fileparts(mfilename('fullpath'));
    addpath(projectDir, '-begin');

    % Load the parameter script from this exact project folder. This avoids
    % accidentally picking up a parameters.m from an older UPDATED folder.
    parameterScript = fullfile(projectDir, 'parameters.m');
    if ~exist(parameterScript, 'file')
        error('runRobustnessTests:MissingParameters', ...
            'Cannot find parameters.m beside runRobustnessTests.m: %s', projectDir);
    end
    % parameters.m is a script that assigns fields into variable p.
    % This launcher contains nested functions, so MATLAB uses a static
    % workspace and p must exist before RUN executes the script.
    p = struct();
    run(parameterScript);
    if ~exist('p', 'var') || ~isstruct(p) || ~isfield(p, 'rightLane')
        error('runRobustnessTests:InvalidParameters', ...
            'The parameters.m in this folder did not create the expected parameter struct p.');
    end

    % Keep robustness outputs beside this exact code build; do not depend on
    % an optional p.resultsDir field that may be absent in older parameter files.
    baseResults = fullfile(projectDir, 'results', 'robustness');
    fprintf('Robustness suite: %s\n', mfilename('fullpath'));
    fprintf('Parameters file:  %s\n', parameterScript);
    if ~exist(baseResults,'dir'), mkdir(baseResults); end

    testNames = {};
    successValues = [];
    finalX = [];
    finalY = [];
    lateralRMSE = [];
    completionTime = [];
    collisionCount = [];
    boundaryCount = [];
    laneChanges = [];
    firstSwitchX = [];
    secondSwitchX = [];

    fprintf('\nRunning Task 1 initial lateral offset test...\n');
    close all;
    override = struct('initialPoseTask1',[0;0.05;0], 'animate',false, ...
        'resultsDir',fullfile(baseResults,'task1_lateral_offset'));
    [~,m] = runTask1(override);
    appendResult('Task 1 lateral offset (5 cm)',m);

    fprintf('\nRunning Task 1 initial heading error test...\n');
    close all;
    override = struct('initialPoseTask1',[0;0.03;deg2rad(3)], 'animate',false, ...
        'resultsDir',fullfile(baseResults,'task1_heading_error'));
    [~,m] = runTask1(override);
    appendResult('Task 1 heading error (3 deg)',m);

    fprintf('\nRunning Task 1 increased IMU noise test...\n');
    close all;
    override = struct('imuNoiseStd',deg2rad(0.5), 'animate',false, ...
        'resultsDir',fullfile(baseResults,'task1_imu_noise'));
    [~,m] = runTask1(override);
    appendResult('Task 1 IMU noise (0.5 deg std)',m);

    fprintf('\nRunning nominal Task 2 baseline for trigger-position comparison...\n');
    close all;
    override = struct('animate',false, ...
        'resultsDir',fullfile(baseResults,'task2_nominal_baseline'));
    [baselineLog,baselineMetrics] = runTask2(override);
    appendResult('Task 2 nominal obstacle positions',baselineMetrics,baselineLog);

    fprintf('\nRunning Task 2 moved-obstacle test...\n');
    close all;
    override = struct('obstacles',[4.5 -0.20; 8.5 0.20], 'animate',false, ...
        'resultsDir',fullfile(baseResults,'task2_relocated_obstacles'));
    [relocatedLog,relocatedMetrics] = runTask2(override);
    appendResult('Task 2 relocated obstacles (4.5 / 8.5 m)',relocatedMetrics,relocatedLog);

    % Check that lane-change initiation locations move with the relocated obstacles.
    firstShift = firstSwitchX(end)-firstSwitchX(end-1);
    secondShift = secondSwitchX(end)-secondSwitchX(end-1);
    triggerShiftPassed = isfinite(firstShift) && isfinite(secondShift) && ...
                         firstShift > 0.20 && secondShift > 0.20;
    testNames{end+1,1} = 'Obstacle relocation shifts both lane-change triggers';
    successValues(end+1,1) = triggerShiftPassed;
    finalX(end+1,1) = NaN; finalY(end+1,1) = NaN;
    lateralRMSE(end+1,1) = NaN; completionTime(end+1,1) = NaN;
    collisionCount(end+1,1) = NaN; boundaryCount(end+1,1) = NaN;
    laneChanges(end+1,1) = NaN;
    firstSwitchX(end+1,1) = firstShift; secondSwitchX(end+1,1) = secondShift;

    % Sensor errors that the camera correction must absorb, and the LiDAR option.
    sensorCases = { ...
        'Task 2 IMU error +1 deg',        struct('imuBias',deg2rad(1)); ...
        'Task 2 IMU error -1 deg',        struct('imuBias',deg2rad(-1)); ...
        'Task 2 IMU error +2 deg',        struct('imuBias',deg2rad(2)); ...
        'Task 2 encoders 0.6 % too far',  struct('encoderScaleError',0.006); ...
        'Task 2 encoders 0.6 % too short',struct('encoderScaleError',-0.006); ...
        'Task 2 with LiDAR',              struct('obstacleSensor','lidar')};
    for c = 1:size(sensorCases,1)
        fprintf('\nRunning %s...\n', sensorCases{c,1});
        close all;
        override = sensorCases{c,2};
        override.animate = false;
        override.resultsDir = fullfile(baseResults,sprintf('task2_sensor_case%d',c));
        [caseLog,m] = runTask2(override);
        appendResult(sensorCases{c,1},m,caseLog);
    end

    % Isolated fail-safe test: stale sensor input must not produce forward motion.
    fprintf('\nRunning Task 2 sensor-dropout fail-safe test...\n');
    [vSafe,~,dropState] = task2Controller([0;p.rightLane;0],0,true,0, ...
        zeros(0,2),[],p,true,false);
    dropoutPassed = (vSafe == 0) && strcmp(dropState.label,'waiting_for_sensors');
    testNames{end+1,1} = 'Task 2 stale-sensor safe stop';
    successValues(end+1,1) = dropoutPassed;
    finalX(end+1,1) = NaN; finalY(end+1,1) = NaN;
    lateralRMSE(end+1,1) = NaN; completionTime(end+1,1) = NaN;
    collisionCount(end+1,1) = NaN; boundaryCount(end+1,1) = NaN;
    laneChanges(end+1,1) = NaN;
    firstSwitchX(end+1,1) = NaN; secondSwitchX(end+1,1) = NaN;

    resultsTable = table(testNames, logical(successValues), finalX, finalY, ...
        lateralRMSE, completionTime, collisionCount, boundaryCount, laneChanges, ...
        firstSwitchX, secondSwitchX, ...
        'VariableNames',{'Test','Pass','FinalX_m','FinalY_m','LateralRMSE_m', ...
        'CompletionTime_s','CollisionEvents','BoundaryEvents','LaneChanges', ...
        'FirstLaneChangeX_m','SecondLaneChangeX_m'});

    if ~exist(baseResults,'dir'), mkdir(baseResults); end
    save(fullfile(baseResults,'robustness_summary.mat'),'resultsTable');
    writetable(resultsTable,fullfile(baseResults,'robustness_summary.csv'));
    fprintf('\nRobustness test summary saved to: %s\n',baseResults);
    disp(resultsTable);

    function appendResult(name, metric, logData)
        if nargin < 3, logData = struct(); end
        testNames{end+1,1} = name;
        successValues(end+1,1) = metric.Success;
        finalX(end+1,1) = metric.FinalX;
        finalY(end+1,1) = metric.FinalY;
        lateralRMSE(end+1,1) = metric.RMSE_Lateral;
        completionTime(end+1,1) = metric.CompletionTime;
        collisionCount(end+1,1) = metric.CollisionCount;
        boundaryCount(end+1,1) = metric.BoundaryViolationCount;
        laneChanges(end+1,1) = metric.LaneChangesCompleted;
        [xFirst,xSecond] = extractSwitchPositions(logData);
        firstSwitchX(end+1,1) = xFirst;
        secondSwitchX(end+1,1) = xSecond;
    end

    function [xFirst,xSecond] = extractSwitchPositions(logData)
        xFirst = NaN; xSecond = NaN;
        if ~isfield(logData,'stateLabel'), return; end
        idx = find(strcmp(logData.stateLabel,'switching_left'),1,'first');
        if ~isempty(idx), xFirst = logData.x(idx); end
        idx = find(strcmp(logData.stateLabel,'switching_right'),1,'first');
        if ~isempty(idx), xSecond = logData.x(idx); end
    end
end
