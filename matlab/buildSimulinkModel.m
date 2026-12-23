function buildSimulinkModel()
%BUILDSIMULINKMODEL Programmatically construct MCT443s_AMR_Final.slx.
% Builds all 10 color-coded subsystems, native Inverse Kinematics,
% multi-rate ZOH and Rate Transitions, real sensor freshness checking,
% extrinsic wrappers to the validated MATLAB algorithms, Scopes, and
% To Workspace Timeseries logging.

    projectDir = fileparts(mfilename('fullpath'));
    cd(projectDir);
    addpath(projectDir);
    initSimulink;

    model = 'MCT443s_AMR_Final';
    slxPath = fullfile(projectDir, [model '.slx']);

    if bdIsLoaded(model)
        close_system(model, 0);
    end
    if exist(slxPath, 'file')
        delete(slxPath);
    end

    new_system(model);
    load_system(model);

    % ---- Solver & Model Configuration (Section 3) ----
    set_param(model, ...
        'StartTime', '0', ...
        'StopTime', 'Tstop', ...
        'SolverType', 'Fixed-step', ...
        'Solver', 'FixedStepDiscrete', ...
        'FixedStep', 'Ts', ...
        'SimulationMode', 'normal', ...
        'EnableMultiTasking', 'off', ...
        'AlgebraicLoopMsg', 'error', ...
        'ArtificialAlgebraicLoopMsg', 'error', ...
        'SaveTime', 'on', ...
        'SaveOutput', 'on', ...
        'ReturnWorkspaceOutputs', 'on', ...
        'PreLoadFcn', 'd_ = fileparts(get_param(bdroot,''FileName'')); if isempty(d_), d_ = pwd; end; addpath(d_,''-begin''); clear d_; initSimulink;', ...
        'InitFcn', 'if ~exist(''Ts'',''var''), initSimulink; end', ...
        'Description', 'MCT443s Autonomous Mobile Robot Final Simulink Model (Task 1 & Task 2)');

    % Color palette (Section 4)
    cBlue   = '[0.80, 0.90, 1.00]';
    cPurple = '[0.90, 0.84, 0.98]';
    cYellow = '[1.00, 0.97, 0.78]';
    cGreen  = '[0.82, 0.95, 0.82]';
    cRed    = '[1.00, 0.82, 0.82]';

    % ---- Top-Level Title Annotation (Section 19) ----
    titleText = sprintf([ ...
        'MCT443s - Design of Autonomous Systems\n' ...
        'Autonomous Mobile Robot Simulation\n' ...
        'Task 1: Camera-based Lane Following  |  Task 2: Sensor-triggered Obstacle Avoidance\n' ...
        'Differential Drive  |  PI Speed Control  |  Multi-rate Sensors  |  State Estimation\n' ...
        'MATLAB / Simulink Implementation (Normal Mode)']);
    ann = Simulink.Annotation(model, titleText);
    ann.Position = [40, 20, 1200, 125];
    ann.FontSize = 13;
    ann.FontWeight = 'bold';
    ann.HorizontalAlignment = 'left';
    ann.BackgroundColor = '[0.95, 0.97, 1.00]';
    ann.DropShadow = 'on';

    % ---- Create the 10 Main Subsystems (Section 4) ----
    s01 = makeSub(model, '01_Scenario_Manager',            [40,   230, 220,  390], cBlue);
    s02 = makeSub(model, '02_Sensor_Simulation',           [300,  160, 520,  470], cBlue);
    s03 = makeSub(model, '03_Perception',                  [600,  165, 790,  330], cPurple);
    s04 = makeSub(model, '04_State_Estimation',            [600,  380, 790,  500], cPurple);
    s05 = makeSub(model, '05_Navigation_Controller',       [880,  160, 1140, 530], cYellow);
    s06 = makeSub(model, '06_Inverse_Kinematics',          [1220, 180, 1400, 290], cGreen);
    s07 = makeSub(model, '07_PI_Motor_Control',            [1480, 180, 1660, 290], cGreen);
    s08 = makeSub(model, '08_Differential_Drive_Plant',    [1740, 180, 1950, 325], cGreen);
    s09 = makeSub(model, '09_Safety_and_Validation',       [1220, 560, 1480, 745], cRed);
    s10 = makeSub(model, '10_Data_Logging_and_Monitoring', [1600, 410, 1930, 960], cBlue);

    % Make subsystem labels readable & hide messy miniature previews
    for ss = {s01, s02, s03, s04, s05, s06, s07, s08, s09, s10}
        set_param(ss{1}, 'FontSize', '10', 'FontWeight', 'bold', ...
            'ShowPortLabels', 'FromPortBlockName', ...
            'ContentPreviewEnabled', 'off');
    end

    %% ====================================================================
    %  01 — Scenario Manager (Section 5)
    %% ====================================================================
    buildConstantOut(s01, 'Task_Const',        'taskID',      'Task',           1, [40, 40,  140, 70],  [260, 48,  290, 62]);
    buildConstantOut(s01, 'InitPose_Const',    'initialPose', 'InitialPose',    2, [40, 110, 140, 140], [260, 118, 290, 132]);
    buildConstantOut(s01, 'RefSpeed_Const',    'vRef',        'ReferenceSpeed', 3, [40, 180, 140, 210], [260, 188, 290, 202]);
    buildConstantOut(s01, 'TrackLength_Const', 'trackLength', 'TrackLength',    4, [40, 250, 140, 280], [260, 258, 290, 272]);

    %% ====================================================================
    %  02 — Sensor Simulation (Section 6)
    %% ====================================================================
    addIn(s02, 'pose', 1, [30, 110, 60, 124]);
    addIn(s02, 'task', 2, [30, 160, 60, 174]);
    addIn(s02, 'wL',   3, [30, 410, 60, 424]);
    addIn(s02, 'wR',   4, [30, 450, 60, 464]);

    % 2.1 Virtual Camera (20 Hz)
    subCam = makeSub(s02, 'Virtual_Camera', [190, 50, 390, 150], cBlue);
    addIn(subCam, 'pose', 1, [30, 40, 60, 54]);
    addIn(subCam, 'task', 2, [30, 100, 60, 114]);
    add_block('simulink/Discrete/Zero-Order Hold', [subCam '/ZOH_Pose'], ...
        'SampleTime', 'Tcamera', 'Position', [110, 32, 145, 62]);
    add_block('simulink/Discrete/Zero-Order Hold', [subCam '/ZOH_Task'], ...
        'SampleTime', 'Tcamera', 'Position', [110, 92, 145, 122]);
    camFcn = [subCam '/Camera_Renderer'];
    add_block('simulink/User-Defined Functions/MATLAB Function', camFcn, ...
        'Position', [200, 30, 360, 125]);
    configureEMChart(camFcn, sprintf([ ...
        'function imageGray = fcn(pose, task)\n' ...
        'coder.extrinsic(''slCamera'');\n' ...
        'imageGray = zeros(240, 320, ''uint8'');\n' ...
        'imageGray = slCamera(pose, task);\n' ...
        'end\n']), {});
    add_block('simulink/Sources/Digital Clock', [subCam '/Camera_Clock'], ...
        'SampleTime', 'Tcamera', 'Position', [240, 155, 310, 185]);
    addOut(subCam, 'imageGray',  1, [420, 70,  450, 84]);
    addOut(subCam, 'cameraTime', 2, [420, 163, 450, 177]);
    wire(subCam, 'pose/1', 'ZOH_Pose/1');
    wire(subCam, 'task/1', 'ZOH_Task/1');
    wire(subCam, 'ZOH_Pose/1', 'Camera_Renderer/1');
    wire(subCam, 'ZOH_Task/1', 'Camera_Renderer/2');
    wire(subCam, 'Camera_Renderer/1', 'imageGray/1');
    wire(subCam, 'Camera_Clock/1', 'cameraTime/1');

    % 2.2 IMU Sensor (50 Hz) — reuses imuSensor.m via slImu
    subImu = makeSub(s02, 'IMU_Sensor', [190, 180, 390, 260], cBlue);
    addIn(subImu, 'pose', 1, [30, 45, 60, 59]);
    add_block('simulink/Discrete/Zero-Order Hold', [subImu '/ZOH_Pose'], ...
        'SampleTime', 'Timu', 'Position', [110, 37, 145, 67]);
    imuFcn = [subImu '/IMU_Model'];
    add_block('simulink/User-Defined Functions/MATLAB Function', imuFcn, ...
        'Position', [200, 30, 360, 95]);
    configureEMChart(imuFcn, sprintf([ ...
        'function yawMeasured = fcn(pose)\n' ...
        'coder.extrinsic(''slImu'');\n' ...
        'yawMeasured = 0.0;\n' ...
        'yawMeasured = slImu(pose(3));\n' ...
        'end\n']), {});
    add_block('simulink/Sources/Digital Clock', [subImu '/IMU_Clock'], ...
        'SampleTime', 'Timu', 'Position', [240, 125, 310, 155]);
    addOut(subImu, 'yawMeasured', 1, [420, 55,  450, 69]);
    addOut(subImu, 'imuTime',     2, [420, 133, 450, 147]);
    wire(subImu, 'pose/1', 'ZOH_Pose/1');
    wire(subImu, 'ZOH_Pose/1', 'IMU_Model/1');
    wire(subImu, 'IMU_Model/1', 'yawMeasured/1');
    wire(subImu, 'IMU_Clock/1', 'imuTime/1');

    % 2.3 Obstacle Sensor (15 Hz) with native scan sequence counter
    subLid = makeSub(s02, 'Obstacle_Sensor', [190, 285, 390, 385], cBlue);
    addIn(subLid, 'pose', 1, [30, 40, 60, 54]);
    addIn(subLid, 'task', 2, [30, 100, 60, 114]);
    add_block('simulink/Discrete/Zero-Order Hold', [subLid '/ZOH_Pose'], ...
        'SampleTime', 'Tlidar', 'Position', [110, 32, 145, 62]);
    add_block('simulink/Discrete/Zero-Order Hold', [subLid '/ZOH_Task'], ...
        'SampleTime', 'Tlidar', 'Position', [110, 92, 145, 122]);
    lidFcn = [subLid '/Obstacle_Ranging'];
    add_block('simulink/User-Defined Functions/MATLAB Function', lidFcn, ...
        'Position', [200, 30, 360, 125]);
    configureEMChart(lidFcn, sprintf([ ...
        'function ranges = fcn(pose, task)\n' ...
        'coder.extrinsic(''slObstacleSensor'');\n' ...
        'ranges = zeros(161, 1);\n' ...
        'ranges = slObstacleSensor(pose, task);\n' ...
        'end\n']), {});
    % Scan counter: Unit Delay (IC=0, Tlidar) + Constant(1) -> Add -> lidarSeq
    add_block('simulink/Sources/Constant', [subLid '/One'], ...
        'Value', '1', 'SampleTime', 'inf', 'Position', [110, 165, 145, 195]);
    add_block('simulink/Math Operations/Add', [subLid '/Seq_Add'], ...
        'Inputs', '++', 'Position', [215, 170, 250, 215]);
    add_block('simulink/Discrete/Unit Delay', [subLid '/Seq_Delay'], ...
        'InitialCondition', '0', 'SampleTime', 'Tlidar', 'Position', [215, 240, 250, 275]);
    add_block('simulink/Sources/Digital Clock', [subLid '/LiDAR_Clock'], ...
        'SampleTime', 'Tlidar', 'Position', [240, 305, 310, 335]);
    addOut(subLid, 'ranges',    1, [420, 70,  450, 84]);
    addOut(subLid, 'lidarSeq',  2, [420, 188, 450, 202]);
    addOut(subLid, 'lidarTime', 3, [420, 313, 450, 327]);
    wire(subLid, 'pose/1', 'ZOH_Pose/1');
    wire(subLid, 'task/1', 'ZOH_Task/1');
    wire(subLid, 'ZOH_Pose/1', 'Obstacle_Ranging/1');
    wire(subLid, 'ZOH_Task/1', 'Obstacle_Ranging/2');
    wire(subLid, 'Obstacle_Ranging/1', 'ranges/1');
    wire(subLid, 'One/1', 'Seq_Add/1');
    wire(subLid, 'Seq_Delay/1', 'Seq_Add/2');
    wire(subLid, 'Seq_Add/1', 'Seq_Delay/1');
    wire(subLid, 'Seq_Add/1', 'lidarSeq/1');
    wire(subLid, 'LiDAR_Clock/1', 'lidarTime/1');

    % 2.4 Wheel Encoders (300 Hz)
    subEnc = makeSub(s02, 'Wheel_Encoders', [190, 405, 390, 475], cBlue);
    addIn(subEnc, 'wL', 1, [30, 35, 60, 49]);
    addIn(subEnc, 'wR', 2, [30, 80, 60, 94]);
    encFcn = [subEnc '/Encoder_Increment'];
    add_block('simulink/User-Defined Functions/MATLAB Function', encFcn, ...
        'Position', [150, 25, 330, 105]);
    configureEMChart(encFcn, sprintf([ ...
        'function ds = fcn(wL, wR, r, Ts)\n' ...
        'ds = r * (wL + wR) * Ts / 2;\n' ...
        'end\n']), {'r', 'Ts'});
    addOut(subEnc, 'ds', 1, [400, 58, 430, 72]);
    wire(subEnc, 'wL/1', 'Encoder_Increment/1');
    wire(subEnc, 'wR/1', 'Encoder_Increment/2');
    wire(subEnc, 'Encoder_Increment/1', 'ds/1');

    % Wire inner sensor subsystems to s02 ports
    addOut(s02, 'imageGray',   1, [500, 65,  530, 79]);
    addOut(s02, 'cameraTime',  2, [500, 115, 530, 129]);
    addOut(s02, 'yawMeasured', 3, [500, 193, 530, 207]);
    addOut(s02, 'imuTime',     4, [500, 233, 530, 247]);
    addOut(s02, 'ranges',      5, [500, 295, 530, 309]);
    addOut(s02, 'lidarSeq',    6, [500, 328, 530, 342]);
    addOut(s02, 'lidarTime',   7, [500, 360, 530, 374]);
    addOut(s02, 'ds',          8, [500, 433, 530, 447]);

    wire(s02, 'pose/1', 'Virtual_Camera/1');
    wire(s02, 'task/1', 'Virtual_Camera/2');
    wire(s02, 'pose/1', 'IMU_Sensor/1');
    wire(s02, 'pose/1', 'Obstacle_Sensor/1');
    wire(s02, 'task/1', 'Obstacle_Sensor/2');
    wire(s02, 'wL/1',   'Wheel_Encoders/1');
    wire(s02, 'wR/1',   'Wheel_Encoders/2');

    wire(s02, 'Virtual_Camera/1', 'imageGray/1');
    wire(s02, 'Virtual_Camera/2', 'cameraTime/1');
    wire(s02, 'IMU_Sensor/1',     'yawMeasured/1');
    wire(s02, 'IMU_Sensor/2',     'imuTime/1');
    wire(s02, 'Obstacle_Sensor/1',   'ranges/1');
    wire(s02, 'Obstacle_Sensor/2',   'lidarSeq/1');
    wire(s02, 'Obstacle_Sensor/3',   'lidarTime/1');
    wire(s02, 'Wheel_Encoders/1', 'ds/1');

    %% ====================================================================
    %  03 — Perception (Section 7)
    %% ====================================================================
    addIn(s03, 'imageGray', 1, [30, 70, 60, 84]);
    addIn(s03, 'ranges',    2, [30, 200, 60, 214]);

    % 3.1 Lane Detection (20 Hz)
    subLane = makeSub(s03, 'Lane_Detection', [160, 35, 360, 125], cPurple);
    addIn(subLane, 'imageGray', 1, [30, 50, 60, 64]);
    add_block('simulink/Discrete/Zero-Order Hold', [subLane '/ZOH_Image'], ...
        'SampleTime', 'Tcamera', 'Position', [100, 42, 135, 72]);
    laneFcn = [subLane '/Lane_Detector'];
    add_block('simulink/User-Defined Functions/MATLAB Function', laneFcn, ...
        'Position', [185, 25, 365, 95]);
    configureEMChart(laneFcn, sprintf([ ...
        'function [cameraError, found] = fcn(imageGray)\n' ...
        'coder.extrinsic(''slLaneDetection'');\n' ...
        'cameraError = 0.0;\n' ...
        'found = false;\n' ...
        '[cameraError, found] = slLaneDetection(imageGray);\n' ...
        'end\n']), {});
    addOut(subLane, 'cameraError', 1, [420, 38, 450, 52]);
    addOut(subLane, 'found',       2, [420, 70, 450, 84]);
    wire(subLane, 'imageGray/1', 'ZOH_Image/1');
    wire(subLane, 'ZOH_Image/1', 'Lane_Detector/1');
    wire(subLane, 'Lane_Detector/1', 'cameraError/1');
    wire(subLane, 'Lane_Detector/2', 'found/1');

    % 3.2 Obstacle Detection (15 Hz)
    subObs = makeSub(s03, 'Obstacle_Detection', [160, 165, 360, 255], cPurple);
    addIn(subObs, 'ranges', 1, [30, 50, 60, 64]);
    add_block('simulink/Discrete/Zero-Order Hold', [subObs '/ZOH_Ranges'], ...
        'SampleTime', 'Tlidar', 'Position', [100, 42, 135, 72]);
    obsFcn = [subObs '/Cluster_Detector'];
    add_block('simulink/User-Defined Functions/MATLAB Function', obsFcn, ...
        'Position', [185, 25, 365, 95]);
    configureEMChart(obsFcn, sprintf([ ...
        'function [clusters, count] = fcn(ranges)\n' ...
        'coder.extrinsic(''slObstacleDetection'');\n' ...
        'clusters = zeros(54, 2);\n' ...
        'count = 0.0;\n' ...
        '[clusters, count] = slObstacleDetection(ranges);\n' ...
        'end\n']), {});
    addOut(subObs, 'clusters', 1, [420, 38, 450, 52]);
    addOut(subObs, 'count',    2, [420, 70, 450, 84]);
    wire(subObs, 'ranges/1', 'ZOH_Ranges/1');
    wire(subObs, 'ZOH_Ranges/1', 'Cluster_Detector/1');
    wire(subObs, 'Cluster_Detector/1', 'clusters/1');
    wire(subObs, 'Cluster_Detector/2', 'count/1');

    addOut(s03, 'cameraError', 1, [450, 50,  480, 64]);
    addOut(s03, 'cameraFound', 2, [450, 95,  480, 109]);
    addOut(s03, 'clusters',    3, [450, 180, 480, 194]);
    addOut(s03, 'obsCount',    4, [450, 225, 480, 239]);
    wire(s03, 'imageGray/1',          'Lane_Detection/1');
    wire(s03, 'ranges/1',             'Obstacle_Detection/1');
    wire(s03, 'Lane_Detection/1',     'cameraError/1');
    wire(s03, 'Lane_Detection/2',     'cameraFound/1');
    wire(s03, 'Obstacle_Detection/1', 'clusters/1');
    wire(s03, 'Obstacle_Detection/2', 'obsCount/1');

    %% ====================================================================
    %  04 — State Estimation (Section 8, 300 Hz base + 30 Hz update)
    %% ====================================================================
    addIn(s04, 'ds',          1, [30, 55,  60, 69]);
    addIn(s04, 'yaw',         2, [30, 115, 60, 129]);
    addIn(s04, 'initialPose', 3, [30, 175, 60, 189]);

    add_block('simulink/Signal Attributes/Rate Transition', [s04 '/RT_Yaw_to_300Hz'], ...
        'OutPortSampleTime', 'Ts', 'Position', [100, 102, 140, 142]);
    add_block('simulink/Sources/Digital Clock', [s04 '/Odom_Clock'], ...
        'SampleTime', 'Ts', 'Position', [85, 225, 155, 255]);

    estFcn = [s04 '/Odometry_IMU_Fusion'];
    add_block('simulink/User-Defined Functions/MATLAB Function', estFcn, ...
        'Position', [210, 40, 410, 255]);
    configureEMChart(estFcn, sprintf([ ...
        'function [estimate, odomTime] = fcn(ds, yaw, initialPose, tNow, Ts, odomSteps)\n' ...
        'coder.extrinsic(''slEstimator'');\n' ...
        'persistent poseHat distanceSum counter lastOdomTime\n' ...
        'if isempty(counter)\n' ...
        '    counter = 0.0;\n' ...
        '    distanceSum = 0.0;\n' ...
        '    poseHat = zeros(3, 1);\n' ...
        '    poseHat(:) = initialPose;\n' ...
        '    lastOdomTime = 0.0;\n' ...
        'end\n' ...
        'estimate = poseHat;\n' ...
        'odomTime = lastOdomTime;\n' ...
        'distanceSum = distanceSum + ds;\n' ...
        'counter = counter + 1.0;\n' ...
        'if counter >= odomSteps\n' ...
        '    poseHat = slEstimator(poseHat, distanceSum, yaw);\n' ...
        '    distanceSum = 0.0;\n' ...
        '    counter = 0.0;\n' ...
        '    lastOdomTime = tNow + Ts;\n' ...
        'end\n' ...
        'end\n']), {'Ts', 'odomSteps'});

    addOut(s04, 'estimate', 1, [480, 90,  510, 104]);
    addOut(s04, 'odomTime', 2, [480, 195, 510, 209]);

    wire(s04, 'ds/1',          'Odometry_IMU_Fusion/1');
    wire(s04, 'yaw/1',         'RT_Yaw_to_300Hz/1');
    wire(s04, 'RT_Yaw_to_300Hz/1', 'Odometry_IMU_Fusion/2');
    wire(s04, 'initialPose/1', 'Odometry_IMU_Fusion/3');
    wire(s04, 'Odom_Clock/1',  'Odometry_IMU_Fusion/4');
    wire(s04, 'Odometry_IMU_Fusion/1', 'estimate/1');
    wire(s04, 'Odometry_IMU_Fusion/2', 'odomTime/1');

    %% ====================================================================
    %  05 — Navigation Controller (Section 9, 20 Hz)
    %% ====================================================================
    inNames05 = {'task', 'estimate', 'cameraError', 'cameraFound', 'yaw', ...
                 'clusters', 'obsCount', 'cameraTime', 'imuTime', ...
                 'odomTime', 'lidarTime', 'lidarSeq'};
    for k = 1:numel(inNames05)
        yk = 40 + (k-1)*55;
        addIn(s05, inNames05{k}, k, [30, yk, 60, yk+14]);
        if k >= 2
            % Use Integrity='on', Deterministic='off' so non-integer-multiple
            % sensor rates (15 Hz LiDAR, 50 Hz IMU -> 20 Hz Control) transfer
            % the latest sample cleanly with zero-order hold semantics.
            add_block('simulink/Signal Attributes/Rate Transition', ...
                [s05 '/RT_' inNames05{k}], ...
                'OutPortSampleTime', 'Tcontrol', ...
                'Integrity', 'on', ...
                'Deterministic', 'off', ...
                'Position', [100, yk-8, 138, yk+22]);
            wire(s05, [inNames05{k} '/1'], ['RT_' inNames05{k} '/1']);
        end
    end

    % Control Clock (20 Hz)
    add_block('simulink/Sources/Digital Clock', [s05 '/Control_Clock'], ...
        'SampleTime', 'Tcontrol', 'Position', [85, 710, 155, 740]);

    % Reset pulse at t == 0
    add_block('simulink/Logic and Bit Operations/Compare To Constant', ...
        [s05 '/Reset_At_t0'], 'relop', '==', 'const', '0', ...
        'OutDataTypeStr', 'boolean', 'Position', [240, 710, 310, 740]);
    wire(s05, 'Control_Clock/1', 'Reset_At_t0/1');

    % New LiDAR scan detector: lidarSeq > prev(lidarSeq) at 20 Hz
    add_block('simulink/Discrete/Unit Delay', [s05 '/Prev_LiDAR_Seq'], ...
        'InitialCondition', '0', 'SampleTime', 'Tcontrol', ...
        'Position', [240, 645, 275, 680]);
    add_block('simulink/Logic and Bit Operations/Relational Operator', ...
        [s05 '/New_Scan_Check'], 'Operator', '>', ...
        'OutDataTypeStr', 'boolean', 'Position', [320, 632, 355, 672]);
    wire(s05, 'RT_lidarSeq/1', 'New_Scan_Check/1');
    wire(s05, 'RT_lidarSeq/1', 'Prev_LiDAR_Seq/1');
    wire(s05, 'Prev_LiDAR_Seq/1', 'New_Scan_Check/2');

    % Real Sensor Freshness Check Subsystem (native Simulink blocks)
    subFresh = makeSub(s05, 'Sensor_Freshness_Check', [230, 420, 420, 600], cYellow);
    addIn(subFresh, 'tNow',       1, [30, 35,  60, 49]);
    addIn(subFresh, 'cameraTime', 2, [30, 85,  60, 99]);
    addIn(subFresh, 'imuTime',    3, [30, 145, 60, 159]);
    addIn(subFresh, 'odomTime',   4, [30, 205, 60, 219]);
    addIn(subFresh, 'lidarTime',  5, [30, 265, 60, 279]);
    addIn(subFresh, 'task',       6, [30, 325, 60, 339]);

    timeNames = {'Cam', 'IMU', 'Odom', 'LiDAR'};
    timePorts = {'cameraTime/1', 'imuTime/1', 'odomTime/1', 'lidarTime/1'};
    for j = 1:4
        yj = 75 + (j-1)*60;
        add_block('simulink/Math Operations/Subtract', [subFresh '/Age_' timeNames{j}], ...
            'Position', [130, yj-10, 165, yj+20]);
        add_block('simulink/Logic and Bit Operations/Compare To Constant', ...
            [subFresh '/Fresh_' timeNames{j}], 'relop', '<=', 'const', 'sensorTimeout', ...
            'OutDataTypeStr', 'boolean', 'Position', [200, yj-10, 285, yj+20]);
        wire(subFresh, 'tNow/1', ['Age_' timeNames{j} '/1']);
        wire(subFresh, timePorts{j}, ['Age_' timeNames{j} '/2']);
        wire(subFresh, ['Age_' timeNames{j} '/1'], ['Fresh_' timeNames{j} '/1']);
    end
    add_block('simulink/Logic and Bit Operations/Compare To Constant', ...
        [subFresh '/Is_Task1'], 'relop', '==', 'const', '1', ...
        'OutDataTypeStr', 'boolean', 'Position', [200, 317, 285, 347]);
    add_block('simulink/Logic and Bit Operations/Logical Operator', ...
        [subFresh '/LiDAR_Or_Task1'], 'Operator', 'OR', 'Inputs', '2', ...
        'Position', [330, 265, 365, 320]);
    add_block('simulink/Logic and Bit Operations/Logical Operator', ...
        [subFresh '/All_Fresh_AND'], 'Operator', 'AND', 'Inputs', '4', ...
        'Position', [415, 115, 455, 260]);
    addOut(subFresh, 'sensorsFresh', 1, [500, 180, 530, 194]);

    wire(subFresh, 'task/1', 'Is_Task1/1');
    wire(subFresh, 'Fresh_LiDAR/1', 'LiDAR_Or_Task1/1');
    wire(subFresh, 'Is_Task1/1', 'LiDAR_Or_Task1/2');
    wire(subFresh, 'Fresh_Cam/1', 'All_Fresh_AND/1');
    wire(subFresh, 'Fresh_IMU/1', 'All_Fresh_AND/2');
    wire(subFresh, 'Fresh_Odom/1', 'All_Fresh_AND/3');
    wire(subFresh, 'LiDAR_Or_Task1/1', 'All_Fresh_AND/4');
    wire(subFresh, 'All_Fresh_AND/1', 'sensorsFresh/1');

    wire(s05, 'Control_Clock/1', 'Sensor_Freshness_Check/1');
    wire(s05, 'RT_cameraTime/1', 'Sensor_Freshness_Check/2');
    wire(s05, 'RT_imuTime/1',    'Sensor_Freshness_Check/3');
    wire(s05, 'RT_odomTime/1',   'Sensor_Freshness_Check/4');
    wire(s05, 'RT_lidarTime/1',  'Sensor_Freshness_Check/5');
    wire(s05, 'task/1',          'Sensor_Freshness_Check/6');

    % Main Navigation Logic MATLAB Function block (20 Hz)
    navFcn = [s05 '/Navigation_FSM'];
    add_block('simulink/User-Defined Functions/MATLAB Function', navFcn, ...
        'Position', [520, 40, 740, 520]);
    configureEMChart(navFcn, sprintf([ ...
        'function [v, omega, yRef, nChanges, mode] = fcn( ...\n' ...
        '    task, estimate, cameraError, cameraFound, yaw, ...\n' ...
        '    clusters, count, newScan, sensorsFresh, reset)\n' ...
        'coder.extrinsic(''slNavigation'');\n' ...
        'v = 0.0;\n' ...
        'omega = 0.0;\n' ...
        'yRef = 0.0;\n' ...
        'nChanges = 0.0;\n' ...
        'mode = 0.0;\n' ...
        '[v, omega, yRef, nChanges, mode] = slNavigation( ...\n' ...
        '    task, estimate, cameraError, cameraFound, yaw, ...\n' ...
        '    clusters, count, newScan, sensorsFresh, reset);\n' ...
        'end\n']), {});

    wire(s05, 'task/1',           'Navigation_FSM/1');
    wire(s05, 'RT_estimate/1',    'Navigation_FSM/2');
    wire(s05, 'RT_cameraError/1', 'Navigation_FSM/3');
    wire(s05, 'RT_cameraFound/1', 'Navigation_FSM/4');
    wire(s05, 'RT_yaw/1',         'Navigation_FSM/5');
    wire(s05, 'RT_clusters/1',    'Navigation_FSM/6');
    wire(s05, 'RT_obsCount/1',    'Navigation_FSM/7');
    wire(s05, 'New_Scan_Check/1', 'Navigation_FSM/8');
    wire(s05, 'Sensor_Freshness_Check/1', 'Navigation_FSM/9');
    wire(s05, 'Reset_At_t0/1',    'Navigation_FSM/10');

    outNames05 = {'vCmd', 'omegaCmd', 'yRef', 'nChanges', 'mode', 'sensorsFresh', 'newScan'};
    for k = 1:5
        yk = 80 + (k-1)*90;
        addOut(s05, outNames05{k}, k, [810, yk, 840, yk+14]);
        wire(s05, sprintf('Navigation_FSM/%d', k), [outNames05{k} '/1']);
    end
    addOut(s05, 'sensorsFresh', 6, [810, 560, 840, 574]);
    addOut(s05, 'newScan',      7, [810, 645, 840, 659]);
    wire(s05, 'Sensor_Freshness_Check/1', 'sensorsFresh/1');
    wire(s05, 'New_Scan_Check/1', 'newScan/1');

    %% ====================================================================
    %  06 — Inverse Kinematics (Section 10, 100% Native Simulink Blocks)
    %% ====================================================================
    addIn(s06, 'v',     1, [30, 65,  60, 79]);
    addIn(s06, 'omega', 2, [30, 155, 60, 169]);

    add_block('simulink/Math Operations/Gain', [s06 '/Half_Wheelbase'], ...
        'Gain', 'b/2', 'Position', [120, 142, 185, 182]);
    add_block('simulink/Math Operations/Sum', [s06 '/Sum_Left'], ...
        'Inputs', '+-', 'Position', [260, 55, 295, 105]);
    add_block('simulink/Math Operations/Sum', [s06 '/Sum_Right'], ...
        'Inputs', '++', 'Position', [260, 155, 295, 205]);
    add_block('simulink/Math Operations/Gain', [s06 '/Inv_Radius_L'], ...
        'Gain', '1/r', 'Position', [360, 60, 425, 100]);
    add_block('simulink/Math Operations/Gain', [s06 '/Inv_Radius_R'], ...
        'Gain', '1/r', 'Position', [360, 160, 425, 200]);

    addOut(s06, 'wLRef', 1, [490, 73,  520, 87]);
    addOut(s06, 'wRRef', 2, [490, 173, 520, 187]);

    wire(s06, 'omega/1',        'Half_Wheelbase/1');
    wire(s06, 'v/1',            'Sum_Left/1');
    wire(s06, 'Half_Wheelbase/1','Sum_Left/2');
    wire(s06, 'v/1',            'Sum_Right/1');
    wire(s06, 'Half_Wheelbase/1','Sum_Right/2');
    wire(s06, 'Sum_Left/1',     'Inv_Radius_L/1');
    wire(s06, 'Sum_Right/1',    'Inv_Radius_R/1');
    wire(s06, 'Inv_Radius_L/1', 'wLRef/1');
    wire(s06, 'Inv_Radius_R/1', 'wRRef/1');

    %% ====================================================================
    %  07 — PI Motor Control (Section 11, 300 Hz, Anti-Windup + 1st-order Lag)
    %% ====================================================================
    addIn(s07, 'wLRef', 1, [30, 65,  60, 79]);
    addIn(s07, 'wRRef', 2, [30, 195, 60, 209]);

    add_block('simulink/Signal Attributes/Rate Transition', [s07 '/RT_wLRef'], ...
        'OutPortSampleTime', 'Ts', 'Position', [100, 52, 138, 92]);
    add_block('simulink/Signal Attributes/Rate Transition', [s07 '/RT_wRRef'], ...
        'OutPortSampleTime', 'Ts', 'Position', [100, 182, 138, 222]);

    buildMotorSub(s07, 'Left_Motor',  [210, 30,  390, 115], cGreen);
    buildMotorSub(s07, 'Right_Motor', [210, 160, 390, 245], cGreen);

    addOut(s07, 'wL', 1, [460, 65,  490, 79]);
    addOut(s07, 'wR', 2, [460, 195, 490, 209]);

    wire(s07, 'wLRef/1',       'RT_wLRef/1');
    wire(s07, 'wRRef/1',       'RT_wRRef/1');
    wire(s07, 'RT_wLRef/1',    'Left_Motor/1');
    wire(s07, 'RT_wRRef/1',    'Right_Motor/1');
    wire(s07, 'Left_Motor/1',  'wL/1');
    wire(s07, 'Right_Motor/1', 'wR/1');

    %% ====================================================================
    %  08 — Differential Drive Plant (Section 12, 300 Hz)
    %% ====================================================================
    addIn(s08, 'wL', 1, [30, 55,  60, 69]);
    addIn(s08, 'wR', 2, [30, 105, 60, 119]);

    plantFcn = [s08 '/DiffDrive_Kinematics'];
    add_block('simulink/User-Defined Functions/MATLAB Function', plantFcn, ...
        'Position', [130, 35, 340, 185]);
    configureEMChart(plantFcn, sprintf([ ...
        'function [nextPose, v, omega] = fcn(wL, wR, pose, r, b, Ts)\n' ...
        'v = r * (wR + wL) / 2;\n' ...
        'omega = r * (wR - wL) / b;\n' ...
        'theta = pose(3);\n' ...
        'nextPose = pose + Ts * [v * cos(theta); v * sin(theta); omega];\n' ...
        'nextPose(3) = atan2(sin(nextPose(3)), cos(nextPose(3)));\n' ...
        'end\n']), {'r', 'b', 'Ts'});

    add_block('simulink/Discrete/Unit Delay', [s08 '/Pose_State'], ...
        'InitialCondition', 'initialPose', 'SampleTime', 'Ts', ...
        'Position', [390, 40, 430, 80]);

    addOut(s08, 'pose',    1, [500, 53,  530, 67]);
    addOut(s08, 'speed',   2, [500, 103, 530, 117]);
    addOut(s08, 'yawRate', 3, [500, 153, 530, 167]);

    wire(s08, 'wL/1', 'DiffDrive_Kinematics/1');
    wire(s08, 'wR/1', 'DiffDrive_Kinematics/2');
    wire(s08, 'DiffDrive_Kinematics/1', 'Pose_State/1');
    wire(s08, 'Pose_State/1', 'DiffDrive_Kinematics/3');
    wire(s08, 'Pose_State/1', 'pose/1');
    wire(s08, 'DiffDrive_Kinematics/2', 'speed/1');
    wire(s08, 'DiffDrive_Kinematics/3', 'yawRate/1');

    %% ====================================================================
    %  09 — Safety and Validation (Section 13)
    %% ====================================================================
    addIn(s09, 'pose',        1, [30, 80,  60, 94]);
    addIn(s09, 'task',        2, [30, 145, 60, 159]);
    addIn(s09, 'trackLength', 3, [30, 265, 60, 279]);

    safFcn = [s09 '/Safety_Check'];
    add_block('simulink/User-Defined Functions/MATLAB Function', safFcn, ...
        'Position', [150, 45, 360, 195]);
    configureEMChart(safFcn, sprintf([ ...
        'function [collision, boundary, clearance, boundaryClearance] = fcn(pose, task)\n' ...
        'coder.extrinsic(''slSafety'');\n' ...
        'collision = false;\n' ...
        'boundary = false;\n' ...
        'clearance = inf;\n' ...
        'boundaryClearance = 0.0;\n' ...
        '[collision, boundary, clearance, boundaryClearance] = slSafety(pose, task);\n' ...
        'end\n']), {});

    finFcn = [s09 '/Finish_Detection'];
    add_block('simulink/User-Defined Functions/MATLAB Function', finFcn, ...
        'Position', [150, 225, 360, 295]);
    configureEMChart(finFcn, sprintf([ ...
        'function reached = fcn(pose, trackLength)\n' ...
        'reached = (pose(1) >= trackLength);\n' ...
        'end\n']), {});

    add_block('simulink/Logic and Bit Operations/Logical Operator', ...
        [s09 '/Stop_OR'], 'Operator', 'OR', 'Inputs', '3', ...
        'Position', [440, 110, 480, 195]);
    add_block('simulink/Sinks/Stop Simulation', [s09 '/Stop_Simulation'], ...
        'Position', [540, 132, 580, 172]);

    addOut(s09, 'collision',         1, [540, 45,  570, 59]);
    addOut(s09, 'boundary',          2, [540, 85,  570, 99]);
    addOut(s09, 'clearance',         3, [540, 200, 570, 214]);
    addOut(s09, 'boundaryClearance', 4, [540, 235, 570, 249]);
    addOut(s09, 'reached',           5, [540, 270, 570, 284]);

    wire(s09, 'pose/1',        'Safety_Check/1');
    wire(s09, 'task/1',        'Safety_Check/2');
    wire(s09, 'pose/1',        'Finish_Detection/1');
    wire(s09, 'trackLength/1', 'Finish_Detection/2');

    wire(s09, 'Safety_Check/1',     'Stop_OR/1');
    wire(s09, 'Safety_Check/2',     'Stop_OR/2');
    wire(s09, 'Finish_Detection/1', 'Stop_OR/3');
    wire(s09, 'Stop_OR/1',          'Stop_Simulation/1');

    wire(s09, 'Safety_Check/1',     'collision/1');
    wire(s09, 'Safety_Check/2',     'boundary/1');
    wire(s09, 'Safety_Check/3',     'clearance/1');
    wire(s09, 'Safety_Check/4',     'boundaryClearance/1');
    wire(s09, 'Finish_Detection/1', 'reached/1');

    %% ====================================================================
    %  10 — Data Logging and Monitoring (Section 14)
    %% ====================================================================
    logSpec = { ...
        'pose',              'poseSL'; ...
        'estimate',          'estimateSL'; ...
        'speed',             'speedSL'; ...
        'speedRef',          'speedRefSL'; ...
        'wLeft',             'wLeftSL'; ...
        'wRight',            'wRightSL'; ...
        'yRef',              'yRefSL'; ...
        'stateMode',         'stateSL'; ...
        'changes',           'changesSL'; ...
        'collision',         'collisionSL'; ...
        'boundary',          'boundarySL'; ...
        'clearance',         'clearanceSL'; ...
        'boundaryClearance', 'boundaryClearanceSL'; ...
        'obstacleCount',     'obstacleCountSL'; ...
        'reached',           'reachedSL'; ...
        'cameraError',       'cameraErrorSL'; ...
        'cameraFound',       'cameraFoundSL'; ...
        'sensorsFresh',      'sensorsFreshSL'; ...
        'newScan',           'newScanSL'; ...
        'yaw',               'yawSL'};

    for k = 1:size(logSpec, 1)
        yk = 35 + (k-1)*42;
        inName = logSpec{k, 1};
        varName = logSpec{k, 2};
        addIn(s10, inName, k, [30, yk, 60, yk+14]);
        add_block('simulink/Sinks/To Workspace', [s10 '/Log_' varName], ...
            'VariableName', varName, ...
            'SaveFormat', 'Timeseries', ...
            'Decimation', '1', ...
            'MaxDataPoints', 'inf', ...
            'SampleTime', '-1', ...
            'Position', [180, yk-8, 320, yk+22]);
        wire(s10, [inName '/1'], ['Log_' varName '/1']);
    end

    % Scope 1: Speed Tracking (Ref vs Actual)
    add_block('simulink/Signal Attributes/Rate Transition', [s10 '/RT_SpdRef_Sc'], ...
        'OutPortSampleTime', 'Ts', 'Position', [420, 100, 455, 130]);
    add_block('simulink/Signal Routing/Mux', [s10 '/Mux_Speed'], ...
        'Inputs', '2', 'Position', [500, 80, 506, 145]);
    add_block('simulink/Sinks/Scope', [s10 '/Speed_Tracking_Scope'], ...
        'Position', [555, 92, 600, 132]);
    wire(s10, 'speed/1', 'Mux_Speed/1');
    wire(s10, 'speedRef/1', 'RT_SpdRef_Sc/1');
    wire(s10, 'RT_SpdRef_Sc/1', 'Mux_Speed/2');
    wire(s10, 'Mux_Speed/1', 'Speed_Tracking_Scope/1');

    % Scope 2: Wheel Speed (Left vs Right)
    add_block('simulink/Signal Routing/Mux', [s10 '/Mux_Wheels'], ...
        'Inputs', '2', 'Position', [500, 210, 506, 275]);
    add_block('simulink/Sinks/Scope', [s10 '/Wheel_Speed_Scope'], ...
        'Position', [555, 222, 600, 262]);
    wire(s10, 'wLeft/1',  'Mux_Wheels/1');
    wire(s10, 'wRight/1', 'Mux_Wheels/2');
    wire(s10, 'Mux_Wheels/1', 'Wheel_Speed_Scope/1');

    % Scope 3: Lateral Position (True Y, Estimated Y, Reference Y)
    add_block('simulink/Signal Routing/Demux', [s10 '/Demux_Pose'], ...
        'Outputs', '3', 'Position', [415, 315, 421, 360]);
    add_block('simulink/Sinks/Terminator', [s10 '/Term_PoseX'], 'Position', [445, 312, 460, 326]);
    add_block('simulink/Sinks/Terminator', [s10 '/Term_PoseYaw'], 'Position', [445, 348, 460, 362]);

    add_block('simulink/Signal Routing/Demux', [s10 '/Demux_Est'], ...
        'Outputs', '3', 'Position', [415, 370, 421, 415]);
    add_block('simulink/Sinks/Terminator', [s10 '/Term_EstX'], 'Position', [445, 367, 460, 381]);
    add_block('simulink/Sinks/Terminator', [s10 '/Term_EstYaw'], 'Position', [445, 403, 460, 417]);

    add_block('simulink/Signal Attributes/Rate Transition', [s10 '/RT_yRef_Sc'], ...
        'OutPortSampleTime', 'Ts', 'Position', [415, 425, 455, 455]);
    add_block('simulink/Signal Routing/Mux', [s10 '/Mux_LatY'], ...
        'Inputs', '3', 'Position', [500, 320, 506, 455]);
    add_block('simulink/Sinks/Scope', [s10 '/Lateral_Position_Scope'], ...
        'Position', [555, 368, 600, 408]);
    wire(s10, 'pose/1', 'Demux_Pose/1');
    wire(s10, 'Demux_Pose/1', 'Term_PoseX/1');
    wire(s10, 'Demux_Pose/3', 'Term_PoseYaw/1');
    wire(s10, 'estimate/1', 'Demux_Est/1');
    wire(s10, 'Demux_Est/1', 'Term_EstX/1');
    wire(s10, 'Demux_Est/3', 'Term_EstYaw/1');
    wire(s10, 'yRef/1', 'RT_yRef_Sc/1');
    wire(s10, 'Demux_Pose/2', 'Mux_LatY/1');
    wire(s10, 'Demux_Est/2',  'Mux_LatY/2');
    wire(s10, 'RT_yRef_Sc/1', 'Mux_LatY/3');
    wire(s10, 'Mux_LatY/1', 'Lateral_Position_Scope/1');

    % Scope 4: FSM State & Lane Changes
    add_block('simulink/Signal Routing/Mux', [s10 '/Mux_FSM'], ...
        'Inputs', '2', 'Position', [500, 500, 506, 565]);
    add_block('simulink/Sinks/Scope', [s10 '/FSM_State_Scope'], ...
        'Position', [555, 512, 600, 552]);
    wire(s10, 'stateMode/1', 'Mux_FSM/1');
    wire(s10, 'changes/1',   'Mux_FSM/2');
    wire(s10, 'Mux_FSM/1',   'FSM_State_Scope/1');

    %% ====================================================================
    %  TOP-LEVEL WIRING (Section 15)
    %% ====================================================================
    % 01 Scenario Manager outputs
    wireNamed(model, '01_Scenario_Manager/1', '02_Sensor_Simulation/2',     'Task');
    wireNamed(model, '01_Scenario_Manager/1', '05_Navigation_Controller/1', '');
    wireNamed(model, '01_Scenario_Manager/1', '09_Safety_and_Validation/2', '');
    wireNamed(model, '01_Scenario_Manager/2', '04_State_Estimation/3',      'InitialPose');
    wireNamed(model, '01_Scenario_Manager/4', '09_Safety_and_Validation/3', 'TrackLength');
    % ReferenceSpeed (port 3) is exposed in Scenario Manager as documented; terminate cleanly.
    add_block('simulink/Sinks/Terminator', [model '/RefSpeed_Info'], ...
        'Position', [245, 322, 265, 342]);
    wireNamed(model, '01_Scenario_Manager/3', 'RefSpeed_Info/1', 'ReferenceSpeed');

    % 02 Sensor Simulation -> 03 Perception, 04 State Estimation, 05 Navigation, 10 Logging
    wireNamed(model, '02_Sensor_Simulation/1', '03_Perception/1',             'imageGray');
    wireNamed(model, '02_Sensor_Simulation/2', '05_Navigation_Controller/8',  'cameraTime');
    wireNamed(model, '02_Sensor_Simulation/3', '04_State_Estimation/2',       'yawMeasured');
    wireNamed(model, '02_Sensor_Simulation/3', '05_Navigation_Controller/5',  '');
    wireNamed(model, '02_Sensor_Simulation/3', '10_Data_Logging_and_Monitoring/20', '');
    wireNamed(model, '02_Sensor_Simulation/4', '05_Navigation_Controller/9',  'imuTime');
    wireNamed(model, '02_Sensor_Simulation/5', '03_Perception/2',             'ranges');
    wireNamed(model, '02_Sensor_Simulation/6', '05_Navigation_Controller/12', 'lidarSeq');
    wireNamed(model, '02_Sensor_Simulation/7', '05_Navigation_Controller/11', 'lidarTime');
    wireNamed(model, '02_Sensor_Simulation/8', '04_State_Estimation/1',       'ds');

    % 03 Perception -> 05 Navigation, 10 Logging
    wireNamed(model, '03_Perception/1', '05_Navigation_Controller/3', 'cameraError');
    wireNamed(model, '03_Perception/1', '10_Data_Logging_and_Monitoring/16', '');
    wireNamed(model, '03_Perception/2', '05_Navigation_Controller/4', 'cameraFound');
    wireNamed(model, '03_Perception/2', '10_Data_Logging_and_Monitoring/17', '');
    wireNamed(model, '03_Perception/3', '05_Navigation_Controller/6', 'clusters');
    wireNamed(model, '03_Perception/4', '05_Navigation_Controller/7', 'obstacleCount');
    wireNamed(model, '03_Perception/4', '10_Data_Logging_and_Monitoring/14', '');

    % 04 State Estimation -> 05 Navigation, 10 Logging
    wireNamed(model, '04_State_Estimation/1', '05_Navigation_Controller/2', 'estimate');
    wireNamed(model, '04_State_Estimation/1', '10_Data_Logging_and_Monitoring/2', '');
    wireNamed(model, '04_State_Estimation/2', '05_Navigation_Controller/10', 'odomTime');

    % 05 Navigation Controller -> 06 IK, 10 Logging
    wireNamed(model, '05_Navigation_Controller/1', '06_Inverse_Kinematics/1', 'vCmd');
    wireNamed(model, '05_Navigation_Controller/1', '10_Data_Logging_and_Monitoring/4', '');
    wireNamed(model, '05_Navigation_Controller/2', '06_Inverse_Kinematics/2', 'omegaCmd');
    wireNamed(model, '05_Navigation_Controller/3', '10_Data_Logging_and_Monitoring/7', 'yRef');
    wireNamed(model, '05_Navigation_Controller/4', '10_Data_Logging_and_Monitoring/9', 'laneChanges');
    wireNamed(model, '05_Navigation_Controller/5', '10_Data_Logging_and_Monitoring/8', 'controllerMode');
    wireNamed(model, '05_Navigation_Controller/6', '10_Data_Logging_and_Monitoring/18', 'sensorsFresh');
    wireNamed(model, '05_Navigation_Controller/7', '10_Data_Logging_and_Monitoring/19', 'newScan');

    % 06 Inverse Kinematics -> 07 PI Motor Control
    wireNamed(model, '06_Inverse_Kinematics/1', '07_PI_Motor_Control/1', 'wLRef');
    wireNamed(model, '06_Inverse_Kinematics/2', '07_PI_Motor_Control/2', 'wRRef');

    % 07 PI Motor Control -> 08 Plant, 02 Encoders, 10 Logging
    wireNamed(model, '07_PI_Motor_Control/1', '08_Differential_Drive_Plant/1', 'wL');
    wireNamed(model, '07_PI_Motor_Control/1', '02_Sensor_Simulation/3', '');
    wireNamed(model, '07_PI_Motor_Control/1', '10_Data_Logging_and_Monitoring/5', '');
    wireNamed(model, '07_PI_Motor_Control/2', '08_Differential_Drive_Plant/2', 'wR');
    wireNamed(model, '07_PI_Motor_Control/2', '02_Sensor_Simulation/4', '');
    wireNamed(model, '07_PI_Motor_Control/2', '10_Data_Logging_and_Monitoring/6', '');

    % 08 Differential Drive Plant -> 02 Sensors, 09 Safety, 10 Logging
    wireNamed(model, '08_Differential_Drive_Plant/1', '02_Sensor_Simulation/1', 'truePose');
    wireNamed(model, '08_Differential_Drive_Plant/1', '09_Safety_and_Validation/1', '');
    wireNamed(model, '08_Differential_Drive_Plant/1', '10_Data_Logging_and_Monitoring/1', '');
    wireNamed(model, '08_Differential_Drive_Plant/2', '10_Data_Logging_and_Monitoring/3', 'actualSpeed');
    add_block('simulink/Sinks/Terminator', [model '/YawRate_Out'], ...
        'Position', [1985, 290, 2005, 310]);
    wireNamed(model, '08_Differential_Drive_Plant/3', 'YawRate_Out/1', 'yawRate');

    % 09 Safety and Validation -> 10 Logging
    wireNamed(model, '09_Safety_and_Validation/1', '10_Data_Logging_and_Monitoring/10', 'collision');
    wireNamed(model, '09_Safety_and_Validation/2', '10_Data_Logging_and_Monitoring/11', 'boundary');
    wireNamed(model, '09_Safety_and_Validation/3', '10_Data_Logging_and_Monitoring/12', 'clearance');
    wireNamed(model, '09_Safety_and_Validation/4', '10_Data_Logging_and_Monitoring/13', 'boundaryClearance');
    wireNamed(model, '09_Safety_and_Validation/5', '10_Data_Logging_and_Monitoring/15', 'reached');

    % Auto-fit view nicely
    set_param(model, 'ZoomFactor', 'FitSystem');
    set_param(model, 'PaperOrientation', 'landscape');

    % Save model, without the Windows user name in its properties
    set_param(model, 'Creator', 'MCT443s team', 'ModifiedByFormat', 'MCT443s team');
    save_system(model, slxPath);
    fprintf('Built and saved: %s\n', slxPath);
end

%% ========================================================================
%  Local Helper Builders
%% ========================================================================
function subPath = makeSub(parent, name, pos, bgColor)
    subPath = [parent '/' name];
    add_block('simulink/Ports & Subsystems/Subsystem', subPath, ...
        'Position', pos, 'BackgroundColor', bgColor, ...
        'ContentPreviewEnabled', 'off', ...
        'ShowPortLabels', 'FromPortBlockName');
    % Remove default In1, Out1, and line
    lines = find_system(subPath, 'FindAll', 'on', 'SearchDepth', 1, 'Type', 'line');
    for i = 1:numel(lines), delete_line(lines(i)); end
    blocks = find_system(subPath, 'SearchDepth', 1, 'Type', 'Block');
    for i = 1:numel(blocks)
        if ~strcmp(blocks{i}, subPath)
            delete_block(blocks{i});
        end
    end
end

function addIn(parent, name, portNum, pos)
    add_block('simulink/Sources/In1', [parent '/' name], ...
        'Port', num2str(portNum), 'Position', pos);
end

function addOut(parent, name, portNum, pos)
    add_block('simulink/Sinks/Out1', [parent '/' name], ...
        'Port', num2str(portNum), 'Position', pos);
end

function buildConstantOut(parent, constName, valueExpr, outName, portNum, cPos, oPos)
    add_block('simulink/Sources/Constant', [parent '/' constName], ...
        'Value', valueExpr, 'SampleTime', 'inf', 'Position', cPos);
    addOut(parent, outName, portNum, oPos);
    wire(parent, [constName '/1'], [outName '/1']);
end

function buildMotorSub(parent, name, pos, bgColor)
    sub = makeSub(parent, name, pos, bgColor);
    addIn(sub, 'wRef', 1, [30, 50, 60, 64]);
    add_block('simulink/Discrete/Unit Delay', [sub '/wActual_Delay'], ...
        'InitialCondition', '0', 'SampleTime', 'Ts', 'Position', [365, 42, 400, 78]);
    add_block('simulink/Discrete/Unit Delay', [sub '/Integral_Delay'], ...
        'InitialCondition', '0', 'SampleTime', 'Ts', 'Position', [365, 118, 400, 154]);
    mFcn = [sub '/PI_Servo_and_Lag'];
    add_block('simulink/User-Defined Functions/MATLAB Function', mFcn, ...
        'Position', [125, 35, 315, 155]);
    configureEMChart(mFcn, sprintf([ ...
        'function [wNext, iNext] = fcn(wRef, wActual, iPrevious, Ts, Kp, Ki, motorTau, maxWheelSpeed)\n' ...
        'error = wRef - wActual;\n' ...
        'candidateIntegral = iPrevious + error * Ts;\n' ...
        'rawCommand = wRef + Kp * error + Ki * candidateIntegral;\n' ...
        'command = max(-maxWheelSpeed, min(maxWheelSpeed, rawCommand));\n' ...
        'iNext = iPrevious;\n' ...
        'if abs(rawCommand) <= maxWheelSpeed || ...\n' ...
        '   (rawCommand > maxWheelSpeed && error < 0) || ...\n' ...
        '   (rawCommand < -maxWheelSpeed && error > 0)\n' ...
        '    iNext = candidateIntegral;\n' ...
        'end\n' ...
        'wNext = wActual + min(1, Ts / motorTau) * (command - wActual);\n' ...
        'end\n']), {'Ts', 'Kp', 'Ki', 'motorTau', 'maxWheelSpeed'});
    addOut(sub, 'wActual', 1, [470, 53, 500, 67]);
    wire(sub, 'wRef/1',           'PI_Servo_and_Lag/1');
    wire(sub, 'wActual_Delay/1',  'PI_Servo_and_Lag/2');
    wire(sub, 'Integral_Delay/1', 'PI_Servo_and_Lag/3');
    wire(sub, 'PI_Servo_and_Lag/1', 'wActual_Delay/1');
    wire(sub, 'PI_Servo_and_Lag/2', 'Integral_Delay/1');
    wire(sub, 'wActual_Delay/1',  'wActual/1');
end

function wire(sys, src, dst)
    add_line(sys, src, dst, 'autorouting', 'smart');
end

function wireNamed(sys, src, dst, sigName)
    lh = add_line(sys, src, dst, 'autorouting', 'smart');
    if ~isempty(sigName)
        set_param(lh, 'Name', sigName);
    end
end

function configureEMChart(blkPath, scriptText, paramNames)
    rt = sfroot;
    m = rt.find('-isa', 'Stateflow.EMChart', 'Path', blkPath);
    if isempty(m)
        error('Could not find Stateflow.EMChart for %s', blkPath);
    end
    m.Script = scriptText;
    for i = 1:numel(paramNames)
        pname = paramNames{i};
        d = m.find('-isa', 'Stateflow.Data', 'Name', pname);
        if isempty(d)
            d = Stateflow.Data(m);
            d.Name = pname;
        end
        d.Scope = 'Parameter';
    end
end
