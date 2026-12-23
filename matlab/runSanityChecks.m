function checks = runSanityChecks()
%RUNSANITYCHECKS Fast unit/regression tests for core MATLAB project functions.
    projectDir = fileparts(mfilename('fullpath'));
    addpath(projectDir);
    parameters;

    % Differential-drive straight-line kinematics.
    pose0 = [0;0;0];
    wheelRate = 0.15/p.r;
    pose1 = vehicleModel(pose0, wheelRate, wheelRate, p);
    assert(pose1(1) > 0 && abs(pose1(2)) < 1e-12, ...
        'Straight-line kinematics failed.');
    v = p.r*(wheelRate+wheelRate)/2;
    assert(abs(v-0.15) < 1e-12, 'Linear velocity equation failed.');

    % Quintic trajectory endpoint conditions.
    yStart = laneChangeTrajectory(0,0,p.rightLane,p.leftLane,p);
    yEnd = laneChangeTrajectory(p.switchLength,0,p.rightLane,p.leftLane,p);
    assert(abs(yStart-p.rightLane) < 1e-12, 'Lane-change start endpoint failed.');
    assert(abs(yEnd-p.leftLane) < 1e-12, 'Lane-change end endpoint failed.');

    % Footprint checks.
    [bad1,~,~] = trackBoundaryCheck([1;0;0],1,p);
    [bad2,~,~] = trackBoundaryCheck([1;p.rightLane;0],2,p);
    assert(~bad1 && ~bad2, 'A centred robot should fit inside the road envelope.');

    % SAT collision checks.
    assert(rectanglesOverlap([0;0;0],0.25,0.2523,[0.15 0],0.19,0.18), ...
        'Expected overlapping rectangles to collide.');
    assert(~rectanglesOverlap([0;0;0],0.25,0.2523,[1.0 0],0.19,0.18), ...
        'Separated rectangles must not collide.');

    % Virtual camera smoke tests for both tasks.
    image1 = cameraSensor([0;0;0],p,1);
    [~,found1] = laneDetection(image1,p);
    image2 = cameraSensor([0;p.rightLane;0],p,2);
    [~,found2] = laneDetection(image2,p);
    assert(found1 && found2, 'Virtual camera / lane detection smoke test failed.');

    % Regression: three visible markings must be paired adjacently, not outer-to-outer.
    synthetic = uint8(220*ones(120,p.cameraWidth));
    synthetic(:,40:43) = 0;
    synthetic(:,158:161) = 0;
    synthetic(:,278:281) = 0;
    [~,foundThree,debugThree] = laneDetection(synthetic,p);
    assert(foundThree && debugThree.meanLineSeparation < 0.55*p.cameraWidth, ...
        'Three-line camera view was paired across the whole road.');

    % Regression: with 8 inputs, a supplied false newLidarScan flag must
    % not be overwritten by the optional-argument default.
    [~,~,scanState] = task2Controller([0;p.rightLane;0],0,true,0, ...
        [0.70 0.00],[],p,false);
    assert(scanState.inLaneObstacleCount == 0, ...
        'Task 2 ignored the supplied newLidarScan=false flag.');

    % Regression: sensor freshness false must cause a safe stop.
    [safeSpeed,~,safeState] = task2Controller([0;p.rightLane;0],0,true,0, ...
        zeros(0,2),[],p,true,false);
    assert(safeSpeed == 0 && strcmp(safeState.label,'waiting_for_sensors'), ...
        'Task 2 did not stop when sensors were stale.');

    % Ultrasonic: one distance to the nearest box face, and none on an empty road.
    quiet = p; quiet.obstacleSensor = 'ultrasonic';
    quiet.ultrasonicNoiseStd = 0; quiet.ultrasonicMissedRate = 0;
    echo = obstacleDetection(obstacleSensor([3;p.rightLane;0],quiet),quiet);
    assert(size(echo,1)==1 && abs(echo(1)-(1-p.obstacleLength/2-p.ultrasonicMountX)) < 1e-9, ...
        'Ultrasonic distance is wrong.');
    assert(isempty(obstacleDetection(obstacleSensor([9;p.rightLane;0],quiet),quiet)), ...
        'Ultrasonic reported an obstacle on an empty road.');

    % Camera correction must pull a wrong lateral estimate toward the true one.
    truePose = [1;p.rightLane+0.05;0];
    [offset,seen] = laneDetection(cameraSensor(truePose,p,2),p);
    correctionState = [];
    for frame = 1:200
        [~,~,correctionState,correctionInfo] = task2Controller([1;p.rightLane;0], ...
            offset,seen,0,zeros(0,2),correctionState,p,true,true);
    end
    predicted = correctionInfo.pose(2)-p.rightLane+(p.cameraMountX+ ...
        (p.cameraFarDistance+p.cameraNearDistance)/2)*sin(correctionInfo.pose(3));
    assert(abs(predicted-0.05) < 0.01, 'Camera correction does not match the camera.');

    % Encoder errors: a constant scale error plus random slip.
    moved = zeros(1,200);
    for trial = 1:200
        after = stateEstimation([0;0;0],1,0,p);
        moved(trial) = after(1);
    end
    assert(abs(mean(moved)-1-p.encoderScaleError) < 4*p.encoderSlipStd/sqrt(200) && ...
        abs(std(moved)/p.encoderSlipStd-1) < 0.25, 'Encoder errors are wrong.');

    % Vehicle footprint drawing geometry must close and have four corners.
    [vx,vy] = vehicleFootprintVertices([0;0;deg2rad(30)],p.vehicleLength,p.vehicleWidth);
    assert(numel(vx)==5 && numel(vy)==5 && vx(1)==vx(end) && vy(1)==vy(end), ...
        'Vehicle footprint vertices are invalid.');

    checks = struct('kinematics',true,'trajectory',true,'boundaries',true, ...
        'collisionSAT',true,'cameraTask1',true,'cameraTask2',true, ...
        'adjacentLanePairing',true,'lidarScanFlagPreserved',true, ...
        'sensorDropoutSafeStop',true, ...
        'ultrasonic',true,'cameraCorrection',true,'encoderErrors',true, ...
        'vehicleFootprint',true);
    fprintf('All MATLAB sanity and regression checks passed (%d checks).\n', numel(fieldnames(checks)));
end
