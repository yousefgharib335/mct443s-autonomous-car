function results = compareEstimators(seeds, drivingSeeds, overrides)
%COMPAREESTIMATORS Compare the fixed-gain camera correction with the EKF.
% Part 1: both methods get exactly the same sensor data, made from the true path
%   of one run of each task. This is the fair comparison of the estimates.
% Part 2: the car drives both tasks with each method, with the same random seeds.
% OVERRIDES (optional) is a struct of parameters to change, such as ekfHeadingStd.
% Errors are measured against the true pose, which neither method sees.
    if nargin < 1, seeds = 1:20; end
    if nargin < 2, drivingSeeds = 1:3; end
    projectDir = fileparts(mfilename('fullpath'));
    addpath(projectDir, '-begin');
    parameters; %#ok<*NODEF>
    if nargin > 2, p = applyParameterOverrides(p,overrides); end
    outDir = fullfile(projectDir,'results','estimator_comparison');
    if ~exist(outDir,'dir'), mkdir(outDir); end
    methods = {'fixed','ekf'};
    % name, IMU error (rad), IMU drift (rad/s), camera noise (share of half width)
    cases = { ...
        'Normal noise',        0,          0,             0; ...
        'IMU 1 deg off',       deg2rad(1), 0,             0; ...
        'IMU drift + camera noise', 0,     deg2rad(0.02), 0.008};

    % ---- Part 1 ----
    rows = {}; example = struct();
    for task = 1:2
        folder = fullfile(outDir,sprintf('task%d_path',task));
        run = str2func(sprintf('runTask%d',task));
        path = run(struct('animate',false,'poseEstimator','fixed','resultsDir',folder));
        close all;
        camera = cameraReadings(path,p,task);
        for c = 1:size(cases,1)
            rmsY = zeros(numel(seeds),2); rmsYaw = rmsY; settled = rmsY; endX = rmsY;
            for s = 1:numel(seeds)
                sensors = makeSensors(path,camera,p,cases(c,2:4),seeds(s));
                for m = 1:2
                    p.poseEstimator = methods{m};
                    est = estimatePath(sensors,p,task);
                    e = est-sensors.truth;
                    e(3,:) = atan2(sin(e(3,:)),cos(e(3,:)));
                    rmsY(s,m) = 1000*sqrt(mean(e(2,:).^2));
                    settled(s,m) = 1000*sqrt(mean(e(2,sensors.time > 10).^2));
                    rmsYaw(s,m) = rad2deg(sqrt(mean(e(3,:).^2)));
                    endX(s,m) = 1000*abs(e(1,end));
                    if s == 1
                        example(task,c).time = sensors.time;
                        example(task,c).error{m} = e;
                    end
                end
            end
            for m = 1:2
                rows(end+1,:) = {task,cases{c,1},methods{m},mean(rmsY(:,m)), ...
                    mean(settled(:,m)),mean(rmsYaw(:,m)),mean(endX(:,m)), ...
                    sum(rmsY(:,m) < rmsY(:,3-m))}; %#ok<AGROW>
            end
        end
    end
    results.sameData = cell2table(rows,'VariableNames',{'Task','Noise','Method', ...
        'SidewaysRMS_mm','SidewaysAfter10s_mm','HeadingRMS_deg','AlongRoadAtFinish_mm','RunsBetter'});
    disp(results.sameData);
    writetable(results.sameData,fullfile(outDir,'same_sensor_data.csv'));

    if isempty(drivingSeeds), return; end

    % ---- Part 2 ----
    rows = {};
    for task = 1:2
    run = str2func(sprintf('runTask%d',task));
    for bias = [0 deg2rad(1)]
        for s = drivingSeeds
            for m = 1:2
                override = struct('animate',false,'poseEstimator',methods{m}, ...
                    'randomSeed',s,'imuBias',bias, ...
                    'resultsDir',fullfile(outDir,'driving',sprintf('task%d_%s_seed%d_imu%.0f', ...
                    task,methods{m},s,rad2deg(bias))));
                [log,metric] = run(override);
                close all;
                e = log.estimateY-log.y;
                rows(end+1,:) = {task,rad2deg(bias),s,methods{m},metric.Success, ...
                    metric.CompletionTime,1000*metric.RMSE_Lateral, ...
                    1000*sqrt(mean(e(2:end).^2,'omitnan')),1000*metric.MinimumObstacleClearance}; %#ok<AGROW>
            end
        end
    end
    end
    results.driving = cell2table(rows,'VariableNames',{'Task','IMUError_deg','Seed','Method', ...
        'Pass','Time_s','DrivingRMS_mm','EstimateRMS_mm','ObstacleGap_mm'});
    disp(results.driving);
    writetable(results.driving,fullfile(outDir,'driving.csv'));
    save(fullfile(outDir,'comparison.mat'),'results','example');
    drawComparison(results.sameData,example,cases(:,1),numel(seeds),outDir);
end

function camera = cameraReadings(path, p, task)
    % Noise-free readings along the true path; the noise is added per seed.
    quiet = p; quiet.cameraNoiseStd = 0;
    index = 1:p.controlPeriodSteps:numel(path.time);
    camera.offset = zeros(1,numel(index)); camera.found = false(1,numel(index));
    camera.follow = true(1,numel(index)); camera.lane = zeros(1,numel(index));
    for n = 1:numel(index)
        i = index(n);
        image = cameraSensor([path.x(i);path.y(i);path.yaw(i)],p,task);
        [camera.offset(n),camera.found(n)] = laneDetection(image,quiet);
        if task == 2
            label = path.stateLabel{max(2,i)};
            camera.follow(n) = ~startsWith(label,'switching');
            camera.lane(n) = p.rightLane;
            if endsWith(label,'left'), camera.lane(n) = p.leftLane; end
        end
    end
    camera.index = index;
end

function sensors = makeSensors(path, camera, p, noise, seed)
    [bias,drift,cameraNoise] = noise{:};
    rng(seed);
    i = camera.index; n = numel(i);
    sensors.time = path.time(i)';
    sensors.truth = [path.x(i)'; path.y(i)'; path.yaw(i)'];
    sensors.yaw = sensors.truth(3,:)+bias+drift*sensors.time+p.imuNoiseStd*randn(1,n);
    steps = cumsum(path.speed)*p.Ts;
    travel = [0 diff(steps(i))'];
    sensors.travel = travel*(1+p.encoderScaleError)+p.encoderSlipStd*sqrt(abs(travel)).*randn(1,n);
    sensors.camera = camera.offset+cameraNoise*randn(1,n);
    sensors.useCamera = camera.found & camera.follow;
    sensors.lane = camera.lane;
end

function est = estimatePath(sensors, p, task)
    n = numel(sensors.time);
    est = zeros(3,n); est(:,1) = sensors.truth(:,1);
    if task == 1, est(2:3,1) = 0; end % Task 1 does not know its start offset
    odometry = est(:,1);
    state = struct('position',odometry(1:2),'previousEstimate',odometry, ...
        'headingCorrection',0,'laneCenter',sensors.lane(1));
    for k = 2:n
        yaw = sensors.yaw(k);
        odometry = [odometry(1:2)+sensors.travel(k)*[cos(yaw);sin(yaw)]; yaw];
        state.laneCenter = sensors.lane(k);
        [est(:,k),state] = laneCorrection(odometry,sensors.camera(k),sensors.useCamera(k),state,p);
    end
end

function drawComparison(data, example, names, runs, outDir)
    colors = [0.85 0.45 0.10; 0.10 0.40 0.75]; labels = {'Fixed gains','EKF'};
    fig = figure('Color','w','Position',[50 50 1300 850]);
    layout = tiledlayout(fig,2,3,'TileSpacing','compact','Padding','compact');
    title(layout,'Position estimate error with the same sensor data');
    for task = 1:2
        for c = 1:numel(names)
            ax = nexttile(layout); hold(ax,'on'); grid(ax,'on');
            for m = 1:2
                plot(ax,example(task,c).time,1000*example(task,c).error{m}(2,:), ...
                    'Color',colors(m,:),'LineWidth',1.3);
            end
            r = data.SidewaysRMS_mm(data.Task==task & strcmp(data.Noise,names{c}));
            title(ax,{sprintf('Task %d: %s',task,names{c}), ...
                sprintf('RMS over %d runs: fixed %.1f mm, EKF %.1f mm',runs,r(1),r(2))});
            xlabel(ax,'Time (s)'); ylabel(ax,'Sideways error (mm)');
            if task == 1 && c == 1, legend(ax,labels,'Location','best'); end
        end
    end
    exportgraphics(fig,fullfile(outDir,'estimator_comparison.png'),'Resolution',150);
end
