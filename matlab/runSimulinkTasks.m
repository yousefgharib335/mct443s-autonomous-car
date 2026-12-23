% RUNSIMULINKTASKS Run Task 1 and Task 2 in MCT443s_AMR_Final.slx with strict assertions.
clear; clc; close all;

projectDir = fileparts(mfilename('fullpath'));
cd(projectDir);
addpath(projectDir, '-begin');

initSimulink;

model = 'MCT443s_AMR_Final';
load_system(model);

resultsDir = fullfile(projectDir, 'simulink_results');
if ~exist(resultsDir, 'dir')
    mkdir(resultsDir);
end

for taskID = 1:2
    rng(1);
    clear slCamera slImu slObstacleSensor slLaneDetection slObstacleDetection ...
          slEstimator slNavigation slSafety;

    if taskID == 1
        initialPose = p.initialPoseTask1(:);
    else
        initialPose = p.initialPoseTask2(:);
    end

    fprintf('Running Simulink Task %d ...\n', taskID);
    tic;
    simIn = Simulink.SimulationInput(model);
    simIn = simIn.setVariable('taskID', taskID);
    simIn = simIn.setVariable('initialPose', initialPose);
    simIn = simIn.setModelParameter( ...
        'StopTime', num2str(p.Tmax), ...
        'ReturnWorkspaceOutputs', 'on', ...
        'SimulationMode', 'normal');

    simOut = sim(simIn);
    elapsed = toc;

    outFile = fullfile(resultsDir, sprintf('Task%d_Simulink.mat', taskID));
    save(outFile, 'simOut', 'taskID');
    fprintf('Task %d simulation completed in %.2f s -> %s\n', taskID, elapsed, outFile);

    metrics = computeSimulinkMetrics(simOut, p, taskID, true);
    save(fullfile(resultsDir, sprintf('Task%d_Simulink_metrics.mat', taskID)), 'metrics');
    assert(metrics.Success, 'Simulink Task %d failed validation.', taskID);
end

disp('Both Simulink simulations completed and PASSED validation.');
