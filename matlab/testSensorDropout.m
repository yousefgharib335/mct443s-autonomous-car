% TESTSENSORDROPOUT Verify sensor freshness safety logic after task2Controller fix.
projectDir = fileparts(mfilename('fullpath'));
cd(projectDir);
addpath(projectDir);
parameters;

% 1. Direct unit test of task2Controller with sensorsFresh = false
clear slNavigation;
[v, omega, st, info] = task2Controller( ...
    [1.0; p.rightLane; 0], 0.0, true, 0.0, zeros(0,2), [], p, true, false);
assert(v == 0 && omega == 0 && strcmp(st.label, 'waiting_for_sensors'), ...
    sprintf('Expected waiting_for_sensors stop, got v=%.3f omega=%.3f label=%s', v, omega, st.label));
fprintf('[PASS] task2Controller stops on sensorsFresh=false (label=%s, v=0, omega=0).\n', info.label);

% 2. Wrapper test via slNavigation for both Task 1 and Task 2
clear slNavigation;
[v1, w1, ~, ~, mode1] = slNavigation(1, [0;0;0], 0, true, 0, zeros(54,2), 0, false, false, true);
assert(v1 == 0 && w1 == 0 && mode1 == 6, 'slNavigation Task 1 dropout check failed.');
fprintf('[PASS] slNavigation Task 1 stops on sensorsFresh=false (mode=%d).\n', mode1);

clear slNavigation;
[v2, w2, ~, ~, mode2] = slNavigation(2, [1;-0.2;0], 0, true, 0, zeros(54,2), 0, true, false, true);
assert(v2 == 0 && w2 == 0 && mode2 == 6, 'slNavigation Task 2 dropout check failed.');
fprintf('[PASS] slNavigation Task 2 stops on sensorsFresh=false (mode=%d).\n', mode2);

% 3. Full Simulink model test with forced sensorTimeout = -1 (stale sensors)
initSimulink;
model = 'MCT443s_AMR_Final';
load_system(model);
clear slCamera slImu slObstacleSensor slLaneDetection slObstacleDetection slEstimator slNavigation slSafety;
simIn = Simulink.SimulationInput(model);
simIn = simIn.setVariable('taskID', 2);
simIn = simIn.setVariable('initialPose', [0; p.rightLane; 0]);
simIn = simIn.setVariable('sensorTimeout', -1.0);
simIn = simIn.setModelParameter('StopTime', '1.0', 'ReturnWorkspaceOutputs', 'on');
simOut = sim(simIn);

fresh = logical(squeeze(simOut.get('sensorsFreshSL').Data));
modes = double(squeeze(simOut.get('stateSL').Data));
vCmds = double(squeeze(simOut.get('speedRefSL').Data));
poseEnd = squeeze(simOut.get('poseSL').Data);
if size(poseEnd, 1) == 3, poseEnd = poseEnd'; end
assert(all(~fresh), 'Expected all sensorsFresh=false when sensorTimeout=-1.');
assert(all(modes == 6), 'Expected controller mode=6 during forced dropout.');
assert(all(vCmds == 0), 'Expected vCmd=0 during forced dropout.');
assert(abs(poseEnd(end,1)) < 1e-9, 'Expected zero robot motion during forced dropout.');
fprintf('[PASS] Simulink full-loop sensor dropout safety verified (mode=6, v=0, dx=0).\n');
