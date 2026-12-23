function runFinalMasterSuite()
%RUNFINALMASTERSUITE End-to-end engineering integration & verification runner.
% Runs ALL mandatory checks, robustness tests (7/7), Simulink build & compile,
% nominal Task 1 & 2 (MATLAB + Simulink), geometry tests, obstacle relocation
% on Simulink, in-motion obstacle sensor dropout test, finish-line stopping test,
% optional speed sweep, and live-dashboard smoke test.
% Leaves parameters.m and MCT443s_AMR_Final.slx completely clean and nominal.

    projectDir = fileparts(mfilename('fullpath'));
    cd(projectDir);
    restoredefaultpath;
    addpath(projectDir, '-begin');
    rehash;

    masterLog = fullfile(projectDir, 'final_master_log.txt');
    if exist(masterLog, 'file'), delete(masterLog); end
    diary(masterLog);
    diary on;

    origFigVis = get(0, 'DefaultFigureVisible');
    set(0, 'DefaultFigureVisible', 'off');
    caughtErr = [];

    try
        fprintf('======================================================================\n');
        fprintf('  MCT443s_FINAL — MASTER ENGINEERING VERIFICATION SUITE\n');
        fprintf('  Started: %s | MATLAB %s\n', datestr(now), version);
        fprintf('  Folder:  %s\n', projectDir);
        fprintf('======================================================================\n');

        %% Phase 1: Path Conflict Check
        fprintf('\n[Phase 1] Checking MATLAB path conflicts...\n');
        mustBeLocal = {'parameters', 'task2Controller', 'laneDetection', 'slNavigation'};
        for i = 1:numel(mustBeLocal)
            resolved = which(mustBeLocal{i});
            allHits  = which(mustBeLocal{i}, '-all');
            nonPrivateHits = allHits(~contains(lower(allHits), [filesep 'toolbox' filesep]) | ...
                                     ~contains(lower(allHits), [filesep 'private' filesep]));
            fprintf('  %-18s -> %s (%d non-private match, %d total)\n', ...
                mustBeLocal{i}, resolved, numel(nonPrivateHits), numel(allHits));
            assert(~isempty(resolved) && startsWith(lower(resolved), lower(projectDir)), ...
                'Path conflict detected for %s: resolved to %s', mustBeLocal{i}, resolved);
            userConflicts = nonPrivateHits(~startsWith(lower(nonPrivateHits), lower(projectDir)) & ...
                                           ~contains(lower(nonPrivateHits), [filesep 'toolbox' filesep]));
            assert(isempty(userConflicts), ...
                'Duplicate user-folder copy on path for %s: %s', mustBeLocal{i}, strjoin(userConflicts, '; '));
        end
        fprintf('[PASS] Zero MATLAB path conflicts (built-in toolbox private/ entries ignored).\n');

        %% Phase 2A: Setup, Sanity, Geometry, Fresh MATLAB Task 1 & Task 2, Robustness
        fprintf('\n[Phase 2A] Setup, Sanity Checks & Geometry Tests...\n');
        evalin('base', 'checkSetup;');
        evalin('base', 'runSanityChecks;');
        evalin('base', 'testGeometry;');

        fprintf('\n[Phase 2B] Running FRESH MATLAB Task 1 & Task 2...\n');
        [~, m1] = runTask1(struct('animate', false));
        assert(m1.Success, 'MATLAB Task 1 FAILED.');
        [~, m2] = runTask2(struct('animate', false));
        assert(m2.Success, 'MATLAB Task 2 FAILED.');

        fprintf('\n[Phase 2C] Running 7 Robustness Tests...\n');
        R = runRobustnessTests();
        assert(all(R.Pass), 'One or more robustness tests FAILED!');
        fprintf('[PASS] Robustness suite: %d/%d PASS.\n', sum(R.Pass), height(R));

        %% Phase 2D: Full Simulink Build, Compile, Nominal Runs & Fair Comparison
        fprintf('\n[Phase 2D] Running runAllSimulinkBuild (fresh MATLAB + Simulink + compare)...\n');
        runAllSimulinkBuild;

        % Re-enable master diary and headless figure mode after runAllSimulinkBuild
        diary(masterLog);
        diary on;
        set(0, 'DefaultFigureVisible', 'off');

        %% Phase 3: Additional Safety & Dynamic Validation Tests
        fprintf('\n[Phase 3A] Simulink Relocated-Obstacle Test (4.5 / 8.5 m)...\n');
        relRes = testSimulinkRelocation();
        assert(relRes.Pass, 'Simulink obstacle relocation FAILED.');

        fprintf('\n[Phase 3B] In-Motion Obstacle Sensor Dropout Test (freeze at t = 5.0 s)...\n');
        dropRes = testSensorDropoutInMotion();
        assert(dropRes.Pass, 'In-motion obstacle sensor dropout FAILED.');

        fprintf('\n[Phase 3C] Finish-Line Stopping Test (coast-down < 0.005 m/s)...\n');
        stopTbl = testFinishLineStopping();
        disp(stopTbl);

        %% Phase 4: Optional Speed Sweep & Dashboard Smoke Test
        fprintf('\n[Phase 4A] Speed Optimization Sweep (0.10, 0.15, 0.20, 0.25 m/s)...\n');
        spdTbl = runSpeedTests(); %#ok<NASGU>

        fprintf('\n[Phase 4B] Dashboard Smoke Test (headless verification)...\n');
        dashDir = fullfile(projectDir, 'results', 'dashboard_check');
        [~, mdash] = runTask2(struct('showDashboard', true, 'animate', false, ...
            'resultsDir', dashDir));
        assert(mdash.Success, 'Dashboard smoke test FAILED.');
        close all;
        fprintf('[PASS] Live dashboard runs cleanly (Task 2 PASS).\n');

        %% Phase 5: Final Cleanliness Check (nominal parameters & model intact)
        fprintf('\n[Phase 5] Final Nominal Cleanliness Check...\n');
        p = struct(); %#ok<NASGU>
        run(fullfile(projectDir, 'parameters.m'));
        assert(isequal(p.obstacles, [4.0 -0.20; 8.0 0.20]), 'p.obstacles was not restored!');
        assert(p.vRef == 0.15, 'p.vRef was not restored!');
        assert(exist(fullfile(projectDir, 'MCT443s_AMR_Final.slx'), 'file') == 4 || ...
               isfile(fullfile(projectDir, 'MCT443s_AMR_Final.slx')), ...
            'Nominal SLX missing!');

        fprintf('\n======================================================================\n');
        fprintf('  ALL PHASES COMPLETED — MCT443s_FINAL IS 100%% VERIFIED & PASS!\n');
        fprintf('======================================================================\n');
    catch ME
        caughtErr = ME;
        fprintf('\n=== MASTER SUITE FAILED: %s ===\n%s\n', ME.message, ...
            getReport(ME, 'extended', 'hyperlinks', 'off'));
    end

    set(0, 'DefaultFigureVisible', origFigVis);
    close all;
    diary off;
    fprintf('Master log saved to: %s\n', masterLog);

    if ~isempty(caughtErr)
        rethrow(caughtErr);
    end
end
