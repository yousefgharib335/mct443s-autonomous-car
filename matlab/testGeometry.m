function testGeometry()
%TESTGEOMETRY Direct unit tests for vehicle footprint, boundaries, and SAT collisions.
% Includes Task 1/2 safe & violation cases, rotated footprint projection,
% direct SAT overlap, and polygon-to-polygon clearance checks.

    projectDir = fileparts(mfilename('fullpath'));
    addpath(projectDir, '-begin');
    parameters;

    % Task 1: centered vehicle must fit inside the 0.40 m single lane
    [v1, ~, c1] = trackBoundaryCheck([0; 0; 0], 1, p);
    assert(~v1 && c1 > 0, 'Task 1 centered vehicle should be inside boundaries.');

    % Task 1: vehicle too close to edge (0.10 + 0.12615 + 0.009 > 0.20)
    [v2, ~, c2] = trackBoundaryCheck([0; 0.10; 0], 1, p);
    assert(v2 && c2 <= 0, 'Task 1 edge vehicle should trigger boundary violation.');

    % Task 2: centered in right lane must fit inside outer edges (-0.40 / +0.40)
    [v3, ~, c3] = trackBoundaryCheck([0; -0.20; 0], 2, p);
    assert(~v3 && c3 > 0, 'Task 2 right-lane centered vehicle should be inside outer boundaries.');

    % Task 2: outside outer road boundary
    [v4, ~, c4] = trackBoundaryCheck([0; 0.35; 0], 2, p);
    assert(v4 && c4 <= 0, 'Task 2 vehicle at y=0.35 should trigger outer boundary violation.');

    % Task 2: rotated vehicle near outer boundary increases projected half-width
    [vRotSafe, ~, cRotSafe] = trackBoundaryCheck([1; 0.22; 0], 2, p);
    [vRotYaw,  ~, cRotYaw]  = trackBoundaryCheck([1; 0.22; deg2rad(35)], 2, p);
    assert(~vRotSafe && cRotSafe > 0, 'Unrotated vehicle at y=0.22 should fit.');
    assert(cRotYaw < cRotSafe, 'Rotation must reduce outer-boundary clearance.');

    % Direct SAT collision test on Obstacle 1
    hit = rectanglesOverlap( ...
        [4; -0.20; 0], p.vehicleLength, p.vehicleWidth, ...
        p.obstacles(1, :), p.obstacleLength, p.obstacleWidth);
    assert(hit, 'Overlapping obstacle pose must trigger collision.');

    clrHit = rectangleClearance( ...
        [4; -0.20; 0], p.vehicleLength, p.vehicleWidth, ...
        p.obstacles(1, :), p.obstacleLength, p.obstacleWidth);
    assert(clrHit == 0, 'Clearance during collision must be zero.');

    % Safe separated pose
    miss = rectanglesOverlap( ...
        [4; 0.20; 0], p.vehicleLength, p.vehicleWidth, ...
        p.obstacles(1, :), p.obstacleLength, p.obstacleWidth);
    clrMiss = rectangleClearance( ...
        [4; 0.20; 0], p.vehicleLength, p.vehicleWidth, ...
        p.obstacles(1, :), p.obstacleLength, p.obstacleWidth);
    assert(~miss && clrMiss > 0.15, 'Passing in left lane should clear Obstacle 1 safely.');

    % Verify footprint dimensions match URDF assumptions
    fprintf('Geometry parameters check:\n');
    fprintf('  vehicleLength = %.4f m | vehicleWidth = %.4f m | tapeWidth = %.4f m\n', ...
        p.vehicleLength, p.vehicleWidth, p.tapeWidth);
    fprintf('  Task 1 centered clearance: %.4f m | edge (y=0.10) clearance: %.4f m (violation=%d)\n', c1, c2, v2);
    fprintf('  Task 2 centered clearance: %.4f m | out (y=0.35) clearance:  %.4f m (violation=%d)\n', c3, c4, v4);
    fprintf('  Task 2 y=0.22 clearance: yaw=0 deg -> %.4f m | yaw=35 deg -> %.4f m (violation=%d)\n', ...
        cRotSafe, cRotYaw, vRotYaw);
    fprintf('  Obstacle 1 direct hit=%d (clr=%.4f m) | left-lane pass hit=%d (clr=%.4f m)\n', ...
        hit, clrHit, miss, clrMiss);
    fprintf('All geometry tests passed.\n');
end
