function [collision, boundary, clearance, boundaryClearance] = slSafety(pose, task)
%SLSAFETY Normal-mode Simulink wrapper for collision & boundary checks.
    persistent pCached
    if isempty(pCached)
        parameters;
        pCached = p;
    end

    collision = false;
    clearance = inf;
    [boundary, ~, boundaryClearance] = trackBoundaryCheck(pose, task, pCached);
    boundary = logical(boundary);
    boundaryClearance = double(boundaryClearance);

    if task == 2
        for k = 1:size(pCached.obstacles, 1)
            centre = pCached.obstacles(k, :);
            hit = rectanglesOverlap( ...
                pose, pCached.vehicleLength, pCached.vehicleWidth, ...
                centre, pCached.obstacleLength, pCached.obstacleWidth);
            collision = collision || hit;
            d = rectangleClearance( ...
                pose, pCached.vehicleLength, pCached.vehicleWidth, ...
                centre, pCached.obstacleLength, pCached.obstacleWidth);
            clearance = min(clearance, d);
        end
    end

    collision = logical(collision);
    clearance = double(clearance);
end
