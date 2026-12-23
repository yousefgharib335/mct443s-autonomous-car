function [clusters, count] = slObstacleDetection(ranges)
%SLOBSTACLEDETECTION Fixed-size Simulink wrapper for obstacleDetection.m.
    persistent pCached anglesCached
    if isempty(pCached)
        parameters;
        pCached = p;
        anglesCached = linspace(p.lidarMinAngle, p.lidarMaxAngle, p.lidarSamples);
    end
    scan.angles   = anglesCached;
    scan.ranges   = ranges(:)';
    if strcmp(pCached.obstacleSensor, 'ultrasonic')
        scan.rangeMin = pCached.ultrasonicMinRange;
        scan.rangeMax = pCached.ultrasonicMaxRange;
    else
        scan.rangeMin = pCached.lidarMinRange;
        scan.rangeMax = pCached.lidarMaxRange;
    end

    detected = obstacleDetection(scan, pCached);
    clusters = zeros(54, 2);
    count = double(min(size(detected, 1), 54));
    if count > 0
        clusters(1:count, :) = detected(1:count, :);
    end
end
