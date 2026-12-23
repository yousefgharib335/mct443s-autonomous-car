function ranges = slObstacleSensor(pose, task)
%SLOBSTACLESENSOR Normal-mode Simulink wrapper for obstacleSensor.m.
% Always returns lidarSamples values. The ultrasonic uses only the first.
    persistent pCached
    if isempty(pCached)
        parameters;
        pCached = p;
    end
    if strcmp(pCached.obstacleSensor, 'ultrasonic')
        noEcho = pCached.ultrasonicMaxRange;
    else
        noEcho = pCached.lidarMaxRange;
    end
    ranges = noEcho * ones(pCached.lidarSamples, 1);
    if task == 2
        scan = obstacleSensor(pose, pCached);
        ranges(1:numel(scan.ranges)) = scan.ranges(:);
    end
end
