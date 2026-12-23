function obstacles = obstacleDetection(scan, p)
%OBSTACLEDETECTION Obstacle positions [x y] in the sensor frame, one per row.
    if strcmp(p.obstacleSensor, 'ultrasonic')
        obstacles = zeros(0,2);
        distance = scan.ranges(1);
        if distance >= scan.rangeMin && distance < scan.rangeMax
            obstacles = [distance, 0]; % no direction, so place it straight ahead
        end
    else
        obstacles = lidarObstacleClusters(scan, p);
    end
end
