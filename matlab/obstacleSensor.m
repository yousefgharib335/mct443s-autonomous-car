function scan = obstacleSensor(pose, p)
%OBSTACLESENSOR Simulate the Task 2 obstacle sensor chosen by p.obstacleSensor.
    switch p.obstacleSensor
        case 'ultrasonic'
            scan = ultrasonicSensor(pose, p);
        case 'lidar'
            scan = lidarSensor(pose, p);
        otherwise
            error('obstacleSensor:UnknownSensor', ...
                'p.obstacleSensor must be ''ultrasonic'' or ''lidar''.');
    end
end
