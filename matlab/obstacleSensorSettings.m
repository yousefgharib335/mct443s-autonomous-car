function [mountX, switchRange] = obstacleSensorSettings(p)
%OBSTACLESENSORSETTINGS Mount position and lane-change range of the active sensor.
    if strcmp(p.obstacleSensor, 'ultrasonic')
        mountX = p.ultrasonicMountX;
        switchRange = p.ultrasonicSwitchRange;
    else
        mountX = p.lidarMountX;
        switchRange = p.lidarSwitchRange;
    end
end
