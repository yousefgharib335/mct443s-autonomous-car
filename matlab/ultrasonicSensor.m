function scan = ultrasonicSensor(pose, p)
%ULTRASONICSENSOR Simulate one HC-SR04 distance reading.
% A fan of rays stands in for the sound beam and the nearest one is kept, as
% in ultrasonic_sim.py. The reading has no direction. It equals the maximum
% range when there is no echo.
    beam = p;
    beam.lidarMinAngle = -p.ultrasonicBeamAngle/2;
    beam.lidarMaxAngle = p.ultrasonicBeamAngle/2;
    beam.lidarSamples  = p.ultrasonicRays;
    beam.lidarMinRange = p.ultrasonicMinRange;
    beam.lidarMaxRange = p.ultrasonicMaxRange;
    beam.lidarMountX   = p.ultrasonicMountX;
    rays = lidarSensor(pose, beam);

    distance = min(rays.ranges);
    if distance < p.ultrasonicMaxRange
        if rand < p.ultrasonicMissedRate
            distance = p.ultrasonicMaxRange;
        else
            distance = distance + p.ultrasonicNoiseStd*randn;
            distance = max(p.ultrasonicMinRange, min(p.ultrasonicMaxRange, distance));
        end
    end
    scan = struct('angles', 0, 'ranges', distance, ...
        'rangeMin', p.ultrasonicMinRange, 'rangeMax', p.ultrasonicMaxRange);
end
