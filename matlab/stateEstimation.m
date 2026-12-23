function estimate = stateEstimation(previousEstimate, encoderDistance, yawMeasured, p)
%STATEESTIMATION Basic wheel-odometry + IMU pose update.
% encoderDistance is the accumulated wheel distance since the previous
% odometry update; this supports the 30 Hz odometry / 300 Hz plant schedule.

    ds = encoderDistance;
    if p.encoderDistanceNoiseStd > 0
        ds = ds + p.encoderDistanceNoiseStd*randn;
    end
    estimate = previousEstimate(:);
    estimate(1) = estimate(1) + ds*cos(yawMeasured);
    estimate(2) = estimate(2) + ds*sin(yawMeasured);
    estimate(3) = atan2(sin(yawMeasured), cos(yawMeasured));
end
