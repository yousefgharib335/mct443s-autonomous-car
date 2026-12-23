function yawMeasured = imuSensor(trueYaw, p)
%IMUSENSOR Simulated IMU yaw with configurable bias and Gaussian noise.
    yawMeasured = trueYaw + p.imuBias + p.imuNoiseStd*randn;
    yawMeasured = atan2(sin(yawMeasured),cos(yawMeasured));
end
