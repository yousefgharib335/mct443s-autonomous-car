function yawMeasured = slImu(trueYaw)
%SLIMU Normal-mode Simulink wrapper for imuSensor.m.
% Reuses imuSensor.m directly so MATLAB and Simulink share identical code
% and RNG noise streams.
    persistent pCached
    if isempty(pCached)
        parameters;
        pCached = p;
    end
    yawMeasured = double(imuSensor(trueYaw, pCached));
end
