function estimate = slEstimator(previousEstimate, ds, yaw)
%SLESTIMATOR Normal-mode Simulink wrapper for stateEstimation.m.
    persistent pCached
    if isempty(pCached)
        parameters;
        pCached = p;
    end
    estimate = stateEstimation(previousEstimate, ds, yaw, pCached);
    estimate = double(estimate(:));
end
