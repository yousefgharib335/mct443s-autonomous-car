function imageGray = slCamera(pose, task)
%SLCAMERA Normal-mode Simulink wrapper for cameraSensor.m.
    persistent pCached
    if isempty(pCached)
        parameters;
        pCached = p;
    end
    imageGray = cameraSensor(pose, pCached, task);
end
