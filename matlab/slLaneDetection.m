function [cameraError, found] = slLaneDetection(imageGray)
%SLLANEDETECTION Normal-mode Simulink wrapper for laneDetection.m.
    persistent pCached
    if isempty(pCached)
        parameters;
        pCached = p;
    end
    [cameraError, found] = laneDetection(imageGray, pCached);
    cameraError = double(cameraError);
    found = logical(found);
end
