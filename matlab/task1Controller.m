function [v, omega] = task1Controller(cameraError, yaw, referenceYaw, p)
%TASK1CONTROLLER Camera lateral correction + IMU heading stabilization.
% This matches lane_math.py steering(): turn=-0.9*cameraError+0.5*headingError.

    delta = referenceYaw-yaw;
    headingError = atan2(sin(delta),cos(delta));
    omega = -p.Klateral*cameraError + p.Kheading*headingError;
    omega = max(-p.maxOmega,min(p.maxOmega,omega));
    v = p.vRef;
end
