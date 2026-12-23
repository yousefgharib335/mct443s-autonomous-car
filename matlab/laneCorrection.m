function [pose, state] = laneCorrection(estimate, cameraError, useCamera, state, p)
%LANECORRECTION Correct the wheel-odometry + IMU pose with the camera.
% Odometry and the IMU drift. While the car follows a lane, the camera shows how
% far it really is from the lane centre, and each frame pulls the lateral
% position and the heading a little toward that (task2_controller.py).
% ESTIMATE is the uncorrected pose; POSE is the corrected one.
% With p.poseEstimator = 'ekf' (the default), an Extended Kalman Filter does this instead.
    if strcmp(p.poseEstimator, 'ekf')
        [pose, state] = ekfCorrection(estimate, cameraError, useCamera, state, p);
        return;
    end
    c = cos(state.headingCorrection);
    s = sin(state.headingCorrection);
    step = estimate(1:2) - state.previousEstimate(1:2);
    state.position = state.position + [c -s; s c]*step(:);
    state.previousEstimate = estimate(:);
    yaw = estimate(3) + state.headingCorrection;

    if useCamera
        middle = (p.cameraFarDistance+p.cameraNearDistance)/2;
        measured = cameraError*middle*tan(p.cameraFOV/2); % m
        expected = state.position(2) - state.laneCenter ...
                   + (middle+p.cameraMountX)*sin(yaw);
        correction = max(-p.maxCameraError, min(p.maxCameraError, measured-expected));
        state.position(2) = state.position(2) + p.cameraPositionGain*correction;
        state.headingCorrection = state.headingCorrection + p.cameraHeadingGain*correction;
        yaw = yaw + p.cameraHeadingGain*correction;
    end
    pose = [state.position; atan2(sin(yaw), cos(yaw))];
end
