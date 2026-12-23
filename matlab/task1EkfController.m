function [v, omega, state] = task1EkfController(estimate, cameraError, cameraFound, yaw, state, p)
%TASK1EKFCONTROLLER Task 1 steering from the EKF pose, as lane_controller.py does with ekf.
% The filter assumes the car starts centred and straight, then corrects that.
% Without the EKF, Task 1 steers straight from the camera and IMU.
    if isempty(state)
        state = struct('position',[estimate(1);0], ...
            'previousEstimate',[estimate(1);estimate(2);0], ...
            'headingCorrection',0,'laneCenter',0);
    end
    [pose, state] = laneCorrection([estimate(1); estimate(2); yaw], ...
        cameraError, cameraFound, state, p);
    state.pose = pose;
    middle = (p.cameraFarDistance+p.cameraNearDistance)/2;
    offset = pose(2) + (middle+p.cameraMountX)*sin(pose(3)); % what the camera should see, m
    [v, omega] = task1Controller(offset/(middle*tan(p.cameraFOV/2)), pose(3), 0, p);
end
