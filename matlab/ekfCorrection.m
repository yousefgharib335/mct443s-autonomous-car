function [pose, state] = ekfCorrection(estimate, cameraError, useCamera, state, p)
%EKFCORRECTION Extended Kalman Filter in place of the fixed gains of laneCorrection.m.
% State q = [x; y; theta]. Covariance P is kept in STATE.
%   Predict  x = x + ds*cos(theta),  y = y + ds*sin(theta),  theta = theta + dtheta
%            P = F*P*F' + Q
%   Correct  z = camera offset from the lane centre, h(q) = y - yLane + L*sin(theta)
%            K = P*H'/(H*P*H' + R),  q = q + K*(z - h),  P = (I - K*H)*P
% These are the equations of EkfEstimator in the ROS 2 simulation.
% ds comes from the encoders and dtheta from the IMU. The camera cannot see x,
% so the error along the road is never corrected.
    if ~isfield(state, 'P')
        state.P = diag([p.ekfInitialStd(1), p.ekfInitialStd(2), p.ekfInitialStd(3)].^2);
        state.theta = state.previousEstimate(3);
        state.rejected = 0;
    end

    % ---- Predict ----
    step = estimate(1:2) - state.previousEstimate(1:2);
    ds = step(1)*cos(estimate(3)) + step(2)*sin(estimate(3));
    dtheta = wrap(estimate(3) - state.previousEstimate(3));
    state.previousEstimate = estimate(:);
    theta = wrap(state.theta + dtheta);
    q = [state.position(1)+ds*cos(theta); state.position(2)+ds*sin(theta); theta];
    F = [1 0 -ds*sin(theta); 0 1 ds*cos(theta); 0 0 1];
    V = [cos(theta) -sin(theta); sin(theta) cos(theta); 0 0];
    Q = V*diag([p.ekfDistanceStd p.ekfSidewaysStd].^2)*V'*abs(ds); % grows with distance
    P = state.P;
    P(3,3) = P(3,3) + p.ekfHeadingStd^2/p.controlHz;               % grows with time
    P = F*P*F' + Q;

    % ---- Correct ----
    if useCamera
        middle = (p.cameraFarDistance+p.cameraNearDistance)/2;
        L = middle + p.cameraMountX;
        z = cameraError*middle*tan(p.cameraFOV/2);      % m
        h = q(2) - state.laneCenter + L*sin(theta);
        H = [0 1 L*cos(theta)];
        S = H*P*H' + p.ekfCameraStd^2;
        if abs(z-h) > p.ekfGate*sqrt(S) && state.rejected < p.ekfMaxRejected
            state.rejected = state.rejected + 1;        % outlier, ignore it
        else
            state.rejected = 0;
            K = P*H'/S;
            q = q + K*(z-h);
            A = eye(3) - K*H;
            P = A*P*A' + K*p.ekfCameraStd^2*K';         % Joseph form, keeps P symmetric
        end
    end

    q(3) = wrap(q(3));
    state.position = q(1:2);
    state.theta = q(3);
    state.P = P;
    pose = q;
end

function a = wrap(a)
    a = atan2(sin(a), cos(a));
end
