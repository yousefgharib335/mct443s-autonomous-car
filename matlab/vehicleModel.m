function nextPose = vehicleModel(pose, wL, wR, p)
%VEHICLEMODEL Discrete differential-drive kinematic model.
% pose = [x; y; theta], wheel speeds are in rad/s.

    validateattributes(pose, {'numeric'}, {'vector','numel',3,'finite'});
    v = p.r * (wR + wL) / 2;
    omega = p.r * (wR - wL) / p.b;

    theta = pose(3);
    dx = v * cos(theta);
    dy = v * sin(theta);
    dtheta = omega;

    nextPose = pose(:) + p.Ts * [dx; dy; dtheta];
    nextPose(3) = atan2(sin(nextPose(3)), cos(nextPose(3)));
end
