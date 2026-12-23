function omega = pursuitController(yGoal, yEstimate, yaw, v, p)
%PURSUITCONTROLLER Pure Pursuit yaw-rate command used for Task 2.
    lateral = yGoal-yEstimate;
    alpha = atan2(lateral,p.lookahead)-yaw;
    alpha = atan2(sin(alpha),cos(alpha));
    distance = hypot(p.lookahead,lateral);
    omega = 2*v*sin(alpha)/max(distance,eps);
    omega = max(-p.maxOmega,min(p.maxOmega,omega));
end
