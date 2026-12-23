function [omegaActual, integralError, omegaCommand] = wheelSpeedPI( ...
    omegaReference, omegaActual, integralError, p)
%WHEELSPEEDPI Closed-loop PI wheel-speed servo with a first-order motor lag.
% The first-order actuator is an explicit MATLAB modelling assumption; the
% uploaded ROS repository does not specify electrical motor constants.

    errorSpeed = omegaReference-omegaActual;
    candidateIntegral = integralError + errorSpeed*p.Ts;
    rawCommand = omegaReference + p.speedKp*errorSpeed ...
                 + p.speedKi*candidateIntegral;
    omegaCommand = max(-p.maxWheelSpeed, min(p.maxWheelSpeed, rawCommand));

    % Conditional integration prevents wind-up at the speed-command limits.
    if abs(rawCommand) <= p.maxWheelSpeed || ...
       (rawCommand > p.maxWheelSpeed && errorSpeed < 0) || ...
       (rawCommand < -p.maxWheelSpeed && errorSpeed > 0)
        integralError = candidateIntegral;
    end

    alpha = min(1, p.Ts/p.motorTimeConstant);
    omegaActual = omegaActual + alpha*(omegaCommand-omegaActual);
end
