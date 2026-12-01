function faultActive = VelocityLimitStep( ...
        dq_real, safety_velocity_limit)
%VELOCITYLIMITSTEP Report whether any axis exceeds its configured limit.
%#codegen
%
% Inputs and limits are rad/s.  A non-finite measured velocity is treated
% as a velocity-monitoring fault so an invalid feedback sample cannot pass
% through the Safety boundary as a healthy state.

faultActive = false;

for axisIndex = 1:numel(dq_real)
    measuredVelocity = double(dq_real(axisIndex));
    velocityLimit = double(safety_velocity_limit(axisIndex));
    if ~isfinite(measuredVelocity) || ~isfinite(velocityLimit) || ...
            velocityLimit <= 0 || abs(measuredVelocity) > velocityLimit
        faultActive = true;
        return;
    end
end
end
