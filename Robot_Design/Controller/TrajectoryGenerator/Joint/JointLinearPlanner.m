function [q_ref, dq_ref, ddq_ref] = JointLinearPlanner( ...
        q_goal, q_goal_ik, q_real, dq_real, velocity_limit, Ts, ...
        command_mode, chain_selection, chain_axis_map, ...
        apply_sequence, controller_enable)
%JOINTLINEARPLANNER Time-driven, synchronized joint-space interpolation.
%#codegen
% Apply captures measured q_real ONCE. Reference position/derivatives then
% advance using their own elapsed time, even when feedback updates slower.
% The common duration respects every selected joint's configured velocity.
% Safety clears the internal arm state; Clear alone never restarts motion.
% Modes 1/2 use joint/IK goals. Continuous Cartesian generation is reserved.

q_ref = q_real;
dq_ref = zeros(size(q_real));
ddq_ref = zeros(size(q_real));
sampleTime = double(Ts);
safe = logical(controller_enable);
currentApply = uint32(apply_sequence);
persistent armed lastApply previousSafety selectedChain
persistent origin destination duration elapsed lastReference previousVelocity
persistent plannedVelocityLimit
if isempty(armed), armed=false; end
if isempty(lastApply), lastApply=currentApply; end
if isempty(previousSafety), previousSafety=safe; end
if isempty(selectedChain), selectedChain=1; end
if isempty(origin), origin=q_real; end
if isempty(destination), destination=q_real; end
if isempty(duration), duration=0; end
if isempty(elapsed), elapsed=0; end
if isempty(lastReference), lastReference=q_real; end
if isempty(previousVelocity), previousVelocity=zeros(size(q_real)); end
if isempty(plannedVelocityLimit), plannedVelocityLimit=velocity_limit; end
if numel(origin) ~= numel(q_real)
    armed = false;
    lastApply = currentApply;
    previousSafety = safe;
    selectedChain = 1;
    origin = q_real;
    destination = q_real;
    duration = 0;
    elapsed = 0;
    lastReference = q_real;
    previousVelocity = zeros(size(q_real));
    plannedVelocityLimit = velocity_limit;
end
applyRequested = currentApply ~= lastApply;
lastApply = currentApply;

if ~isfinite(sampleTime) || sampleTime <= 0 || ~safe || ~previousSafety
    armed = false;
    origin = q_real;
    destination = q_real;
    lastReference = q_real;
    previousVelocity = zeros(size(q_real));
    previousSafety = safe;
    return;
end
previousSafety = safe;

if applyRequested
    requestedChain = floor(double(chain_selection));
    mode = floor(double(command_mode));
    if requestedChain < 1 || requestedChain > size(chain_axis_map,2) || ...
            ~any(mode == [1 2])
        armed = false;
        return;
    end
    if mode == 1
        target = q_goal;
    else
        target = q_goal_ik;
    end
    selectedChain = requestedChain;
    origin = q_real;
    destination = q_real;
    duration = 0;
    elapsed = 0;
    lastReference = q_real;
    previousVelocity = zeros(size(q_real));
    plannedVelocityLimit = velocity_limit;
    armed = true;
    for axisIndex = 1:numel(q_real)
        if chain_axis_map(axisIndex,selectedChain) == 0
            continue;
        end
        limit = double(velocity_limit(axisIndex));
        if ~isfinite(target(axisIndex)) || ~isfinite(origin(axisIndex)) || ...
                ~isfinite(limit) || limit <= 0
            armed = false;
            return;
        end
        destination(axisIndex) = target(axisIndex);
        duration = max(duration, abs(target(axisIndex)-origin(axisIndex))/limit);
    end
end
if ~armed
    lastReference = q_real;
    previousVelocity = zeros(size(q_real));
    return;
end

% If an explicit configuration refresh changes limits, retime the remaining
% REFERENCE segment. Do not repeatedly reset its origin to measured q_real.
limitsChanged = false;
for axisIndex = 1:numel(q_real)
    if velocity_limit(axisIndex) ~= plannedVelocityLimit(axisIndex)
        limitsChanged = true;
    end
end
if limitsChanged
    origin = lastReference;
    duration = 0;
    elapsed = 0;
    plannedVelocityLimit = velocity_limit;
    for axisIndex = 1:numel(q_real)
        if chain_axis_map(axisIndex,selectedChain) == 0, continue; end
        limit = double(velocity_limit(axisIndex));
        if ~isfinite(limit) || limit <= 0
            armed = false;
            return;
        end
        duration = max(duration,abs(destination(axisIndex)-origin(axisIndex))/limit);
    end
end
elapsed = min(duration, elapsed + sampleTime);
fraction = 1;
if duration > 0
    fraction = elapsed / duration;
end
for axisIndex = 1:numel(q_real)
    if chain_axis_map(axisIndex,selectedChain) == 0, continue; end
    q_ref(axisIndex) = origin(axisIndex) + ...
        fraction*(destination(axisIndex)-origin(axisIndex));
    dq_ref(axisIndex) = (q_ref(axisIndex)-lastReference(axisIndex))/sampleTime;
    ddq_ref(axisIndex) = ...
        (dq_ref(axisIndex)-previousVelocity(axisIndex))/sampleTime;
end
lastReference = q_ref;
previousVelocity = dq_ref;
% dq_real remains a common planner input for algorithms needing a measured
% initial velocity; linear interpolation has no acceleration/jerk blending.
unusedMeasuredVelocity = sum(dq_real); %#ok<NASGU>
end
