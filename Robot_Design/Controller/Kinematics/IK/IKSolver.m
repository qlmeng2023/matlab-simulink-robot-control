function [qGoal, success, positionResidual, orientationResidual] = IKSolver( ...
        packedInput, pathJointCount, pathData, ...
        qLower, qUpper, maxIterations, damping, ...
        positionTolerance, orientationTolerance, maxJointStep)
%IKSOLVER Code-generation compatible serial-chain inverse kinematics.
%
% This function contains only fixed-size numeric operations supported by a
% Simulink MATLAB Function block. URDF parsing and chain construction are
% completed by ControllerModule before code generation. pathData stores one
% 11-column record per URDF path joint and configured chain:
%   [type axisIndex xyz(1:3) rpy(1:3) axis(1:3)]
%
% packedInput is:
%   [pose_goal(:); q_real(:); command_mode; chain_selection]
% pose_goal uses [x y z qw qx qy qz] for each configured chain.

%#codegen

axisCount = numel(qLower);
chainCount = numel(pathJointCount);
poseWidth = 7 * chainCount;
inputVector = double(packedInput(:));
qSeed = zeros(axisCount, 1);
for axisIndex = 1:axisCount
    qSeed(axisIndex) = inputVector(poseWidth + axisIndex);
end
qGoal = qSeed;
success = false;
positionResidual = inf;
orientationResidual = inf;

persistent cachedQ cachedPose cachedChain cacheState cachedSeed
persistent cachedPositionResidual cachedOrientationResidual cachedPath cachedLower cachedUpper
% R2018a Coder requires each persistent to be assigned before any use other
% than its own isempty check (including uses in short-circuit conditions).
if isempty(cachedQ), cachedQ=zeros(axisCount,1); end
if isempty(cachedPose), cachedPose=zeros(7,1); end
if isempty(cachedChain), cachedChain=0; end
if isempty(cacheState), cacheState=uint8(0); end
if isempty(cachedSeed), cachedSeed=zeros(axisCount,1); end
if isempty(cachedPositionResidual), cachedPositionResidual=inf; end
if isempty(cachedOrientationResidual), cachedOrientationResidual=inf; end
if isempty(cachedPath), cachedPath=pathData; end
if isempty(cachedLower), cachedLower=qLower; end
if isempty(cachedUpper), cachedUpper=qUpper; end
if numel(cachedQ) ~= axisCount || ...
        ~isequal(cachedPath, pathData) || ...
        ~isequal(cachedLower, qLower) || ~isequal(cachedUpper, qUpper)
    cachedQ = zeros(axisCount, 1);
    cachedPose = zeros(7, 1);
    cachedChain = 0;
    cacheState = uint8(0);
    cachedSeed = zeros(axisCount, 1);
    cachedPositionResidual = inf;
    cachedOrientationResidual = inf;
    cachedPath = pathData;
    cachedLower = qLower;
    cachedUpper = qUpper;
end

commandMode = floor(inputVector(poseWidth + axisCount + 1) + 0.5);
chainSelection = floor(inputVector(poseWidth + axisCount + 2) + 0.5);
if (commandMode ~= 2 && commandMode ~= 3) || ...
        chainSelection < 1 || chainSelection > chainCount
    cachedChain = 0;
    cacheState = uint8(0);
    return;
end
selectedPose = zeros(7, 1);
poseOffset = (chainSelection - 1) * 7;
for poseIndex = 1:7
    selectedPose(poseIndex) = inputVector(poseOffset + poseIndex);
end

quaternion = selectedPose(4:7);
quaternionNorm = sqrt(sum(quaternion .* quaternion));
if ~isfinite(quaternionNorm) || quaternionNorm < 1e-12 || ...
        ~allFinite(selectedPose) || ~allFinite(qSeed)
    return;
end
quaternion = quaternion / quaternionNorm;
if quaternion(1) < 0
    quaternion = -quaternion;
end
selectedPose(4:7) = quaternion;
targetChanged = cachedChain ~= chainSelection;
for poseIndex = 1:7
    if abs(selectedPose(poseIndex) - cachedPose(poseIndex)) > 1e-12
        targetChanged = true;
    end
end
% A failed local solve must be retried after the measured seed changes.
% Repeating the same failure every control tick would waste real-time CPU.
if cacheState == uint8(2)
    columnOffset = (chainSelection - 1) * 11;
    for pathIndex = 1:pathJointCount(chainSelection)
        axisIndex = floor(pathData(pathIndex, columnOffset + 2) + 0.5);
        if axisIndex > 0 && abs(qSeed(axisIndex) - cachedSeed(axisIndex)) > 1e-4
            targetChanged = true;
        end
    end
end
if ~targetChanged
    if cacheState == uint8(1)
        qGoal = applySelectedChain(qGoal, cachedQ, chainSelection, ...
            pathJointCount, pathData);
        success = true;
    end
    positionResidual = cachedPositionResidual;
    orientationResidual = cachedOrientationResidual;
    return;
end

cachedPose = selectedPose;
cachedChain = chainSelection;
cacheState = uint8(2); % Invalid until convergence.
cachedSeed = qSeed;
desiredRotation = quaternionToRotation(quaternion);
desiredPosition = selectedPose(1:3);
qWork = updateSelectedChain(qSeed, zeros(axisCount, 1), ...
    chainSelection, pathJointCount, pathData, qLower, qUpper);
[bestQ, converged, positionErrorNorm, orientationErrorNorm] = solveFromSeed( ...
    qWork, desiredPosition, desiredRotation, chainSelection, ...
    pathJointCount, pathData, qLower, qUpper, maxIterations, damping, ...
    positionTolerance, orientationTolerance, maxJointStep);
if ~converged
    % A straight-arm seed may lead to the wrong joint-limit branch. Try a
    % deterministic bounded secondary seed; never replace measured qSeed
    % itself, which remains the hold output if no valid solution is found.
    columnOffset = (chainSelection - 1) * 11;
    for pathIndex = 1:pathJointCount(chainSelection)
        axisIndex = floor(pathData(pathIndex, columnOffset + 2) + 0.5);
        if axisIndex > 0 && isfinite(qLower(axisIndex)) && isfinite(qUpper(axisIndex))
            midpoint = 0.5*(qLower(axisIndex)+qUpper(axisIndex));
            qWork(axisIndex) = 0.5*qWork(axisIndex) + 0.5*midpoint;
        end
    end
    differentSeed = false;
    for axisIndex = 1:axisCount
        if abs(qWork(axisIndex)-qSeed(axisIndex)) > 1e-12
            differentSeed = true;
        end
    end
    if ~differentSeed
        % Symmetric limits can put the midpoint at the same straight-arm
        % singularity. Avoid an identical second attempt, deterministically.
        direction = 1;
        for pathIndex = 1:pathJointCount(chainSelection)
            axisIndex = floor(pathData(pathIndex,columnOffset+2)+0.5);
            if axisIndex <= 0, continue; end
            perturbation = 0.5*maxJointStep;
            if floor(pathData(pathIndex,columnOffset+1)+0.5) == 2 && ...
                    isfinite(qLower(axisIndex)) && isfinite(qUpper(axisIndex))
                perturbation = 0.03*(qUpper(axisIndex)-qLower(axisIndex));
            end
            qWork(axisIndex) = min(qUpper(axisIndex),max(qLower(axisIndex), ...
                qWork(axisIndex)+direction*perturbation));
            direction = -direction;
        end
    end
    [alternateQ, alternateOK, alternatePosition, alternateOrientation] = solveFromSeed( ...
        qWork, desiredPosition, desiredRotation, chainSelection, ...
        pathJointCount, pathData, qLower, qUpper, maxIterations, damping, ...
        positionTolerance, orientationTolerance, maxJointStep);
    if alternateOK || alternatePosition^2+alternateOrientation^2 < ...
            positionErrorNorm^2+orientationErrorNorm^2
        bestQ = alternateQ;
        converged = alternateOK;
        positionErrorNorm = alternatePosition;
        orientationErrorNorm = alternateOrientation;
    end
end
positionResidual = positionErrorNorm;
orientationResidual = orientationErrorNorm;
cachedPositionResidual = positionResidual;
cachedOrientationResidual = orientationResidual;
if converged
    cachedQ = bestQ;
    cacheState = uint8(1);
    success = true;
    qGoal = applySelectedChain(qGoal, cachedQ, chainSelection, ...
        pathJointCount, pathData);
end
end

function [bestQ, converged, positionErrorNorm, orientationErrorNorm] = solveFromSeed( ...
        qWork, desiredPosition, desiredRotation, chainSelection, ...
        pathJointCount, pathData, qLower, qUpper, maxIterations, damping, ...
        positionTolerance, orientationTolerance, maxJointStep)
bestQ = qWork;
bestMetric = realmax;
converged = false;
lambda = max(1e-6, double(damping));
positionErrorNorm = inf;
orientationErrorNorm = inf;

for iteration = 1:maxIterations
    [currentPosition, currentRotation, jacobian] = ...
        forwardJacobian(qWork, chainSelection, pathJointCount, pathData);
    positionError = desiredPosition - currentPosition;
    orientationError = rotationError(currentRotation, desiredRotation);
    positionErrorNorm = sqrt(sum(positionError .* positionError));
    orientationErrorNorm = sqrt(sum(orientationError .* orientationError));
    metric = positionErrorNorm^2 + orientationErrorNorm^2;
    if metric < bestMetric
        bestMetric = metric;
        bestQ = qWork;
    end
    if positionErrorNorm <= positionTolerance && ...
            orientationErrorNorm <= orientationTolerance
        converged = true;
        bestQ = qWork;
        break;
    end

    taskError = [positionError; orientationError];
    regularized = jacobian * jacobian.' + ...
        (lambda * lambda) * eye(6);
    jointIncrement = jacobian.' * (regularized \ taskError);
    if ~allFinite(jointIncrement)
        break;
    end
    largestStep = max(abs(jointIncrement));
    if largestStep > maxJointStep
        jointIncrement = jointIncrement * (maxJointStep / largestStep);
    end
    % Project to URDF limits, then backtrack rather than accepting a step
    % which increases task error near singularities or joint limits.
    accepted = false;
    scale = 1;
    for trial = 1:6
        candidate = updateSelectedChain(qWork, jointIncrement * scale, ...
            chainSelection, pathJointCount, pathData, qLower, qUpper);
        [candidatePosition, candidateRotation] = forwardJacobian( ...
            candidate, chainSelection, pathJointCount, pathData);
        ep = desiredPosition - candidatePosition;
        er = rotationError(candidateRotation, desiredRotation);
        if sum(ep .* ep) + sum(er .* er) < metric
            qWork = candidate;
            lambda = max(1e-6, lambda * 0.7);
            accepted = true;
            break;
        end
        scale = scale * 0.5;
    end
    if ~accepted
        lambda = min(10, lambda * 4);
    end
end

if ~converged
    [lastPosition, lastRotation] = ...
        forwardJacobian(qWork, chainSelection, pathJointCount, pathData);
    ep = desiredPosition - lastPosition;
    er = rotationError(lastRotation, desiredRotation);
    if sum(ep .* ep) + sum(er .* er) < bestMetric
        bestQ = qWork;
    end
    [currentPosition, currentRotation] = ...
        forwardJacobian(bestQ, chainSelection, pathJointCount, pathData);
    positionError = desiredPosition - currentPosition;
    orientationError = rotationError(currentRotation, desiredRotation);
    positionErrorNorm = sqrt(sum(positionError .* positionError));
    orientationErrorNorm = sqrt(sum(orientationError .* orientationError));
    % Never silently relax the requested tolerances tenfold.
    converged = positionErrorNorm <= positionTolerance && ...
        orientationErrorNorm <= orientationTolerance;
end

end

function q = updateSelectedChain(q, increment, chainIndex, ...
        pathJointCount, pathData, qLower, qUpper)
columnOffset = (chainIndex - 1) * 11;
for pathIndex = 1:pathJointCount(chainIndex)
    axisIndex = floor(pathData(pathIndex, columnOffset + 2) + 0.5);
    if axisIndex > 0
        value = q(axisIndex) + increment(axisIndex);
        if value < qLower(axisIndex)
            value = qLower(axisIndex);
        elseif value > qUpper(axisIndex)
            value = qUpper(axisIndex);
        end
        q(axisIndex) = value;
    end
end
end

function q = applySelectedChain(q, cachedQ, chainIndex, ...
        pathJointCount, pathData)
columnOffset = (chainIndex - 1) * 11;
for pathIndex = 1:pathJointCount(chainIndex)
    axisIndex = floor(pathData(pathIndex, columnOffset + 2) + 0.5);
    if axisIndex > 0
        q(axisIndex) = cachedQ(axisIndex);
    end
end
end

function [endPosition, endRotation, jacobian] = forwardJacobian( ...
        q, chainIndex, pathJointCount, pathData)
axisCount = numel(q);
jointOrigin = zeros(3, axisCount);
jointAxis = zeros(3, axisCount);
jointType = zeros(axisCount, 1);
transform = eye(4);
columnOffset = (chainIndex - 1) * 11;

for pathIndex = 1:pathJointCount(chainIndex)
    typeCode = floor(pathData(pathIndex, columnOffset + 1) + 0.5);
    axisIndex = floor(pathData(pathIndex, columnOffset + 2) + 0.5);
    xyz = pathData(pathIndex, columnOffset + (3:5)).';
    rpy = pathData(pathIndex, columnOffset + (6:8)).';
    localAxis = pathData(pathIndex, columnOffset + (9:11)).';
    transform = transform * originTransform(xyz, rpy);
    if typeCode == 1 || typeCode == 2
        jointOrigin(:, axisIndex) = transform(1:3, 4);
        jointAxis(:, axisIndex) = transform(1:3, 1:3) * localAxis;
        jointType(axisIndex) = typeCode;
        if typeCode == 1
            transform = transform * rotationTransform(localAxis, q(axisIndex));
        else
            transform = transform * translationTransform(localAxis * q(axisIndex));
        end
    end
end

endPosition = transform(1:3, 4);
endRotation = transform(1:3, 1:3);
jacobian = zeros(6, axisCount);
for axisIndex = 1:axisCount
    if jointType(axisIndex) == 1
        jacobian(1:3, axisIndex) = ...
            cross3(jointAxis(:, axisIndex), ...
            endPosition - jointOrigin(:, axisIndex));
        jacobian(4:6, axisIndex) = jointAxis(:, axisIndex);
    elseif jointType(axisIndex) == 2
        jacobian(1:3, axisIndex) = jointAxis(:, axisIndex);
    end
end
end

function transform = originTransform(xyz, rpy)
roll = rpy(1);
pitch = rpy(2);
yaw = rpy(3);
cr = cos(roll); sr = sin(roll);
cp = cos(pitch); sp = sin(pitch);
cy = cos(yaw); sy = sin(yaw);
rotation = [cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr; ...
            sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr; ...
            -sp,   cp*sr,            cp*cr];
transform = eye(4);
transform(1:3, 1:3) = rotation;
transform(1:3, 4) = xyz;
end

function transform = rotationTransform(axis, angle)
axisNorm = sqrt(sum(axis .* axis));
unitAxis = axis / axisNorm;
x = unitAxis(1); y = unitAxis(2); z = unitAxis(3);
c = cos(angle); s = sin(angle); v = 1 - c;
rotation = [x*x*v+c,   x*y*v-z*s, x*z*v+y*s; ...
            y*x*v+z*s, y*y*v+c,   y*z*v-x*s; ...
            z*x*v-y*s, z*y*v+x*s, z*z*v+c];
transform = eye(4);
transform(1:3, 1:3) = rotation;
end

function transform = translationTransform(translation)
transform = eye(4);
transform(1:3, 4) = translation;
end

function error = rotationError(currentRotation, desiredRotation)
% SO(3) logarithm in the base frame. The former cross-product expression
% equals sin(angle)*axis and incorrectly vanishes at a 180-degree error.
rotation = desiredRotation * currentRotation.';
traceValue = trace(rotation);
if traceValue > 0
    scale = 2 * sqrt(max(0, traceValue + 1));
    quaternion = [0.25*scale; ...
        (rotation(3,2)-rotation(2,3))/scale; ...
        (rotation(1,3)-rotation(3,1))/scale; ...
        (rotation(2,1)-rotation(1,2))/scale];
elseif rotation(1,1) >= rotation(2,2) && rotation(1,1) >= rotation(3,3)
    scale = 2 * sqrt(max(1e-24, 1+rotation(1,1)-rotation(2,2)-rotation(3,3)));
    quaternion = [(rotation(3,2)-rotation(2,3))/scale; 0.25*scale; ...
        (rotation(1,2)+rotation(2,1))/scale; ...
        (rotation(1,3)+rotation(3,1))/scale];
elseif rotation(2,2) >= rotation(3,3)
    scale = 2 * sqrt(max(1e-24, 1+rotation(2,2)-rotation(1,1)-rotation(3,3)));
    quaternion = [(rotation(1,3)-rotation(3,1))/scale; ...
        (rotation(1,2)+rotation(2,1))/scale; 0.25*scale; ...
        (rotation(2,3)+rotation(3,2))/scale];
else
    scale = 2 * sqrt(max(1e-24, 1+rotation(3,3)-rotation(1,1)-rotation(2,2)));
    quaternion = [(rotation(2,1)-rotation(1,2))/scale; ...
        (rotation(1,3)+rotation(3,1))/scale; ...
        (rotation(2,3)+rotation(3,2))/scale; 0.25*scale];
end
quaternion = quaternion / sqrt(sum(quaternion .* quaternion));
if quaternion(1) < 0
    quaternion = -quaternion;
end
vector = quaternion(2:4);
sineHalf = sqrt(sum(vector .* vector));
if sineHalf < 1e-12
    error = 2 * vector;
else
    angle = 2 * atan2(sineHalf, max(0, quaternion(1)));
    error = vector * (angle / sineHalf);
end
end

function value = cross3(a, b)
value = [a(2)*b(3) - a(3)*b(2); ...
         a(3)*b(1) - a(1)*b(3); ...
         a(1)*b(2) - a(2)*b(1)];
end

function rotation = quaternionToRotation(quaternion)
% Quaternion order is [qw qx qy qz].
w = quaternion(1);
x = quaternion(2);
y = quaternion(3);
z = quaternion(4);
rotation = [ ...
    1 - 2*(y*y + z*z), 2*(x*y - z*w),     2*(x*z + y*w); ...
    2*(x*y + z*w),     1 - 2*(x*x + z*z), 2*(y*z - x*w); ...
    2*(x*z - y*w),     2*(y*z + x*w),     1 - 2*(x*x + y*y)];
end

function finite = allFinite(values)
finite = true;
for valueIndex = 1:numel(values)
    if ~isfinite(values(valueIndex))
        finite = false;
    end
end
end
