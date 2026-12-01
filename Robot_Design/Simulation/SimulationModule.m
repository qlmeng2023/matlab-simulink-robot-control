function varargout = SimulationModule(varargin)
%SIMULATIONMODULE Build or execute the modular kinematic robot simulation.
%
% Build-time use:
%   SimulationInfo = SimulationModule(modelName, 'apply', ...
%       RobotModel, ProjectConfig)
%
% Runtime use (called by the Interpreted MATLAB Fcn block):
%   q_visualized = SimulationModule(q_real)
%
% The generated Simulation subsystem has two command inputs:
%   q_cmd, tau_cmd
% and four feedback outputs:
%   q_real, dq_real, ddq_real, tau_real
%
% q_cmd is followed after one discrete sample inside Kinematic Feedback.
% This state update belongs to Simulation and breaks the closed-loop
% algebraic path. dq_real and ddq_real are discrete numerical
% derivatives using the project Ts. tau_cmd is accepted only to keep the
% Controller interface identical to the hardware path; it does not affect
% robot motion and tau_real is zero. Robot visualization reuses the
% rigidBodyTree created by ModelInit, including URDF visual meshes.

if nargin == 1 && isa(varargin{1}, 'Simulink.MSFcnRunTimeBlock')
    setupKinematicFeedback(varargin{1});
    return;
end

if nargin == 1 && isnumeric(varargin{1})
    varargout{1} = visualizeRobot(varargin{1});
    return;
end

if nargin >= 1 && ischar(varargin{1})
    visualizerCommand = lower(strtrim(char(varargin{1})));
    if strcmp(visualizerCommand, 'reset_visualizer')
        visualizeRobot([], false);
        if nargout > 0
            varargout{1} = [];
        end
        return;
    elseif strcmp(visualizerCommand, 'close_visualizer')
        visualizeRobot([], true);
        if nargout > 0
            varargout{1} = [];
        end
        return;
    end
end

if nargin < 1 || isempty(varargin{1})
    error('SimulationModule:ModelRequired', ...
        'Pass the loaded root model name to SimulationModule.');
end
modelName = char(varargin{1});

if nargin < 2 || isempty(varargin{2})
    action = 'apply';
else
    action = lower(char(varargin{2}));
end

if nargin < 3 || isempty(varargin{3})
    RobotModel = evalin('base', 'RobotModel');
else
    RobotModel = varargin{3};
end
if nargin < 4 || isempty(varargin{4})
    ProjectConfig = evalin('base', 'ProjectConfig');
else
    ProjectConfig = varargin{4};
end

SimulationInfo = validateSimulationConfiguration(RobotModel, ProjectConfig);
if strcmp(action, 'apply')
    synchronizeSimulation(modelName, SimulationInfo, ProjectConfig);
elseif ~any(strcmp(action, {'load', 'validate'}))
    error('SimulationModule:UnknownAction', ...
        'Unknown action "%s". Use "validate" or "apply".', action);
end

assignin('base', 'SimulationInfo', SimulationInfo);
if nargout > 0
    varargout{1} = SimulationInfo;
end
end

function SimulationInfo = validateSimulationConfiguration( ...
        RobotModel, ProjectConfig)
requiredRobotFields = {'sourceURDF', 'rigidBodyTree', ...
    'ActuatedJointInfo'};
requireFields(RobotModel, requiredRobotFields, 'RobotModel');
requireFields(ProjectConfig, {'Ts', 'HardwareConfig'}, 'ProjectConfig');
requireFields(ProjectConfig.HardwareConfig, {'axes'}, ...
    'ProjectConfig.HardwareConfig');

axesConfig = ProjectConfig.HardwareConfig.axes;
if isempty(axesConfig) || ~isstruct(axesConfig)
    error('SimulationModule:NoAxes', ...
        'HardwareConfig.axes must contain at least one commanded axis.');
end

axisJointNames = {axesConfig.joint_name};
if numel(unique(axisJointNames)) ~= numel(axisJointNames)
    error('SimulationModule:DuplicateAxis', ...
        'HardwareConfig.axes contains duplicate joint names.');
end

robotJointNames = getRigidBodyTreeJointNames(RobotModel.rigidBodyTree);
missingNames = axisJointNames(~ismember(axisJointNames, robotJointNames));
if ~isempty(missingNames)
    error('SimulationModule:JointMapping', ...
        ['Simulation axes are not present as movable joints in the ' ...
         'rigidBodyTree: %s'], strjoin(missingNames, ', '));
end

Ts = double(ProjectConfig.Ts);
if ~isscalar(Ts) || ~isfinite(Ts) || Ts <= 0
    error('SimulationModule:InvalidSampleTime', ...
        'ProjectConfig.Ts must be one positive finite number.');
end

map = zeros(numel(axisJointNames), 1);
for index = 1:numel(axisJointNames)
    map(index) = find(strcmp(robotJointNames, axisJointNames{index}), 1);
end

SimulationInfo = struct();
SimulationInfo.schemaVersion = uint32(1);
SimulationInfo.sourceURDF = RobotModel.sourceURDF;
SimulationInfo.axisCount = uint32(numel(axisJointNames));
SimulationInfo.axisJointNames = axisJointNames(:).';
SimulationInfo.rigidBodyTreeJointNames = robotJointNames(:).';
SimulationInfo.axisToRigidBodyTreeIndex = uint32(map);
SimulationInfo.Ts = Ts;
SimulationInfo.tauCommandUsedForMotion = false;
end

function synchronizeSimulation(modelName, SimulationInfo, ProjectConfig)
if ~bdIsLoaded(modelName)
    error('SimulationModule:ModelNotLoaded', ...
        'The Simulink model "%s" must be loaded.', modelName);
end

simulationPath = [modelName '/Simulation'];
generatorVersion = 3;
savedLayout = emptyBlockLayout();
if getSimulinkBlockHandle(simulationPath) == -1
    add_block('built-in/Subsystem', simulationPath, ...
        'Position', [850 470 1190 690]);
else
    metadata = get_param(simulationPath, 'UserData');
    if ~isGeneratedSimulation(metadata)
        error('SimulationModule:ExistingSimulation', ...
            ['A non-generated block named "Simulation" already exists. ' ...
             'It was not modified.']);
    end
    if simulationIsCurrent(metadata, SimulationInfo, ...
            ProjectConfig, generatorVersion)
        return;
    end
    savedLayout = captureBlockLayout(simulationPath);
    clearSubsystem(simulationPath);
end

set_param(simulationPath, ...
    'BackgroundColor', 'lightBlue', ...
    'FontWeight', 'bold', ...
    'Description', sprintf([ ...
        'URDF/mesh kinematic simulation. q_cmd drives the robot; ' ...
        'tau_cmd is interface-only. Axis count: %d.'], ...
        double(SimulationInfo.axisCount)));

axisCountText = num2str(double(SimulationInfo.axisCount));
add_block('simulink/Sources/In1', [simulationPath '/q_cmd'], ...
    'Port', '1', 'PortDimensions', axisCountText, ...
    'Position', [40 105 70 125]);
add_block('simulink/Sources/In1', [simulationPath '/tau_cmd'], ...
    'Port', '2', 'PortDimensions', axisCountText, ...
    'Position', [40 235 70 255]);

feedbackPath = [simulationPath '/Kinematic Feedback'];
add_block(['simulink/User-Defined Functions/' ...
    'Level-2 MATLAB S-Function'], feedbackPath, ...
    'FunctionName', 'SimulationModule', ...
    'Parameters', num2str(double(SimulationInfo.axisCount)), ...
    'Position', [285 105 510 260]);

add_block('simulink/Sources/Constant', [simulationPath '/Ts'], ...
    'Value', 'Ts', 'OutDataTypeStr', 'double', ...
    'Position', [110 300 190 330]);

visualizerPath = [simulationPath '/Robot Visualizer'];
add_block('built-in/MATLABFcn', visualizerPath, ...
    'MATLABFcn', 'SimulationModule(u)', ...
    'Output1D', 'off', ...
    'Position', [570 105 745 145]);

outputNames = {'q_real', 'dq_real', 'ddq_real', 'tau_real'};
for outputIndex = 1:numel(outputNames)
    y = 105 + (outputIndex - 1) * 70;
    add_block('simulink/Sinks/Out1', ...
        [simulationPath '/' outputNames{outputIndex}], ...
        'Port', num2str(outputIndex), ...
        'Position', [825 y 855 y+20]);
end

add_line(simulationPath, 'q_cmd/1', 'Kinematic Feedback/1', ...
    'autorouting', 'on');
add_line(simulationPath, 'tau_cmd/1', 'Kinematic Feedback/2', ...
    'autorouting', 'on');
add_line(simulationPath, 'Ts/1', 'Kinematic Feedback/3', ...
    'autorouting', 'on');
add_line(simulationPath, 'Kinematic Feedback/1', ...
    'Robot Visualizer/1', 'autorouting', 'on');
add_line(simulationPath, 'Robot Visualizer/1', 'q_real/1', ...
    'autorouting', 'on');
add_line(simulationPath, 'Kinematic Feedback/2', 'dq_real/1', ...
    'autorouting', 'on');
add_line(simulationPath, 'Kinematic Feedback/3', 'ddq_real/1', ...
    'autorouting', 'on');
add_line(simulationPath, 'Kinematic Feedback/4', 'tau_real/1', ...
    'autorouting', 'on');

annotationText = sprintf([ ...
    'Command/feedback order (%d axes):\n%s\n\n' ...
    'q_real = q_cmd delayed by one Simulation sample\n' ...
    'dq_real, ddq_real: discrete derivatives at Ts\n' ...
    'tau_cmd: accepted but ignored; tau_real = 0'], ...
    double(SimulationInfo.axisCount), ...
    strjoin(SimulationInfo.axisJointNames, ', '));
annotationHandle = Simulink.Annotation(simulationPath, annotationText);
annotationHandle.Position = [40 385 790 485];

restoreBlockLayout(simulationPath, savedLayout);

metadata = struct();
metadata.GeneratedBy = 'SimulationModule';
metadata.GeneratorVersion = generatorVersion;
metadata.SourceURDF = SimulationInfo.sourceURDF;
metadata.AxisJointNames = SimulationInfo.axisJointNames;
metadata.SystemConfigSignature = ProjectConfig.signature;
set_param(simulationPath, 'UserData', metadata, ...
    'UserDataPersistent', 'on');

fprintf(['Simulation synchronized: %d q/tau command axis/axes, ' ...
    'URDF mesh visualization enabled.\n'], ...
    double(SimulationInfo.axisCount));
end

function output = visualizeRobot(qCommand, closedByUser)
persistent robot axisJointNames robotJointNames figureHandle axesHandle
persistent visualLinkNames visualTransformHandles visualReferenceTransforms
persistent sampleCounter drawEvery drawPeriod
persistent userClosed
persistent lastDrawTimer

if nargin < 2
    closedByUser = false;
end

if isempty(qCommand)
    validFigure = ~isempty(figureHandle) && isscalar(figureHandle);
    if validFigure
        validFigure = ishandle(figureHandle);
    end
    if validFigure
        try
            delete(figureHandle);
        catch
        end
    end
    figureHandle = [];
    axesHandle = [];
    userClosed = logical(closedByUser);
    if ~closedByUser
        robot = [];
        axisJointNames = {};
        robotJointNames = {};
        visualLinkNames = {};
        visualTransformHandles = {};
        visualReferenceTransforms = [];
        sampleCounter = [];
        drawEvery = [];
        drawPeriod = [];
        lastDrawTimer = [];
    end
    output = [];
    return;
end

output = qCommand;
if isempty(userClosed)
    userClosed = false;
end
if userClosed
    return;
end
% Reading RobotModel (including its rigidBodyTree and mesh information)
% from the base workspace at every 1 ms simulation step is expensive.
% The Application start button resets this visualizer before each run, so
% configuration data only needs to be loaded once per visualization run.
if isempty(robot)
    RobotModel = evalin('base', 'RobotModel');
    HardwareConfig = evalin('base', 'HardwareConfig');
    Ts = evalin('base', 'Ts');
    currentAxisNames = {HardwareConfig.axes.joint_name};
    robot = RobotModel.rigidBodyTree;
    if isprop(robot, 'DataFormat')
        robot.DataFormat = 'column';
    end
    robotJointNames = getRigidBodyTreeJointNames(robot);
    axisJointNames = currentAxisNames;
    sampleCounter = uint32(0);
    drawPeriod = 1 / 30;
    drawEvery = uint32(max(1, round(drawPeriod / double(Ts))));
    figureHandle = [];
    axesHandle = [];
    visualLinkNames = {};
    visualTransformHandles = {};
    visualReferenceTransforms = [];
    lastDrawTimer = [];
end

sampleCounter = sampleCounter + uint32(1);
if sampleCounter ~= 1 && mod(sampleCounter - 1, drawEvery) ~= 0
    return;
end
if ~isempty(lastDrawTimer)
    if toc(lastDrawTimer) < drawPeriod
        return;
    end
end

validFigure = ~isempty(figureHandle) && isscalar(figureHandle);
if validFigure
    validFigure = ishandle(figureHandle);
end
if ~validFigure
    figureHandle = figure('Name', 'Robot Simulation', ...
        'NumberTitle', 'off', ...
        'Renderer', 'opengl', ...
        'CloseRequestFcn', @(source, event) ...
            SimulationModule('close_visualizer'));
    axesHandle = axes('Parent', figureHandle);
    visualLinkNames = {};
    visualTransformHandles = {};
    visualReferenceTransforms = [];
end
validAxes = ~isempty(axesHandle) && isscalar(axesHandle);
if validAxes
    validAxes = ishandle(axesHandle);
end
if ~validAxes
    axesHandle = axes('Parent', figureHandle);
    visualLinkNames = {};
    visualTransformHandles = {};
    visualReferenceTransforms = [];
end

configuration = homeConfiguration(robot);
configuration = configuration(:);
qColumn = double(qCommand(:));
if numel(qColumn) ~= numel(axisJointNames)
    error('SimulationModule:CommandSize', ...
        'q_cmd must contain %d values.', numel(axisJointNames));
end
for axisIndex = 1:numel(axisJointNames)
    robotIndex = find(strcmp(robotJointNames, ...
        axisJointNames{axisIndex}), 1);
    configuration(robotIndex) = qColumn(axisIndex);
end

if ~cachedRobotGraphicsAreValid(visualTransformHandles)
    [visualLinkNames, visualTransformHandles, ...
        visualReferenceTransforms] = ...
        initializeCachedRobotGraphics(robot, configuration, ...
            figureHandle, axesHandle);
end
if robotViewInteractionIsActive(figureHandle)
    return;
end
updateCachedRobotGraphics(robot, configuration, visualLinkNames, ...
    visualTransformHandles, visualReferenceTransforms);
drawnow;
lastDrawTimer = tic;
end

function [linkNames, transformHandles, referenceTransforms] = ...
        initializeCachedRobotGraphics(robot, configuration, ...
        figureHandle, axesHandle)
previousFigure = get(0, 'CurrentFigure');

% R2018a creates the robot visual patches and UIContextMenu objects below
% the current figure.  show is deliberately called exactly once here.
set(0, 'CurrentFigure', figureHandle);
set(figureHandle, 'CurrentAxes', axesHandle);
show(robot, configuration, 'Parent', axesHandle, ...
    'PreservePlot', false, 'Frames', 'off', 'Visuals', 'on');

allPatches = findall(axesHandle, 'Type', 'patch');
meshPatches = {};
meshLinkNames = {};
for patchIndex = 1:numel(allPatches)
    displayName = get(allPatches(patchIndex), 'DisplayName');
    [isVisualMesh, linkName] = visualMeshLinkName(displayName);
    if isVisualMesh
        meshPatches{end + 1} = allPatches(patchIndex); %#ok<AGROW>
        meshLinkNames{end + 1} = linkName; %#ok<AGROW>
    else
        delete(allPatches(patchIndex));
    end
end
allLines = findall(axesHandle, 'Type', 'line');
if ~isempty(allLines)
    delete(allLines);
end

candidateNames = unique(meshLinkNames, 'stable');
linkNames = {};
transformHandles = {};
referenceTransforms = zeros(4, 4, 0);
for linkIndex = 1:numel(candidateNames)
    linkName = candidateNames{linkIndex};
    matchingMask = strcmp(meshLinkNames, linkName);
    matchingPatches = [meshPatches{matchingMask}];
    try
        referenceTransform = getVisualLinkTransform( ...
            robot, configuration, linkName);
    catch
        set(matchingPatches, 'Visible', 'off');
        continue;
    end
    transformHandle = hgtransform('Parent', axesHandle, ...
        'Tag', ['RobotVisualTransform_' linkName]);
    set(matchingPatches, 'Parent', transformHandle);
    linkNames{end + 1} = linkName; %#ok<AGROW>
    transformHandles{end + 1} = transformHandle; %#ok<AGROW>
    referenceTransforms(:, :, end + 1) = referenceTransform; %#ok<AGROW>
end
if isempty(transformHandles)
    error('SimulationModule:NoVisualMeshes', ...
        'The imported robot did not create any named visual mesh patches.');
end

axis(axesHandle, 'equal');
grid(axesHandle, 'on');
view(axesHandle, 3);
% Fix a wider view once.  The range is doubled around the initial robot
% bounds, so extended arms stay visible without per-frame limit updates.
freezeAxesWithMargin(axesHandle, 0.50);
drawBaseFrameAxes(axesHandle);
title(axesHandle, 'URDF Robot Simulation with Cached Link Meshes');
try
    rotationMode = rotate3d(figureHandle);
    set(rotationMode, ...
        'ActionPreCallback', @(source, event) ...
            setappdata(figureHandle, ...
                'RobotViewInteractionActive', true), ...
        'ActionPostCallback', @(source, event) ...
            setappdata(figureHandle, ...
                'RobotViewInteractionActive', false), ...
        'Enable', 'on');
catch
end
setappdata(figureHandle, 'RobotViewInteractionActive', false);
restorePreviousCurrentFigure(previousFigure, figureHandle);
end

function updateCachedRobotGraphics(robot, configuration, linkNames, ...
        transformHandles, referenceTransforms)
for linkIndex = 1:numel(linkNames)
    currentTransform = getVisualLinkTransform( ...
        robot, configuration, linkNames{linkIndex});
    deltaTransform = currentTransform / ...
        referenceTransforms(:, :, linkIndex);
    set(transformHandles{linkIndex}, 'Matrix', deltaTransform);
end
end

function transform = getVisualLinkTransform(robot, configuration, linkName)
if strcmp(linkName, robot.BaseName)
    transform = eye(4);
else
    transform = getTransform(robot, configuration, linkName);
end
end

function [isVisualMesh, linkName] = visualMeshLinkName(displayName)
isVisualMesh = false;
linkName = '';
if ~ischar(displayName)
    return;
end
suffix = '_mesh';
if numel(displayName) <= numel(suffix)
    return;
end
suffixStart = numel(displayName) - numel(suffix) + 1;
if strcmp(displayName(suffixStart:end), suffix)
    isVisualMesh = true;
    linkName = displayName(1:suffixStart - 1);
end
end

function valid = cachedRobotGraphicsAreValid(transformHandles)
valid = ~isempty(transformHandles) && iscell(transformHandles);
if ~valid
    return;
end
for handleIndex = 1:numel(transformHandles)
    candidate = transformHandles{handleIndex};
    if isempty(candidate) || ~isscalar(candidate)
        valid = false;
        return;
    end
    if ~ishandle(candidate)
        valid = false;
        return;
    end
end
end

function active = robotViewInteractionIsActive(figureHandle)
active = false;
if ~isappdata(figureHandle, 'RobotViewInteractionActive')
    return;
end
candidate = getappdata(figureHandle, 'RobotViewInteractionActive');
if ~isempty(candidate) && isscalar(candidate)
    active = logical(candidate);
end
end

function freezeAxesWithMargin(axesHandle, marginFraction)
limitNames = {'XLim', 'YLim', 'ZLim'};
for limitIndex = 1:numel(limitNames)
    limits = get(axesHandle, limitNames{limitIndex});
    limitSpan = diff(limits);
    if isempty(limitSpan) || ~isscalar(limitSpan) || ...
            ~isfinite(limitSpan) || limitSpan <= 0
        limitSpan = 1;
    end
    limits = limits + [-1 1] * marginFraction * limitSpan;
    set(axesHandle, limitNames{limitIndex}, limits);
end
end

function restorePreviousCurrentFigure(previousFigure, robotFigure)
restorePrevious = ~isempty(previousFigure) && isscalar(previousFigure);
if restorePrevious
    restorePrevious = ishandle(previousFigure);
end
if restorePrevious
    restorePrevious = ~isequal(previousFigure, robotFigure);
end
if restorePrevious
    try
        set(0, 'CurrentFigure', previousFigure);
    catch
    end
end
end

function drawBaseFrameAxes(axesHandle)
xRange = diff(get(axesHandle, 'XLim'));
yRange = diff(get(axesHandle, 'YLim'));
zRange = diff(get(axesHandle, 'ZLim'));
frameLength = 0.15 * max([xRange, yRange, zRange]);
validFrameLength = ~isempty(frameLength) && isscalar(frameLength);
if validFrameLength
    validFrameLength = isfinite(frameLength);
end
if validFrameLength
    validFrameLength = frameLength > 0;
end
if ~validFrameLength
    frameLength = 0.1;
end

wasHeld = ishold(axesHandle);
hold(axesHandle, 'on');
quiver3(axesHandle, 0, 0, 0, frameLength, 0, 0, 0, ...
    'Color', [0.85 0 0], 'LineWidth', 2, 'MaxHeadSize', 0.5);
quiver3(axesHandle, 0, 0, 0, 0, frameLength, 0, 0, ...
    'Color', [0 0.65 0], 'LineWidth', 2, 'MaxHeadSize', 0.5);
quiver3(axesHandle, 0, 0, 0, 0, 0, frameLength, 0, ...
    'Color', [0 0.25 0.9], 'LineWidth', 2, 'MaxHeadSize', 0.5);
text(axesHandle, 1.08 * frameLength, 0, 0, 'X', ...
    'Color', [0.85 0 0], 'FontWeight', 'bold');
text(axesHandle, 0, 1.08 * frameLength, 0, 'Y', ...
    'Color', [0 0.65 0], 'FontWeight', 'bold');
text(axesHandle, 0, 0, 1.08 * frameLength, 'Z', ...
    'Color', [0 0.25 0.9], 'FontWeight', 'bold');
text(axesHandle, 0, 0, 0, '  Link_Base', ...
    'Color', [0.15 0.15 0.15], 'FontWeight', 'bold');
if ~wasHeld
    hold(axesHandle, 'off');
end
end

function names = getRigidBodyTreeJointNames(robot)
names = {};
bodies = robot.Bodies;
for bodyIndex = 1:numel(bodies)
    joint = bodies{bodyIndex}.Joint;
    if ~strcmpi(joint.Type, 'fixed')
        names{end + 1} = joint.Name; %#ok<AGROW>
    end
end
end

function setupKinematicFeedback(block)
block.NumDialogPrms = 1;
axisCount = double(block.DialogPrm(1).Data);
if ~isscalar(axisCount) || axisCount < 1 || axisCount ~= floor(axisCount)
    error('SimulationModule:InvalidSFunctionAxisCount', ...
        'Kinematic Feedback axis count must be a positive integer.');
end

block.NumInputPorts = 3;
block.NumOutputPorts = 4;
for portIndex = 1:2
    block.InputPort(portIndex).Dimensions = axisCount;
    block.InputPort(portIndex).DatatypeID = 0;
    block.InputPort(portIndex).Complexity = 'Real';
    block.InputPort(portIndex).SamplingMode = 'Sample';
    block.InputPort(portIndex).DirectFeedthrough = false;
end
block.InputPort(3).Dimensions = 1;
block.InputPort(3).DatatypeID = 0;
block.InputPort(3).Complexity = 'Real';
block.InputPort(3).SamplingMode = 'Sample';
block.InputPort(3).DirectFeedthrough = true;
for portIndex = 1:4
    block.OutputPort(portIndex).Dimensions = axisCount;
    block.OutputPort(portIndex).DatatypeID = 0;
    block.OutputPort(portIndex).Complexity = 'Real';
    block.OutputPort(portIndex).SamplingMode = 'Sample';
end

block.SampleTimes = [-1 0];
block.SimStateCompliance = 'DefaultSimState';
block.RegBlockMethod('PostPropagationSetup', ...
    @kinematicFeedbackPostPropagation);
block.RegBlockMethod('InitializeConditions', ...
    @kinematicFeedbackInitialize);
block.RegBlockMethod('Outputs', @kinematicFeedbackOutputs);
block.RegBlockMethod('Update', @kinematicFeedbackUpdate);
end

function kinematicFeedbackPostPropagation(block)
axisCount = double(block.DialogPrm(1).Data);
block.NumDworks = 3;
dworkNames = {'qState', 'dqState', 'ddqState'};
for stateIndex = 1:numel(dworkNames)
    block.Dwork(stateIndex).Name = dworkNames{stateIndex};
    block.Dwork(stateIndex).Dimensions = axisCount;
    block.Dwork(stateIndex).DatatypeID = 0;
    block.Dwork(stateIndex).Complexity = 'Real';
    block.Dwork(stateIndex).UsedAsDiscState = true;
end
end

function kinematicFeedbackInitialize(block)
for stateIndex = 1:3
    block.Dwork(stateIndex).Data = ...
        zeros(block.Dwork(stateIndex).Dimensions, 1);
end
end

function kinematicFeedbackOutputs(block)
block.OutputPort(1).Data = block.Dwork(1).Data;
block.OutputPort(2).Data = block.Dwork(2).Data;
block.OutputPort(3).Data = block.Dwork(3).Data;
block.OutputPort(4).Data = zeros(block.OutputPort(4).Dimensions, 1);
end

function kinematicFeedbackUpdate(block)
TsValue = double(block.InputPort(3).Data);
if ~isscalar(TsValue) || ~isfinite(TsValue) || TsValue <= 0
    error('SimulationModule:InvalidRuntimeSampleTime', ...
        'The Simulation Ts input must be positive and finite.');
end
qPrevious = block.Dwork(1).Data;
dqPrevious = block.Dwork(2).Data;
qNext = double(block.InputPort(1).Data);
dqNext = (qNext - qPrevious) / TsValue;
ddqNext = (dqNext - dqPrevious) / TsValue;
block.Dwork(1).Data = qNext;
block.Dwork(2).Data = dqNext;
block.Dwork(3).Data = ddqNext;
end

function tf = isGeneratedSimulation(metadata)
tf = isstruct(metadata) && isfield(metadata, 'GeneratedBy') && ...
    strcmp(metadata.GeneratedBy, 'SimulationModule');
end

function tf = simulationIsCurrent(metadata, SimulationInfo, ...
        ProjectConfig, generatorVersion)
tf = isGeneratedSimulation(metadata) && ...
    isfield(metadata, 'GeneratorVersion') && ...
    metadata.GeneratorVersion == generatorVersion && ...
    isfield(metadata, 'SourceURDF') && ...
    strcmp(metadata.SourceURDF, SimulationInfo.sourceURDF) && ...
    isfield(metadata, 'AxisJointNames') && ...
    isequal(metadata.AxisJointNames, SimulationInfo.axisJointNames) && ...
    isfield(metadata, 'SystemConfigSignature') && ...
    strcmp(metadata.SystemConfigSignature, ProjectConfig.signature);
end

function layout = emptyBlockLayout()
layout.RelativePaths = {};
layout.Positions = {};
end

function layout = captureBlockLayout(subsystemPath)
layout = emptyBlockLayout();
blocks = find_system(subsystemPath, 'LookUnderMasks', 'none', ...
    'FollowLinks', 'off', 'Type', 'Block');
blocks(strcmp(blocks, subsystemPath)) = [];
prefixLength = numel(subsystemPath) + 2;
for blockIndex = 1:numel(blocks)
    layout.RelativePaths{end+1} = ...
        blocks{blockIndex}(prefixLength:end);
    layout.Positions{end+1} = ...
        get_param(blocks{blockIndex}, 'Position');
end
end

function restoreBlockLayout(subsystemPath, layout)
for blockIndex = 1:numel(layout.RelativePaths)
    blockPath = [subsystemPath '/' layout.RelativePaths{blockIndex}];
    if getSimulinkBlockHandle(blockPath) ~= -1
        set_param(blockPath, 'Position', layout.Positions{blockIndex});
    end
end
end

function clearSubsystem(subsystemPath)
lines = find_system(subsystemPath, 'FindAll', 'on', ...
    'SearchDepth', 1, 'Type', 'line');
for lineIndex = 1:numel(lines)
    try
        delete_line(lines(lineIndex));
    catch
    end
end
blocks = find_system(subsystemPath, 'SearchDepth', 1, 'Type', 'Block');
blocks(strcmp(blocks, subsystemPath)) = [];
for blockIndex = 1:numel(blocks)
    delete_block(blocks{blockIndex});
end
annotations = find_system(subsystemPath, 'FindAll', 'on', ...
    'SearchDepth', 1, 'Type', 'annotation');
for annotationIndex = 1:numel(annotations)
    delete(annotations(annotationIndex));
end
end

function requireFields(value, fieldNames, context)
if ~isstruct(value) || numel(value) ~= 1
    error('SimulationModule:ExpectedStruct', ...
        '%s must be one structure.', context);
end
for fieldIndex = 1:numel(fieldNames)
    if ~isfield(value, fieldNames{fieldIndex})
        error('SimulationModule:MissingField', ...
            '%s is missing "%s".', context, fieldNames{fieldIndex});
    end
end
end
