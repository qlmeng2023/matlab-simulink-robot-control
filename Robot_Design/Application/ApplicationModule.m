function varargout = ApplicationModule(varargin)
%APPLICATIONMODULE Build and operate the modular user application panel.
%
% Build-time use:
%   ApplicationInfo = ApplicationModule(modelName, 'apply', ...
%       RobotModel, ProjectConfig)
%
% User-panel use:
%   ApplicationModule('open_panel', modelName)
%
% The generated subsystem accepts the EtherCAT master status vector plus
% Safety permission (controller_enable) and outputs q_goal, pose_goal, run_mode,
% operation_mode, command_mode, chain_selection, apply_sequence, and
% clear_sequence, and a per-axis cst_selection mask. The goal signals
% are intended for the integrated Controller; Application does not command
% Simulation directly. The separate
% MATLAB figure uses only R2018a-compatible figure/uicontrol objects and is
% generated from IKConfig.chains and HardwareConfig rather than fixed arm,
% joint, or master counts.

if nargin >= 1 && ischar(varargin{1})
    command = lower(strtrim(char(varargin{1})));
    if strcmp(command, 'open_panel')
        if nargin < 2 || isempty(varargin{2})
            error('ApplicationModule:ModelRequired', ...
                'Pass the loaded root model name when opening the panel.');
        end
        openApplicationPanel(char(varargin{2}));
        if nargout > 0
            varargout{1} = [];
        end
        return;
    elseif strcmp(command, 'close_panel')
        if nargin >= 2 && ~isempty(varargin{2})
            closeApplicationPanel(char(varargin{2}));
        end
        if nargout > 0
            varargout{1} = [];
        end
        return;
    end
end

if nargin < 1 || isempty(varargin{1})
    error('ApplicationModule:ModelRequired', ...
        'Pass the loaded root model name to ApplicationModule.');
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

ApplicationInfo = validateApplicationConfiguration(RobotModel, ProjectConfig);
if strcmp(action, 'apply')
    synchronizeApplication(modelName, ApplicationInfo, ProjectConfig);
    upgradeCstApplication(modelName,ApplicationInfo);
elseif strcmp(action,'update_cst_path')
    upgradeCstApplication(modelName,ApplicationInfo);
elseif ~any(strcmp(action, {'load', 'validate'}))
    error('ApplicationModule:UnknownAction', ...
        'Unknown action "%s". Use "validate" or "apply".', action);
end

assignin('base', 'ApplicationInfo', ApplicationInfo);
if nargout > 0
    varargout{1} = ApplicationInfo;
end
end

function ApplicationInfo = validateApplicationConfiguration( ...
        RobotModel, ProjectConfig)
requireFields(RobotModel, {'sourceURDF'}, 'RobotModel');
requireFields(ProjectConfig, {'IKConfig', 'HardwareConfig', 'signature'}, ...
    'ProjectConfig');
requireFields(ProjectConfig.IKConfig, {'chains'}, 'ProjectConfig.IKConfig');
requireFields(ProjectConfig.HardwareConfig, ...
    {'masters', 'axes', 'operation_modes'}, ...
    'ProjectConfig.HardwareConfig');

axesConfig = ProjectConfig.HardwareConfig.axes;
masters = ProjectConfig.HardwareConfig.masters;
chains = ProjectConfig.IKConfig.chains;
if isempty(axesConfig) || ~isstruct(axesConfig)
    error('ApplicationModule:NoAxes', ...
        'HardwareConfig.axes must contain at least one commanded axis.');
end
if isempty(masters) || ~isstruct(masters)
    error('ApplicationModule:NoMasters', ...
        'HardwareConfig.masters must contain at least one EtherCAT master.');
end
if isempty(chains) || ~isstruct(chains)
    error('ApplicationModule:NoChains', ...
        'IKConfig.chains must contain at least one kinematic chain.');
end

operationModes = ProjectConfig.HardwareConfig.operation_modes;
requireFields(operationModes, {'CSP', 'CST'}, ...
    'ProjectConfig.HardwareConfig.operation_modes');
if double(operationModes.CSP) ~= 8 || double(operationModes.CST) ~= 10
    error('ApplicationModule:OperationModes', ...
        'CSP must equal 8 and CST must equal 10.');
end

axisJointNames = {axesConfig.joint_name};
masterNames = {masters.name};
chainNames = cell(1, numel(chains));
chainJointNames = cell(1, numel(chains));
chainAxisIndices = cell(1, numel(chains));
defaultQGoal = zeros(numel(axisJointNames), 1);

for chainIndex = 1:numel(chains)
    chain = chains(chainIndex);
    requireFields(chain, {'name', 'joints_name', 'rest_j_pos'}, ...
        sprintf('IKConfig.chains(%d)', chainIndex));
    chainNames{chainIndex} = char(chain.name);
    chainJointNames{chainIndex} = chain.joints_name(:).';
    restPosition = double(chain.rest_j_pos(:));
    if numel(restPosition) ~= numel(chainJointNames{chainIndex})
        error('ApplicationModule:ChainLengthMismatch', ...
            'Chain "%s" has inconsistent joint and rest-position lengths.', ...
            chainNames{chainIndex});
    end

    axisIndices = zeros(1, numel(chainJointNames{chainIndex}));
    for jointIndex = 1:numel(chainJointNames{chainIndex})
        match = find(strcmp(axisJointNames, ...
            chainJointNames{chainIndex}{jointIndex}), 1);
        if isempty(match)
            error('ApplicationModule:JointNotHardwareAxis', ...
                ['Chain "%s" joint "%s" is not present in ' ...
                 'HardwareConfig.axes.'], chainNames{chainIndex}, ...
                chainJointNames{chainIndex}{jointIndex});
        end
        axisIndices(jointIndex) = match;
        defaultQGoal(match) = restPosition(jointIndex);
    end
    chainAxisIndices{chainIndex} = uint32(axisIndices);
end

ApplicationInfo = struct();
ApplicationInfo.schemaVersion = uint32(5);
ApplicationInfo.sourceURDF = RobotModel.sourceURDF;
ApplicationInfo.axisCount = uint32(numel(axisJointNames));
ApplicationInfo.axisJointNames = axisJointNames;
ApplicationInfo.masterCount = uint32(numel(masterNames));
ApplicationInfo.masterNames = masterNames;
ApplicationInfo.masterStateIndices = ...
    uint32((0:numel(masterNames)-1) * 6 + 2);
ApplicationInfo.chainCount = uint32(numel(chainNames));
ApplicationInfo.chainNames = chainNames;
ApplicationInfo.chainJointNames = chainJointNames;
ApplicationInfo.chainAxisIndices = chainAxisIndices;
ApplicationInfo.chainBaseLinkNames = {chains.base_link_name};
ApplicationInfo.chainEndEffectorLinkNames = {chains.ee_link_name};
ApplicationInfo.defaultQGoal = defaultQGoal;
ApplicationInfo.defaultPoseGoal = repmat( ...
    [0; 0; 0; 1; 0; 0; 0], numel(chainNames), 1);
ApplicationInfo.operationModes = operationModes;
ApplicationInfo.commandModes = struct('JointGoal', uint8(1), ...
    'PoseGoalIK', uint8(2), 'CartesianTrajectory', uint8(3));
ApplicationInfo.targetDisplayUnit = 'deg';
ApplicationInfo.qGoalUnit = 'rad';
ApplicationInfo.poseGoalFormat = '[x y z qw qx qy qz]';
ApplicationInfo.poseGoalUnit = 'm and unit quaternion';
ApplicationInfo.systemConfigSignature = ProjectConfig.signature;
ApplicationInfo.cstReady = logical(ProjectConfig.ControllerConfig.cst_ready);
end

function upgradeCstApplication(modelName,info)
path = [modelName '/Application'];
constant = [path '/CST Selection'];
if getSimulinkBlockHandle(constant) == -1
    add_block('simulink/Sources/Constant',constant, ...
        'Value',sprintf('false(%d,1)',info.axisCount), ...
        'OutDataTypeStr','boolean','Position',[35 720 150 750]);
    add_block('simulink/Sinks/Out1',[path '/cst_selection'], ...
        'Port','9','Position',[430 725 460 745]);
    add_line(path,'CST Selection/1','cst_selection/1');
end
metadata=get_param(path,'UserData'); metadata.ApplicationInfo=info;
metadata.CstInterfaceVersion=uint32(1);
set_param(path,'UserData',metadata,'UserDataPersistent','on');
end

function synchronizeApplication(modelName, ApplicationInfo, ProjectConfig)
if ~bdIsLoaded(modelName)
    error('ApplicationModule:ModelNotLoaded', ...
        'The Simulink model "%s" must be loaded.', modelName);
end

applicationPath = [modelName '/Application'];
generatorVersion = uint32(7);
commandState = defaultCommandState(ApplicationInfo);
savedLayout = emptyBlockLayout();

if getSimulinkBlockHandle(applicationPath) == -1
    add_block('built-in/Subsystem', applicationPath, ...
        'Position', [480 70 790 330]);
else
    metadata = get_param(applicationPath, 'UserData');
    if ~isGeneratedApplication(metadata)
        error('ApplicationModule:ExistingApplication', ...
            ['A non-generated block named "Application" already exists. ' ...
             'It was not modified.']);
    end
    commandState = readCommandState(applicationPath, ...
        ApplicationInfo, commandState);
    synchronizeRootTopology(modelName);
    if applicationIsCurrent(metadata, ApplicationInfo, ...
            ProjectConfig, generatorVersion)
        setApplicationOpenCallback(applicationPath);
        fprintf('Application already matches SystemConfig; topology unchanged.\n');
        return;
    end
    if applicationStructureMatches(metadata, ApplicationInfo) && ...
            isfield(metadata, 'GeneratorVersion') && ...
            any(metadata.GeneratorVersion == uint32([5 7]))
        closeApplicationPanel(modelName);
        upgradeApplicationSafetyPorts(applicationPath, commandState);
        metadata.GeneratorVersion = generatorVersion;
        metadata.SystemConfigSignature = ProjectConfig.signature;
        metadata.ApplicationInfo = ApplicationInfo;
        set_param(applicationPath, 'UserData', metadata, ...
            'UserDataPersistent', 'on');
        setApplicationOpenCallback(applicationPath);
        synchronizeRootTopology(modelName);
        fprintf(['Application safety status, Apply sequence, and Clear ' ...
            'sequence were added in place.\n']);
        return;
    end
    closeApplicationPanel(modelName);
    savedLayout = captureBlockLayout(applicationPath);
    clearSubsystem(applicationPath);
end
publishRunMode(commandState.runMode);

set_param(applicationPath, ...
    'BackgroundColor', 'lightBlue', ...
    'FontWeight', 'bold', ...
    'Description', sprintf([ ...
        'R2018a user panel. Double-click to open. ' ...
        '%d chain(s), %d axis/axes, %d EtherCAT master(s).'], ...
        double(ApplicationInfo.chainCount), ...
        double(ApplicationInfo.axisCount), ...
        double(ApplicationInfo.masterCount)));
setApplicationOpenCallback(applicationPath);

masterStatusWidth = 6 * double(ApplicationInfo.masterCount);
add_block('simulink/Sources/In1', [applicationPath '/ethercat_status'], ...
    'Port', '1', 'PortDimensions', num2str(masterStatusWidth), ...
    'Position', [35 65 65 85]);
add_block('simulink/Sources/In1', ...
    [applicationPath '/controller_enable'], ...
    'Port', '2', 'PortDimensions', '1', ...
    'Position', [35 185 65 205]);

add_block('simulink/Sources/Constant', ...
    [applicationPath '/Master State Indices'], ...
    'Value', columnVectorExpression( ...
        double(ApplicationInfo.masterStateIndices)), ...
    'OutDataTypeStr', 'uint32', ...
    'Position', [35 120 175 150]);

decoderPath = [applicationPath '/Master Status Decoder'];
add_block('simulink/User-Defined Functions/MATLAB Function', ...
    decoderPath, 'Position', [235 60 470 165]);
root = sfroot;
chart = root.find('-isa', 'Stateflow.EMChart', 'Path', decoderPath);
if numel(chart) ~= 1
    error('ApplicationModule:StatusDecoderChart', ...
        'Unable to locate the generated Master Status Decoder chart.');
end
chart.Script = masterStatusDecoderScript();

add_block('simulink/Sinks/Display', ...
    [applicationPath '/Master State Display'], ...
    'Position', [525 55 700 90]);
add_block('simulink/Sinks/Display', ...
    [applicationPath '/Master OP Display'], ...
    'Position', [525 120 700 155]);
add_block('simulink/Sinks/Display', ...
    [applicationPath '/Safety Permission Display'], ...
    'Position', [525 185 700 220]);

add_block('simulink/Sources/Constant', ...
    [applicationPath '/Joint Goal'], ...
    'Value', columnVectorExpression(commandState.qGoal), ...
    'OutDataTypeStr', 'double', ...
    'Position', [235 225 470 260]);
add_block('simulink/Sources/Constant', ...
    [applicationPath '/Pose Goal'], ...
    'Value', columnVectorExpression(commandState.poseGoal), ...
    'OutDataTypeStr', 'double', ...
    'Position', [235 295 470 330]);
add_block('simulink/Sources/Constant', ...
    [applicationPath '/Run Mode'], ...
    'Value', sprintf('uint8(%d)', commandState.runMode), ...
    'OutDataTypeStr', 'uint8', ...
    'Position', [235 365 470 400]);
add_block('simulink/Sources/Constant', ...
    [applicationPath '/Operation Mode'], ...
    'Value', sprintf('int8(%d)', commandState.operationMode), ...
    'OutDataTypeStr', 'int8', ...
    'Position', [235 435 470 470]);
add_block('simulink/Sources/Constant', ...
    [applicationPath '/Command Mode'], ...
    'Value', sprintf('uint8(%d)', commandState.commandMode), ...
    'OutDataTypeStr', 'uint8', ...
    'Position', [235 505 470 540]);
add_block('simulink/Sources/Constant', ...
    [applicationPath '/Chain Selection'], ...
    'Value', sprintf('uint32(%d)', commandState.chainSelection), ...
    'OutDataTypeStr', 'uint32', ...
    'Position', [235 575 470 610]);
add_block('simulink/Sources/Constant', ...
    [applicationPath '/Apply Sequence'], ...
    'Value', sprintf('uint32(%d)', commandState.applySequence), ...
    'OutDataTypeStr', 'uint32', ...
    'Position', [235 645 470 680]);
add_block('simulink/Sources/Constant', ...
    [applicationPath '/Clear Sequence'], ...
    'Value', sprintf('uint32(%d)', commandState.clearSequence), ...
    'OutDataTypeStr', 'uint32', ...
    'Position', [235 715 470 750]);

outputNames = {'q_goal', 'pose_goal', 'run_mode', 'operation_mode', ...
    'command_mode', 'chain_selection', 'apply_sequence', 'clear_sequence'};
for outputIndex = 1:numel(outputNames)
    y = 225 + (outputIndex - 1) * 70;
    add_block('simulink/Sinks/Out1', ...
        [applicationPath '/' outputNames{outputIndex}], ...
        'Port', num2str(outputIndex), ...
        'Position', [760 y 790 y+20]);
end

add_line(applicationPath, 'ethercat_status/1', ...
    'Master Status Decoder/1', 'autorouting', 'on');
add_line(applicationPath, 'Master State Indices/1', ...
    'Master Status Decoder/2', 'autorouting', 'on');
add_line(applicationPath, 'Master Status Decoder/1', ...
    'Master State Display/1', 'autorouting', 'on');
add_line(applicationPath, 'Master Status Decoder/2', ...
    'Master OP Display/1', 'autorouting', 'on');
add_line(applicationPath, 'controller_enable/1', ...
    'Safety Permission Display/1');
add_line(applicationPath, 'Joint Goal/1', ...
    'q_goal/1', 'autorouting', 'on');
add_line(applicationPath, 'Pose Goal/1', ...
    'pose_goal/1', 'autorouting', 'on');
add_line(applicationPath, 'Run Mode/1', ...
    'run_mode/1', 'autorouting', 'on');
add_line(applicationPath, 'Operation Mode/1', ...
    'operation_mode/1', 'autorouting', 'on');
add_line(applicationPath, 'Command Mode/1', ...
    'command_mode/1', 'autorouting', 'on');
add_line(applicationPath, 'Chain Selection/1', ...
    'chain_selection/1', 'autorouting', 'on');
add_line(applicationPath, 'Apply Sequence/1', ...
    'apply_sequence/1', 'autorouting', 'on');
add_line(applicationPath, 'Clear Sequence/1', ...
    'clear_sequence/1', 'autorouting', 'on');

masterText = strjoin(ApplicationInfo.masterNames, ', ');
annotationText = sprintf([ ...
    'Double-click Application to open the user panel.\n' ...
    'run_mode: 0 = Simulation, 1 = Hardware\n' ...
    'operation_mode: 8 = CSP, 10 = CST\n' ...
    'command_mode: 1 = Joint, 2 = Pose IK, 3 = Cartesian\n' ...
    'chain_selection: 1..number of IKConfig chains\n' ...
    'Panel target angle unit: deg; q_goal unit: rad\n' ...
    'pose_goal per chain: [x y z qw qx qy qz]\n' ...
    'Goal outputs connect to Controller; no direct Simulation connection\n' ...
    'EtherCAT masters: %s'], masterText);
annotationHandle = Simulink.Annotation(applicationPath, annotationText);
annotationHandle.Position = [35 525 720 635];

restoreBlockLayout(applicationPath, savedLayout);

metadata = struct();
metadata.GeneratedBy = 'ApplicationModule';
metadata.GeneratorVersion = generatorVersion;
metadata.SourceURDF = ApplicationInfo.sourceURDF;
metadata.AxisJointNames = ApplicationInfo.axisJointNames;
metadata.MasterNames = ApplicationInfo.masterNames;
metadata.ChainNames = ApplicationInfo.chainNames;
metadata.SystemConfigSignature = ProjectConfig.signature;
metadata.ApplicationInfo = ApplicationInfo;
set_param(applicationPath, 'UserData', metadata, ...
    'UserDataPersistent', 'on');

synchronizeRootTopology(modelName);
fprintf(['Application synchronized: %d chain panel(s), %d target axis/axes, ' ...
    '%d EtherCAT master status display(s).\n'], ...
    double(ApplicationInfo.chainCount), ...
    double(ApplicationInfo.axisCount), ...
    double(ApplicationInfo.masterCount));
end

function state = defaultCommandState(ApplicationInfo)
state = struct();
state.qGoal = double(ApplicationInfo.defaultQGoal(:));
state.poseGoal = double(ApplicationInfo.defaultPoseGoal(:));
state.runMode = 0;
state.operationMode = double(ApplicationInfo.operationModes.CSP);
state.commandMode = double(ApplicationInfo.commandModes.JointGoal);
state.chainSelection = 1;
state.applySequence = 0;
state.clearSequence = 0;
end

function state = readCommandState(applicationPath, ApplicationInfo, state)
axisCount = double(ApplicationInfo.axisCount);
state.qGoal = readVectorBlock([applicationPath '/Joint Goal'], ...
    state.qGoal, axisCount);
% Preserve target values when upgrading the earlier q_cmd-based generator.
state.qGoal = readVectorBlock([applicationPath '/Target Joint Positions'], ...
    state.qGoal, axisCount);
state.poseGoal = readVectorBlock([applicationPath '/Pose Goal'], ...
    state.poseGoal, 7 * double(ApplicationInfo.chainCount));
state.runMode = readScalarBlock([applicationPath '/Run Mode'], ...
    state.runMode);
state.operationMode = readScalarBlock([applicationPath '/Operation Mode'], ...
    state.operationMode);
state.commandMode = readScalarBlock([applicationPath '/Command Mode'], ...
    state.commandMode);
state.chainSelection = readScalarBlock( ...
    [applicationPath '/Chain Selection'], state.chainSelection);
state.applySequence = readScalarBlock( ...
    [applicationPath '/Apply Sequence'], state.applySequence);
state.clearSequence = readScalarBlock( ...
    [applicationPath '/Clear Sequence'], state.clearSequence);
if ~any(state.runMode == [0 1])
    state.runMode = 0;
end
if ~any(state.operationMode == ...
        [double(ApplicationInfo.operationModes.CSP), ...
         double(ApplicationInfo.operationModes.CST)])
    state.operationMode = double(ApplicationInfo.operationModes.CSP);
end
if ~any(state.commandMode == [1 2 3])
    state.commandMode = double(ApplicationInfo.commandModes.JointGoal);
end
if state.chainSelection < 1 || ...
        state.chainSelection > double(ApplicationInfo.chainCount) || ...
        state.chainSelection ~= floor(state.chainSelection)
    state.chainSelection = 1;
end
if state.applySequence < 0 || state.applySequence ~= floor(state.applySequence)
    state.applySequence = 0;
end
if state.clearSequence < 0 || state.clearSequence ~= floor(state.clearSequence)
    state.clearSequence = 0;
end
end

function value = readVectorBlock(blockPath, fallback, expectedCount)
value = fallback;
if getSimulinkBlockHandle(blockPath) == -1
    return;
end
try
    candidate = evalin('base', get_param(blockPath, 'Value'));
    candidate = double(candidate(:));
    if numel(candidate) == expectedCount && all(isfinite(candidate))
        value = candidate;
    end
catch
end
end

function value = readScalarBlock(blockPath, fallback)
value = fallback;
if getSimulinkBlockHandle(blockPath) == -1
    return;
end
try
    candidate = double(evalin('base', get_param(blockPath, 'Value')));
    if isscalar(candidate) && isfinite(candidate)
        value = candidate;
    end
catch
end
end

function upgradeApplicationSafetyPorts(applicationPath, commandState)
ensureInport(applicationPath, 'controller_enable', 2, [35 185 65 205]);
ensureDisplay(applicationPath, 'Safety Permission Display', [525 185 700 220]);

ensureConstant(applicationPath, 'Apply Sequence', ...
    sprintf('uint32(%d)', commandState.applySequence), 'uint32', ...
    [235 645 470 680]);
ensureConstant(applicationPath, 'Clear Sequence', ...
    sprintf('uint32(%d)', commandState.clearSequence), 'uint32', ...
    [235 715 470 750]);
ensureOutport(applicationPath, 'apply_sequence', 7, [760 645 790 665]);
ensureOutport(applicationPath, 'clear_sequence', 8, [760 715 790 735]);

connectLocalIfMissing(applicationPath, 'controller_enable', 1, ...
    'Safety Permission Display', 1);
connectLocalIfMissing(applicationPath, 'Apply Sequence', 1, ...
    'apply_sequence', 1);
connectLocalIfMissing(applicationPath, 'Clear Sequence', 1, ...
    'clear_sequence', 1);
end

function ensureInport(parentPath, name, portNumber, position)
blockPath = [parentPath '/' name];
if getSimulinkBlockHandle(blockPath) == -1
    add_block('simulink/Sources/In1', blockPath, ...
        'Port', num2str(portNumber), 'PortDimensions', '1', ...
        'Position', position);
else
    set_param(blockPath, 'Port', num2str(portNumber), ...
        'PortDimensions', '1');
end
end

function ensureOutport(parentPath, name, portNumber, position)
blockPath = [parentPath '/' name];
if getSimulinkBlockHandle(blockPath) == -1
    add_block('simulink/Sinks/Out1', blockPath, ...
        'Port', num2str(portNumber), 'Position', position);
else
    set_param(blockPath, 'Port', num2str(portNumber));
end
end

function ensureDisplay(parentPath, name, position)
blockPath = [parentPath '/' name];
if getSimulinkBlockHandle(blockPath) == -1
    add_block('simulink/Sinks/Display', blockPath, 'Position', position);
end
end

function ensureConstant(parentPath, name, value, dataType, position)
blockPath = [parentPath '/' name];
if getSimulinkBlockHandle(blockPath) == -1
    add_block('simulink/Sources/Constant', blockPath, ...
        'Value', value, 'OutDataTypeStr', dataType, 'Position', position);
else
    set_param(blockPath, 'Value', value, 'OutDataTypeStr', dataType);
end
end

function connectLocalIfMissing(parentPath, sourceName, sourcePortIndex, ...
        destinationName, destinationPortIndex)
sourcePorts = get_param([parentPath '/' sourceName], 'PortHandles');
destinationPorts = get_param([parentPath '/' destinationName], 'PortHandles');
sourcePort = sourcePorts.Outport(sourcePortIndex);
destinationPort = destinationPorts.Inport(destinationPortIndex);
incomingLine = get_param(destinationPort, 'Line');
if incomingLine == -1
    add_line(parentPath, sourcePort, destinationPort);
    return;
end
if get_param(incomingLine, 'SrcPortHandle') ~= sourcePort
    error('ApplicationModule:SafetyPortOccupied', ...
        'A generated Application safety port is already connected.');
end
end

function synchronizeRootTopology(modelName)
requiredBlocks = {[modelName '/Initialization'], ...
    [modelName '/Application']};
for blockIndex = 1:numel(requiredBlocks)
    if getSimulinkBlockHandle(requiredBlocks{blockIndex}) == -1
        error('ApplicationModule:MissingRootBlock', ...
            'Required block does not exist: %s', requiredBlocks{blockIndex});
    end
end

connectRootPort(modelName, 'Initialization', 1, ...
    'Application', 1, 'ethercat_status');
disconnectRootPortIfExact(modelName, 'Application', 1, 'Simulation', 1);
disconnectRootPortIfExact(modelName, 'Application', 2, 'Simulation', 2);
removeGeneratedTerminator(modelName, 'Reserved run_mode');
removeGeneratedTerminator(modelName, 'Reserved operation_mode');
removeGeneratedTerminator(modelName, 'Reserved command_mode');
removeGeneratedTerminator(modelName, 'Reserved chain_selection');
end

function connectRootPort(modelName, sourceBlock, sourcePort, ...
        destinationBlock, destinationPort, signalName)
removeDanglingSignalLines(modelName, signalName);
sourcePath = [modelName '/' sourceBlock];
destinationPath = [modelName '/' destinationBlock];
sourceHandles = get_param(sourcePath, 'PortHandles');
destinationHandles = get_param(destinationPath, 'PortHandles');
if numel(sourceHandles.Outport) < sourcePort || ...
        numel(destinationHandles.Inport) < destinationPort
    error('ApplicationModule:RootPortMissing', ...
        'Cannot connect %s/%d to %s/%d.', ...
        sourceBlock, sourcePort, destinationBlock, destinationPort);
end

desiredSource = sourceHandles.Outport(sourcePort);
destinationHandle = destinationHandles.Inport(destinationPort);
incomingLine = get_param(destinationHandle, 'Line');
if incomingLine == -1
    lineHandle = add_line(modelName, desiredSource, destinationHandle, ...
        'autorouting', 'on');
    set_param(lineHandle, 'Name', signalName);
    return;
end

existingSource = get_param(incomingLine, 'SrcPortHandle');
if existingSource == desiredSource
    return;
end
if existingSource == -1 && ...
        strcmp(get_param(incomingLine, 'Name'), signalName)
    delete_line(incomingLine);
    lineHandle = add_line(modelName, desiredSource, destinationHandle, ...
        'autorouting', 'on');
    set_param(lineHandle, 'Name', signalName);
    return;
end
error('ApplicationModule:OccupiedDestination', ...
    ['The destination %s/%d is already connected to another source. ' ...
     'The existing line was not changed.'], ...
    destinationBlock, destinationPort);
end

function removeDanglingSignalLines(modelName, signalName)
lines = find_system(modelName, 'FindAll', 'on', ...
    'SearchDepth', 1, 'Type', 'line');
hasDangling = false;
for lineIndex = 1:numel(lines)
    try
        if ~strcmp(get_param(lines(lineIndex), 'Name'), signalName)
            continue;
        end
        sourcePort = get_param(lines(lineIndex), 'SrcPortHandle');
        destinationPorts = get_param(lines(lineIndex), 'DstPortHandle');
        if isempty(sourcePort) || any(sourcePort == -1) || ...
                isempty(destinationPorts) || any(destinationPorts == -1)
            hasDangling = true;
            break;
        end
    catch
    end
end
if ~hasDangling
    return;
end
for lineIndex = 1:numel(lines)
    try
        if strcmp(get_param(lines(lineIndex), 'Name'), signalName)
            delete_line(lines(lineIndex));
        end
    catch
    end
end
end

function disconnectRootPortIfExact(modelName, sourceBlock, sourcePort, ...
        destinationBlock, destinationPort)
sourcePath = [modelName '/' sourceBlock];
destinationPath = [modelName '/' destinationBlock];
if getSimulinkBlockHandle(sourcePath) == -1 || ...
        getSimulinkBlockHandle(destinationPath) == -1
    return;
end
sourceHandles = get_param(sourcePath, 'PortHandles');
destinationHandles = get_param(destinationPath, 'PortHandles');
if numel(sourceHandles.Outport) < sourcePort || ...
        numel(destinationHandles.Inport) < destinationPort
    return;
end
incomingLine = get_param(destinationHandles.Inport(destinationPort), 'Line');
if incomingLine == -1
    return;
end
if get_param(incomingLine, 'SrcPortHandle') == ...
        sourceHandles.Outport(sourcePort)
    delete_line(incomingLine);
end
end

function removeGeneratedTerminator(modelName, blockName)
terminatorPath = [modelName '/' blockName];
if getSimulinkBlockHandle(terminatorPath) == -1
    return;
end
if ~strcmp(get_param(terminatorPath, 'BlockType'), 'Terminator')
    error('ApplicationModule:ReservedNameOccupied', ...
        'Block "%s" is not a generated Terminator and was not removed.', ...
        blockName);
end
delete_block(terminatorPath);
end

function setApplicationOpenCallback(applicationPath)
set_param(applicationPath, 'OpenFcn', ...
    'ApplicationModule(''open_panel'', bdroot);');
end

function script = masterStatusDecoderScript()
lines = { ...
    'function [master_state, master_op] = DecodeMasterStatus(ethercat_status, state_indices)' ...
    '%#codegen' ...
    '% EtherCAT master state 8 means OP. Missing data remains zero.' ...
    'master_state = zeros(size(state_indices), ''uint8'');' ...
    'master_op = false(size(state_indices));' ...
    'for k = 1:numel(state_indices)' ...
    '    index = double(state_indices(k));' ...
    '    if index >= 1 && index <= numel(ethercat_status)' ...
    '        master_state(k) = uint8(ethercat_status(index));' ...
    '    end' ...
    '    master_op(k) = master_state(k) == uint8(8);' ...
    'end' ...
    'end'};
script = sprintf('%s\n', lines{:});
end

function openApplicationPanel(modelName)
if ~bdIsLoaded(modelName)
    error('ApplicationModule:ModelNotLoaded', ...
        'The Simulink model "%s" must be loaded.', modelName);
end
applicationPath = [modelName '/Application'];
if getSimulinkBlockHandle(applicationPath) == -1
    error('ApplicationModule:ApplicationMissing', ...
        'Run initializeProject with action "apply" first.');
end
metadata = get_param(applicationPath, 'UserData');
if ~isGeneratedApplication(metadata) || ...
        ~isfield(metadata, 'ApplicationInfo')
    error('ApplicationModule:ApplicationMetadata', ...
        'Application metadata is unavailable. Run apply again.');
end
ApplicationInfo = metadata.ApplicationInfo;
ApplicationInfo = currentPanelConfiguration(ApplicationInfo);

tag = panelTag(modelName);
existingFigure = findall(0, 'Type', 'figure', 'Tag', tag);
if ~isempty(existingFigure)
    figure(existingFigure(1));
    refreshPanelTargets(existingFigure(1));
    refreshStatusCallback([], [], existingFigure(1));
    return;
end

chainCount = double(ApplicationInfo.chainCount);
jointCounts = zeros(1, chainCount);
for chainIndex = 1:chainCount
    jointCounts(chainIndex) = ...
        numel(ApplicationInfo.chainJointNames{chainIndex});
end
columnCount = min(2, chainCount);
rowCount = ceil(chainCount / columnCount);
rowJointMaximum = max(jointCounts);
chainPanelHeight = max(261, 58 + rowJointMaximum * 29);
topPanelHeight = max(226, ...
    78 + 36 * double(ApplicationInfo.masterCount));
figureWidth = 1000;
topMargin = 30;
sectionGap = 20;
rowGap = 10;
bottomMargin = 140;
figureHeight = topMargin + topPanelHeight + sectionGap + ...
    rowCount * chainPanelHeight + (rowCount - 1) * rowGap + bottomMargin;
topPanelY = figureHeight - topMargin - topPanelHeight;

figureHandle = figure( ...
    'Name', ['Robot Application Panel - ' modelName], ...
    'Tag', tag, ...
    'NumberTitle', 'off', ...
    'MenuBar', 'none', ...
    'ToolBar', 'none', ...
    'Resize', 'off', ...
    'Color', [0.94 0.94 0.94], ...
    'Position', [80 50 figureWidth figureHeight], ...
    'CloseRequestFcn', @(source, event) ...
        closePanelCallback(source, event));

runPanel = uipanel('Parent', figureHandle, ...
    'Title', 'Execution Environment', ...
    'Units', 'pixels', 'Position', ...
    [20 topPanelY 210 topPanelHeight]);
uicontrol('Parent', runPanel, 'Style', 'text', ...
    'String', 'Simulation / Hardware', ...
    'HorizontalAlignment', 'left', ...
    'Position', [15 topPanelHeight-52 175 20]);
runModePopup = uicontrol('Parent', runPanel, 'Style', 'popupmenu', ...
    'String', {'Simulation', 'Hardware'}, ...
    'Position', [15 topPanelHeight-82 175 28], ...
    'Callback', @(source, event) ...
        runModeChanged(source, event, figureHandle));
uicontrol('Parent', runPanel, 'Style', 'text', ...
    'String', 'Active kinematic chain', ...
    'HorizontalAlignment', 'left', ...
    'Position', [15 topPanelHeight-122 175 20]);
chainSelectionPopup = uicontrol('Parent', runPanel, ...
    'Style', 'popupmenu', ...
    'String', ApplicationInfo.chainNames, ...
    'Position', [15 topPanelHeight-152 175 28], ...
    'Callback', @(source, event) ...
        chainSelectionChanged(source, event, figureHandle));

modePanel = uipanel('Parent', figureHandle, ...
    'Title', 'Operation Mode', ...
    'Units', 'pixels', 'Position', ...
    [245 topPanelY 210 topPanelHeight]);
uicontrol('Parent', modePanel, 'Style', 'text', ...
    'String', 'CiA 402 mode command', ...
    'HorizontalAlignment', 'left', ...
    'Position', [15 topPanelHeight-52 175 20]);
operationModePopup = uicontrol('Parent', modePanel, ...
    'Style', 'popupmenu', ...
    'String', {'CSP (8)', 'CST (10)'}, ...
    'Position', [15 topPanelHeight-82 175 28], ...
    'Callback', @(source, event) ...
        operationModeChanged(source, event, figureHandle));
uicontrol('Parent', modePanel, 'Style', 'text', ...
    'String', 'Command source', ...
    'HorizontalAlignment', 'left', ...
    'Position', [15 topPanelHeight-122 175 20]);
commandModePopup = uicontrol('Parent', modePanel, ...
    'Style', 'popupmenu', ...
    'String', {'Joint Goal', 'Pose Goal + IK', ...
        'Cartesian Trajectory'}, ...
    'Position', [15 topPanelHeight-152 175 28], ...
    'Callback', @(source, event) ...
        commandModeChanged(source, event, figureHandle));
cstStatusText = uicontrol('Parent',modePanel,'Style','text', ...
    'String','Gravity model pending','HorizontalAlignment','left', ...
    'Position',[15 43 175 24],'Visible','off');
returnCspButton = uicontrol('Parent',modePanel,'Style','pushbutton', ...
    'String','Return CST joints to CSP','Tag','ReturnCspButton', ...
    'Position',[15 10 175 28],'Visible','off', ...
    'Callback',@(source,event) returnCspCallback(figureHandle));

statusPanel = uipanel('Parent', figureHandle, ...
    'Title', 'EtherCAT Master Status', ...
    'Units', 'pixels', 'Position', ...
    [470 topPanelY 510 topPanelHeight]);
masterStateText = gobjects(1, double(ApplicationInfo.masterCount));
masterOpText = gobjects(1, double(ApplicationInfo.masterCount));
for masterIndex = 1:double(ApplicationInfo.masterCount)
    y = topPanelHeight - 41 - (masterIndex - 1) * 36;
    uicontrol('Parent', statusPanel, 'Style', 'text', ...
        'String', ApplicationInfo.masterNames{masterIndex}, ...
        'HorizontalAlignment', 'left', ...
        'Position', [15 y 220 22]);
    masterStateText(masterIndex) = uicontrol( ...
        'Parent', statusPanel, 'Style', 'text', ...
        'String', 'State: 0', ...
        'HorizontalAlignment', 'left', ...
        'Position', [245 y 95 22]);
    masterOpText(masterIndex) = uicontrol( ...
        'Parent', statusPanel, 'Style', 'text', ...
        'String', 'NOT OP', ...
        'ForegroundColor', [0.75 0 0], ...
        'FontWeight', 'bold', ...
        'HorizontalAlignment', 'left', ...
        'Position', [355 y 120 22]);
end
uicontrol('Parent', statusPanel, 'Style', 'text', ...
    'String', 'Safety', 'HorizontalAlignment', 'left', ...
    'FontWeight', 'bold', 'Position', [15 18 90 22]);
safetyStatusText = uicontrol('Parent', statusPanel, 'Style', 'text', ...
    'String', 'READY', 'HorizontalAlignment', 'left', ...
    'ForegroundColor', [0 0.55 0], 'FontWeight', 'bold', ...
    'Position', [110 18 90 22]);
safetyDetailText = uicontrol('Parent', statusPanel, 'Style', 'text', ...
    'String', 'controller_enable: 1', 'HorizontalAlignment', 'left', ...
    'Position', [205 18 280 22]);

chainEdits = cell(1, chainCount);
jointControls = cell(1, chainCount);
cstJointControls = cell(1,chainCount);
poseEdits = cell(1, chainCount);
poseControls = cell(1, chainCount);
chainPanelWidth = floor((figureWidth - 50) / columnCount);
for chainIndex = 1:chainCount
    columnIndex = mod(chainIndex - 1, columnCount);
    rowIndex = floor((chainIndex - 1) / columnCount);
    x = 20 + columnIndex * (chainPanelWidth + 10);
    y = topPanelY - sectionGap - (rowIndex + 1) * chainPanelHeight - ...
        rowIndex * rowGap;
    chainPanel = uipanel('Parent', figureHandle, ...
        'Title', ApplicationInfo.chainNames{chainIndex}, ...
        'Units', 'pixels', ...
        'Position', [x y chainPanelWidth chainPanelHeight]);
    jointNames = ApplicationInfo.chainJointNames{chainIndex};
    chainEdits{chainIndex} = gobjects(1, numel(jointNames));
    cstJointControls{chainIndex} = gobjects(1,numel(jointNames));
    for jointIndex = 1:numel(jointNames)
        controlY = chainPanelHeight - 55 - (jointIndex - 1) * 29;
        cstJointControls{chainIndex}(jointIndex) = uicontrol( ...
            'Parent',chainPanel,'Style','checkbox','String',jointNames{jointIndex}, ...
            'Tag',sprintf('CstAxis_%d',ApplicationInfo.chainAxisIndices{chainIndex}(jointIndex)), ...
            'Position',[15 controlY chainPanelWidth-30 25],'Visible','off', ...
            'Callback',@(source,event) setTargetControlsEnabled(figureHandle));
        jointLabel = uicontrol('Parent', chainPanel, 'Style', 'text', ...
            'String', jointNames{jointIndex}, ...
            'HorizontalAlignment', 'left', ...
            'Position', [15 controlY 255 22]);
        chainEdits{chainIndex}(jointIndex) = uicontrol( ...
            'Parent', chainPanel, 'Style', 'edit', ...
            'BackgroundColor', 'white', ...
            'HorizontalAlignment', 'right', ...
            'Position', [280 controlY 115 24]);
        jointUnit = uicontrol('Parent', chainPanel, 'Style', 'text', ...
            'String', 'deg', ...
            'HorizontalAlignment', 'left', ...
            'Position', [405 controlY 40 22]);
        jointControls{chainIndex} = [jointControls{chainIndex} ...
            jointLabel chainEdits{chainIndex}(jointIndex) jointUnit];
    end
    poseLabels = {'x','y','z','qw','qx','qy','qz'};
    poseEdits{chainIndex} = gobjects(1, 7);
    for component = 1:7
        controlY = chainPanelHeight - 55 - (component-1)*29;
        poseLabel = uicontrol('Parent',chainPanel,'Style','text', ...
            'String',poseLabels{component},'HorizontalAlignment','left', ...
            'Visible','off','Position',[15 controlY 255 22]);
        poseEdits{chainIndex}(component) = uicontrol( ...
            'Parent',chainPanel,'Style','edit','BackgroundColor','white', ...
            'HorizontalAlignment','right','Visible','off', ...
            'Tag',sprintf('PoseGoal_%d_%s',chainIndex,poseLabels{component}), ...
            'Position',[280 controlY 115 24]);
        unit = 'unitless';
        if component <= 3, unit = 'm'; end
        poseUnit = uicontrol('Parent',chainPanel,'Style','text', ...
            'String',unit,'HorizontalAlignment','left','Visible','off', ...
            'Position',[405 controlY 60 22]);
        poseControls{chainIndex} = [poseControls{chainIndex} ...
            poseLabel poseEdits{chainIndex}(component) poseUnit];
    end
    baseLabel = uicontrol('Parent',chainPanel,'Style','text', ...
        'String',sprintf('Base: %s   EE: %s', ...
        ApplicationInfo.chainBaseLinkNames{chainIndex}, ...
        ApplicationInfo.chainEndEffectorLinkNames{chainIndex}), ...
        'HorizontalAlignment','left','Visible','off', ...
        'Position',[15 chainPanelHeight-30 chainPanelWidth-30 18]);
    poseControls{chainIndex} = [poseControls{chainIndex} baseLabel];
end

applyButton = uicontrol('Parent', figureHandle, ...
    'Style', 'pushbutton', 'String', 'Apply Selected q_goal', ...
    'Position', [20 18 175 32], ...
    'Callback', @(source, event) ...
        applyTargetsCallback(source, event, figureHandle));
restButton = uicontrol('Parent', figureHandle, ...
    'Style', 'pushbutton', 'String', 'Load Rest Positions', ...
    'Position', [210 18 175 32], ...
    'Callback', @(source, event) ...
        loadRestPositionsCallback(source, event, figureHandle));
startSimulationButton = uicontrol('Parent', figureHandle, ...
    'Style', 'pushbutton', 'String', 'Start Simulation', ...
    'Tag', 'StartSimulationButton', ...
    'Interruptible', 'off', 'BusyAction', 'cancel', ...
    'Position', [400 18 160 32], ...
    'Callback', @(source, event) ...
        startSimulationCallback(source, event, figureHandle));
clearSafetyButton = uicontrol('Parent', figureHandle, ...
    'Style', 'pushbutton', 'String', 'Clear Safety Fault', ...
    'Position', [570 18 135 32], ...
    'Callback', @(source, event) ...
        clearSafetyCallback(source, event, figureHandle));
messageText = uicontrol('Parent', figureHandle, ...
    'Style', 'text', ...
    'String', 'Ready. Master state defaults to 0 when data is unavailable.', ...
    'HorizontalAlignment', 'left', ...
    'Position', [715 20 265 26]);

recordStartButton = uicontrol('Parent', figureHandle, ...
    'Style', 'pushbutton', 'String', 'Start Recording', ...
    'Tag', 'StartRecordingButton', ...
    'Interruptible', 'off', 'BusyAction', 'cancel', ...
    'Position', [20 63 175 30], ...
    'Callback', @(source, event) ...
        recorderCallback('start', figureHandle));
recordStopButton = uicontrol('Parent', figureHandle, ...
    'Style', 'pushbutton', 'String', 'Stop Recording', ...
    'Tag', 'StopRecordingButton', ...
    'Interruptible', 'off', 'BusyAction', 'cancel', ...
    'Position', [210 63 175 30], ...
    'Callback', @(source, event) ...
        recorderCallback('stop', figureHandle));
recordSaveButton = uicontrol('Parent', figureHandle, ...
    'Style', 'pushbutton', 'String', 'Save Pending Recording', ...
    'Tag', 'SaveRecordingButton', ...
    'Interruptible', 'off', 'BusyAction', 'cancel', ...
    'Position', [400 63 175 30], ...
    'Callback', @(source, event) ...
        recorderCallback('save', figureHandle));
uicontrol('Parent', figureHandle, 'Style', 'text', ...
    'String', 'Record category', 'HorizontalAlignment', 'left', ...
    'Position', [590 68 95 22]);
recordCategories = DataRecorderModule('categories', modelName);
recordCategoryPopup = uicontrol('Parent', figureHandle, ...
    'Style', 'popupmenu', 'Tag', 'RecordingCategoryPopup', ...
    'String', [{'Select category...'} recordCategories], ...
    'Position', [690 63 290 30], ...
    'TooltipString', ['Choose the experiment type before Start Recording. ' ...
        'This selects the save folder; it does not change robot motion.'], ...
    'Callback', @(source, event) ...
        refreshRecorderControls(figureHandle));
recordStatusText = uicontrol('Parent', figureHandle, ...
    'Style', 'text', 'Tag', 'RecordingStatusText', ...
    'String', 'Hardware recording only.', ...
    'HorizontalAlignment', 'left', ...
    'Position', [20 101 960 22]);

panelData = struct();
panelData.modelName = modelName;
panelData.applicationPath = applicationPath;
panelData.info = ApplicationInfo;
panelData.runModePopup = runModePopup;
panelData.operationModePopup = operationModePopup;
panelData.commandModePopup = commandModePopup;
panelData.cstStatusText = cstStatusText;
panelData.returnCspButton = returnCspButton;
panelData.cstJointControls = cstJointControls;
panelData.chainSelectionPopup = chainSelectionPopup;
panelData.masterStateText = masterStateText;
panelData.masterOpText = masterOpText;
panelData.safetyStatusText = safetyStatusText;
panelData.safetyDetailText = safetyDetailText;
panelData.chainEdits = chainEdits;
panelData.jointControls = jointControls;
panelData.poseEdits = poseEdits;
panelData.poseControls = poseControls;
panelData.applyButton = applyButton;
panelData.restButton = restButton;
panelData.startSimulationButton = startSimulationButton;
panelData.clearSafetyButton = clearSafetyButton;
panelData.messageText = messageText;
panelData.lastSafetyFault = false;
panelData.simulationStartInProgress = false;
panelData.recordStartButton = recordStartButton;
panelData.recordStopButton = recordStopButton;
panelData.recordSaveButton = recordSaveButton;
panelData.recordCategoryPopup = recordCategoryPopup;
panelData.recordCategories = recordCategories;
panelData.recordStatusText = recordStatusText;
panelData.recordingBusy = false;
panelData.timer = [];
guidata(figureHandle, panelData);

refreshPanelTargets(figureHandle);
panelData = guidata(figureHandle);
panelData.timer = timer( ...
    'ExecutionMode', 'fixedSpacing', ...
    'Period', 0.25, ...
    'BusyMode', 'drop', ...
    'TimerFcn', @(source, event) ...
        refreshStatusCallback(source, event, figureHandle));
guidata(figureHandle, panelData);
start(panelData.timer);
refreshStatusCallback([], [], figureHandle);
end

function refreshPanelTargets(figureHandle)
if ~ishandle(figureHandle)
    return;
end
data = guidata(figureHandle);
if isempty(data) || ~bdIsLoaded(data.modelName)
    return;
end
qGoal = readVectorBlock( ...
    [data.applicationPath '/Joint Goal'], ...
    data.info.defaultQGoal, double(data.info.axisCount));
poseGoal = readVectorBlock([data.applicationPath '/Pose Goal'], ...
    data.info.defaultPoseGoal, 7*double(data.info.chainCount));
runMode = readScalarBlock([data.applicationPath '/Run Mode'], 0);
operationMode = readScalarBlock( ...
    [data.applicationPath '/Operation Mode'], ...
    double(data.info.operationModes.CSP));
commandMode = readScalarBlock( ...
    [data.applicationPath '/Command Mode'], ...
    double(data.info.commandModes.JointGoal));
chainSelection = readScalarBlock( ...
    [data.applicationPath '/Chain Selection'], 1);
set(data.runModePopup, 'Value', 1 + double(runMode ~= 0));
if operationMode == double(data.info.operationModes.CST)
    set(data.operationModePopup, 'Value', 2);
else
    set(data.operationModePopup, 'Value', 1);
end
set(data.commandModePopup, 'Value', ...
    max(1, min(3, round(commandMode))));
set(data.chainSelectionPopup, 'Value', ...
    max(1, min(double(data.info.chainCount), round(chainSelection))));

for chainIndex = 1:double(data.info.chainCount)
    axisIndices = double(data.info.chainAxisIndices{chainIndex});
    targetDegrees = qGoal(axisIndices) * 180 / pi;
    for jointIndex = 1:numel(axisIndices)
        set(data.chainEdits{chainIndex}(jointIndex), ...
            'String', sprintf('%.6g', targetDegrees(jointIndex)));
    end
    pose = poseGoal((chainIndex-1)*7+(1:7));
    for component = 1:7
        set(data.poseEdits{chainIndex}(component), ...
            'String',sprintf('%.12g',pose(component)));
    end
end
mask=readVectorBlock([data.applicationPath '/CST Selection'], ...
    zeros(double(data.info.axisCount),1),double(data.info.axisCount));
for chain=1:numel(data.cstJointControls)
    for joint=1:numel(data.cstJointControls{chain})
        axis=double(data.info.chainAxisIndices{chain}(joint));
        set(data.cstJointControls{chain}(joint),'Value',double(mask(axis)~=0));
    end
end
setTargetControlsEnabled(figureHandle);
end

function runModeChanged(source, ~, figureHandle)
data = guidata(figureHandle);
runMode = get(source, 'Value') - 1;
try
    previousRunMode = readScalarBlock( ...
        [data.applicationPath '/Run Mode'], 0);
    simulationStatus = get_param(data.modelName, 'SimulationStatus');
    if ~strcmp(simulationStatus, 'stopped') && runMode ~= previousRunMode
        set(source, 'Value', previousRunMode + 1);
        errordlg(['Stop the current model before switching between ' ...
            'Simulation and Hardware variants.'], ...
            'Run Mode Switch Requires Stopped Model');
        return;
    end
    set_param([data.applicationPath '/Run Mode'], ...
        'Value', sprintf('uint8(%d)', runMode));
    publishRunMode(runMode);
    set_param(data.modelName, 'SimulationCommand', 'update');
    if runMode == 0
        set(data.messageText, 'String', ...
            ['Simulation variant selected. Interface and EtherCAT I/O ' ...
             'are inactive.']);
    else
        set(data.messageText, 'String', ...
            ['Hardware variant selected. Simulation visualization is ' ...
             'inactive and Controller commands are routed to Interface.']);
    end
catch updateError
    errordlg(updateError.message, 'Run Mode Update Failed');
end
end

function operationModeChanged(source, ~, figureHandle)
data = guidata(figureHandle);
if get(source, 'Value') == 1
    operationMode = double(data.info.operationModes.CSP);
    modeName = 'CSP';
else
    operationMode = double(data.info.operationModes.CST);
    modeName = 'CST';
end
try
    set(data.messageText, 'String', sprintf([ ...
        '%s selected. Use Apply/Start to commit; changing this menu does not switch drives.'], modeName));
    setTargetControlsEnabled(figureHandle);
catch updateError
    errordlg(updateError.message, 'Operation Mode Update Failed');
end
end

function commandModeChanged(source, ~, figureHandle)
data = guidata(figureHandle);
commandMode = get(source, 'Value');
modeNames = {'Joint Goal', 'Pose Goal + IK', 'Cartesian Trajectory'};
try
    % Selecting an editor never switches the active Controller path. Commit
    % command_mode together with its target only when Apply is clicked.
    if commandMode == 1
        message = ['Joint Goal selected. The selected chain q_goal ' ...
            'is sent through the joint trajectory generator.'];
    elseif commandMode == 2
        message = ['Edit [x y z qw qx qy qz] in the configured base frame; ' ...
            'click Apply Selected pose_goal to execute.'];
    else
        message = ['Cartesian Trajectory selected. The continuous ' ...
            'Cartesian sampler is reserved for the next phase.'];
    end
    set(data.messageText, 'String', sprintf('%s: %s', ...
        modeNames{commandMode}, message));
    setTargetControlsEnabled(figureHandle);
catch updateError
    errordlg(updateError.message, 'Command Mode Update Failed');
end
end

function chainSelectionChanged(source, ~, figureHandle)
data = guidata(figureHandle);
chainSelection = get(source, 'Value');
set(data.messageText, 'String', sprintf( ...
    ['Prepared chain: %s. Selection alone does not command motion; ' ...
     'click Apply to execute the selected target.'], ...
    data.info.chainNames{chainSelection}));
setTargetControlsEnabled(figureHandle);
end

function setTargetControlsEnabled(figureHandle)
data = guidata(figureHandle);
mode = get(data.commandModePopup,'Value');
cstMode = get(data.operationModePopup,'Value') == 2;
if cstMode
    set(data.commandModePopup,'Enable','off'); set(data.chainSelectionPopup,'Enable','off');
else
    set(data.commandModePopup,'Enable','on'); set(data.chainSelectionPopup,'Enable','on');
end
jointModeEnabled = get(data.operationModePopup, 'Value') == 1 && ...
    mode == 1 && ...
    ~data.lastSafetyFault;
poseModeEnabled = get(data.operationModePopup,'Value') == 1 && ...
    mode == 2 && ~data.lastSafetyFault;
visibility = {'off','on'};
for chainIndex = 1:numel(data.chainEdits)
    set(data.jointControls{chainIndex},'Visible',visibility{1+(mode==1 && ~cstMode)});
    set(data.poseControls{chainIndex},'Visible',visibility{1+(mode==2 && ~cstMode)});
    set(data.cstJointControls{chainIndex},'Visible',visibility{1+cstMode});
    set(data.poseEdits{chainIndex},'Enable',visibility{1+poseModeEnabled});
    if jointModeEnabled
        set(data.chainEdits{chainIndex}, 'Enable', 'on');
    else
        set(data.chainEdits{chainIndex}, 'Enable', 'off');
    end
end
if jointModeEnabled || poseModeEnabled
    buttonEnabled = 'on';
else
    buttonEnabled = 'off';
end
set(data.applyButton, 'Enable', buttonEnabled);
set(data.cstStatusText,'Visible',visibility{1+cstMode});
set(data.returnCspButton,'Visible',visibility{1+cstMode});
set(data.restButton,'Enable',visibility{1+jointModeEnabled});
if mode == 2
    set(data.applyButton,'String','Apply Selected pose_goal');
else
    set(data.applyButton,'String','Apply Selected q_goal');
end
if cstMode
    selected = selectedCstAxes(data);
    allowed = any(selected) && ~data.lastSafetyFault && data.info.cstReady && ...
        get(data.runModePopup,'Value') == 2;
    set(data.applyButton,'String','Start Selected CST','Enable',visibility{1+allowed});
    if ~data.info.cstReady
        message = 'Gravity model pending';
    elseif get(data.runModePopup,'Value') ~= 2
        message = 'CST requires Hardware';
    else
        message = sprintf('%d joint(s) selected',sum(selected));
    end
    set(data.cstStatusText,'String',message,'TooltipString',message);
end
if data.lastSafetyFault
    set(data.clearSafetyButton, 'Enable', 'on');
else
    set(data.clearSafetyButton, 'Enable', 'off');
end
end

function success = applyTargetsCallback(~, ~, figureHandle)
success = false;
data = guidata(figureHandle);
if data.lastSafetyFault
    errordlg('Clear the Safety fault before applying a target.', 'Safety Fault');
    return;
end
if get(data.operationModePopup,'Value') == 2
    success = applyCstSelection(figureHandle);
    return;
end
mode = get(data.commandModePopup,'Value');
if get(data.operationModePopup,'Value') ~= 1 || ~any(mode == [1 2])
    errordlg('Select CSP with Joint Goal or Pose Goal + IK.', ...
        'CSP Goal Mode Required');
    return;
end

qGoal = readVectorBlock( ...
    [data.applicationPath '/Joint Goal'], ...
    data.info.defaultQGoal, double(data.info.axisCount));
chainIndex = get(data.chainSelectionPopup, 'Value');
axisIndices = double(data.info.chainAxisIndices{chainIndex});
if mode == 1
    for jointIndex = 1:numel(axisIndices)
        textValue = get(data.chainEdits{chainIndex}(jointIndex), 'String');
        degreeValue = str2double(textValue);
        if ~isscalar(degreeValue) || ~isfinite(degreeValue)
            errordlg(sprintf('Invalid target for %s.', ...
                data.info.chainJointNames{chainIndex}{jointIndex}), ...
                'Invalid Joint Target');
            return;
        end
        qGoal(axisIndices(jointIndex)) = degreeValue * pi / 180;
    end
end

try
    if mode == 1
        set_param([data.applicationPath '/Joint Goal'], ...
            'Value', columnVectorExpression(qGoal));
        targetName = 'q_goal';
    else
        pose = zeros(7,1);
        for component = 1:7
            pose(component) = str2double(get( ...
                data.poseEdits{chainIndex}(component),'String'));
        end
        if any(~isfinite(pose)) || norm(pose(4:7)) < 1e-12
            error('ApplicationModule:InvalidPose', ...
                'Pose must contain seven finite values and a nonzero quaternion.');
        end
        pose(4:7) = pose(4:7) / norm(pose(4:7));
        poseGoal = readVectorBlock([data.applicationPath '/Pose Goal'], ...
            data.info.defaultPoseGoal, 7*double(data.info.chainCount));
        poseGoal((chainIndex-1)*7+(1:7)) = pose;
        % Optional desktop preflight uses CURRENT selected feedback, never
        % rest_j_pos or the previous q_goal. The deployed solver also uses
        % q_real. No desktop Robotics object enters the generated IK code.
        if get(data.runModePopup,'Value') == 1 && ...
                any(strcmp(get_param(data.modelName,'SimulationStatus'),{'running','paused'}))
            % Virtual Controller Inports have no RTO in R2018a. Read the
            % Simulation provider's existing state output, which is exactly
            % the selected q_real; no new signal/display block is required.
            runtime = get_param([data.modelName '/Simulation/Kinematic Feedback'], ...
                'RuntimeObject');
            if isempty(runtime) || isnumeric(runtime)
                error('ApplicationModule:FeedbackUnavailable', ...
                    'Current q_real is unavailable; wait for initialization.');
            end
            seed = double(runtime.OutputPort(1).Data(:));
            info = ControllerModule(data.modelName,'validate', ...
                evalin('base','RobotModel'),evalin('base','ProjectConfig'));
            IKSolver([poseGoal;seed;1;chainIndex], ...
                info.ikPathJointCount,info.ikPathData,info.ikJointLower, ...
                info.ikJointUpper,info.ikMaxIterations,info.ikDamping, ...
                info.ikPositionTolerance,info.ikOrientationTolerance, ...
                info.ikMaxJointStep);
            [~,ok,pe,re] = IKSolver([poseGoal;seed;2;chainIndex], ...
                info.ikPathJointCount,info.ikPathData,info.ikJointLower, ...
                info.ikJointUpper,info.ikMaxIterations,info.ikDamping, ...
                info.ikPositionTolerance,info.ikOrientationTolerance, ...
                info.ikMaxJointStep);
            if ~ok
                error('ApplicationModule:IKNotConverged', ...
                    ['IK found no solution within URDF limits and tolerances. ' ...
                     'Residual: %.6g m, %.6g rad. Target was not applied.'],pe,re);
            end
        end
        set_param([data.applicationPath '/Pose Goal'], ...
            'Value',columnVectorExpression(poseGoal));
        targetName = 'pose_goal';
    end
    set_param([data.applicationPath '/Chain Selection'], ...
        'Value', sprintf('uint32(%d)', chainIndex));
    set_param([data.applicationPath '/Command Mode'], ...
        'Value',sprintf('uint8(%d)',mode));
    set_param([data.applicationPath '/Operation Mode'],'Value','int8(8)');
    applySequence = readScalarBlock( ...
        [data.applicationPath '/Apply Sequence'], 0);
    applySequence = nextSequenceValue(applySequence);
    set_param([data.applicationPath '/Apply Sequence'], ...
        'Value', sprintf('uint32(%.0f)', applySequence));
    set(data.messageText, 'String', ...
        sprintf('%s %s applied at %s.', ...
        data.info.chainNames{chainIndex},targetName,datestr(now,'HH:MM:SS')));
    success = true;
catch updateError
    errordlg(updateError.message, 'Target Update Failed');
end
end

function mask = selectedCstAxes(data)
mask = false(double(data.info.axisCount),1);
for chain=1:numel(data.cstJointControls)
    for joint=1:numel(data.cstJointControls{chain})
        axis = double(data.info.chainAxisIndices{chain}(joint));
        mask(axis) = get(data.cstJointControls{chain}(joint),'Value') ~= 0;
    end
end
end

function success = applyCstSelection(figureHandle)
success=false; data=guidata(figureHandle);
mask=selectedCstAxes(data);
if ~data.info.cstReady || get(data.runModePopup,'Value') ~= 2 || ~any(mask)
    set(data.messageText,'String', ...
        'CST blocked: select joints, Hardware, and a verified gravity model.');
    return;
end
set_param([data.applicationPath '/CST Selection'],'Value', ...
    ['logical(' columnVectorExpression(mask) ')']);
set_param([data.applicationPath '/Operation Mode'],'Value','int8(10)');
sequence=nextSequenceValue(readScalarBlock([data.applicationPath '/Apply Sequence'],0));
set_param([data.applicationPath '/Apply Sequence'],'Value',sprintf('uint32(%.0f)',sequence));
set(data.messageText,'String',sprintf('CST requested for %d joint(s).',sum(mask)));
success=true;
end

function returnCspCallback(figureHandle)
data=guidata(figureHandle);
set_param([data.applicationPath '/Operation Mode'],'Value','int8(8)');
set_param([data.applicationPath '/CST Selection'],'Value', ...
    sprintf('false(%d,1)',data.info.axisCount));
% No Apply: Controller returns to CSP and holds; no old target is resumed.
set(data.messageText,'String','Return to CSP requested; Apply a new goal to move again.');
end

function clearSafetyCallback(~, ~, figureHandle)
data = guidata(figureHandle);
if ~data.lastSafetyFault
    set(data.messageText, 'String', 'No latched Safety fault to clear.');
    return;
end
try
    clearSequence = readScalarBlock( ...
        [data.applicationPath '/Clear Sequence'], 0);
    clearSequence = nextSequenceValue(clearSequence);
    set_param([data.applicationPath '/Clear Sequence'], ...
        'Value', sprintf('uint32(%.0f)', clearSequence));
    set(data.messageText, 'String', ...
        ['Clear requested. It succeeds only after the measured velocity ' ...
         'is within the configured limit; click Apply again to re-enable.']);
catch clearError
    errordlg(clearError.message, 'Safety Clear Failed');
end
end

function value = nextSequenceValue(value)
maximumPlusOne = double(intmax('uint32')) + 1;
value = mod(floor(double(value)) + 1, maximumPlusOne);
end

function loadRestPositionsCallback(~, ~, figureHandle)
data = guidata(figureHandle);
try
    data.info = currentPanelConfiguration(data.info);
catch configError
    errordlg(configError.message, 'Application Configuration');
    return;
end
guidata(figureHandle, data);
restCommand = double(data.info.defaultQGoal(:));
chainIndex = get(data.chainSelectionPopup, 'Value');
axisIndices = double(data.info.chainAxisIndices{chainIndex});
targetDegrees = restCommand(axisIndices) * 180 / pi;
for jointIndex = 1:numel(axisIndices)
    set(data.chainEdits{chainIndex}(jointIndex), ...
        'String', sprintf('%.6g', targetDegrees(jointIndex)));
end
set(data.messageText, 'String', sprintf( ...
    ['%s rest positions loaded into the editors. ' ...
     'Click Apply Selected q_goal to execute them.'], ...
    data.info.chainNames{chainIndex}));
end

function info = currentPanelConfiguration(previousInfo)
% Refresh data only. Never regenerate blocks or reset pending user targets.
info = validateApplicationConfiguration(evalin('base', 'RobotModel'), ...
    evalin('base', 'ProjectConfig'));
if ~isequal(info.axisJointNames, previousInfo.axisJointNames) || ...
        ~isequal(info.chainNames, previousInfo.chainNames) || ...
        ~isequal(info.chainJointNames, previousInfo.chainJointNames) || ...
        ~isequal(info.masterNames, previousInfo.masterNames)
    error('ApplicationModule:ConfigurationStructureChanged', ...
        ['Robot axes, chains or masters changed. Explicitly regenerate ' ...
         'the model structure before reopening the panel.']);
end
end

function startSimulationCallback(~, ~, figureHandle)
if ~ishandle(figureHandle)
    return;
end
data = guidata(figureHandle);
if isempty(data) || ~bdIsLoaded(data.modelName)
    errordlg('The Simulink model is not loaded.', ...
        'Simulation Start Failed');
    return;
end
if data.simulationStartInProgress
    return;
end
if get(data.runModePopup, 'Value') ~= 1
    errordlg(['Select Simulation in Execution Environment before ' ...
        'starting the model.'], 'Simulation Mode Required');
    return;
end

data.simulationStartInProgress = true;
guidata(figureHandle, data);
set(data.startSimulationButton, 'Enable', 'off');
startCleanup = onCleanup(@() finishSimulationStart(figureHandle)); %#ok<NASGU>

try
    % Inspect state before changing data or resetting the visualizer.
    simulationStatus = get_param(data.modelName, 'SimulationStatus');
    if strcmp(simulationStatus, 'running')
        set(data.messageText, 'String', ...
            'Simulation is already running.');
        return;
    end
    if strcmp(simulationStatus, 'paused')
        set_param(data.modelName, 'SimulationCommand', 'continue');
        set(data.messageText, 'String', ...
            'Simulation continued. Robot Simulation is updating.');
        return;
    end
    if ~strcmp(simulationStatus, 'stopped')
        set(data.messageText, 'String', ...
            'Simulation is busy. No additional start was requested.');
        return;
    end

    publishRunMode(0);
    set_param([data.applicationPath '/Run Mode'], 'Value', 'uint8(0)');
    holdPosition = zeros(double(data.info.axisCount), 1);
    set_param([data.applicationPath '/Joint Goal'], ...
        'Value', columnVectorExpression(holdPosition));
    set_param(data.modelName, 'StopTime', 'inf');
    set_param(data.modelName, 'EnablePacing', 'on');
    set_param(data.modelName, 'PacingRate', '1');
    SimulationModule('reset_visualizer');
    % Start performs its own update; do not compile a second time beforehand.
    set_param(data.modelName, 'SimulationCommand', 'start');
    set(data.messageText, 'String', ...
        ['Simulation started at 1x wall-clock pace and is holding its ' ...
         'initial position. It will run until you stop it; use Apply ' ...
         'Selected q_goal to command motion.']);
catch simulationError
    errordlg(simulationError.message, 'Simulation Start Failed');
    set(data.messageText, 'String', 'Simulation failed to start.');
end
end

function finishSimulationStart(figureHandle)
if ~ishandle(figureHandle)
    return;
end
% Re-read current panel data so timer/status changes are not overwritten.
data = guidata(figureHandle);
if isempty(data)
    return;
end
data.simulationStartInProgress = false;
guidata(figureHandle, data);
if ishandle(data.startSimulationButton)
    set(data.startSimulationButton, 'Enable', 'on');
end
end

function refreshStatusCallback(~, ~, figureHandle)
if ~ishandle(figureHandle)
    return;
end
data = guidata(figureHandle);
if isempty(data)
    return;
end
masterCount = double(data.info.masterCount);
masterState = zeros(masterCount, 1);
masterOp = false(masterCount, 1);
safetyFault = false;

hardwareSelected = get(data.runModePopup, 'Value') == 2;
modelActive = false;
if bdIsLoaded(data.modelName)
    try
        simulationStatus = get_param(data.modelName, 'SimulationStatus');
        modelActive = strcmp(simulationStatus, 'running') || ...
            strcmp(simulationStatus, 'paused');
        if modelActive && hardwareSelected
            runtimeObject = get_param( ...
                [data.applicationPath '/Master Status Decoder'], ...
                'RuntimeObject');
            if ~isempty(runtimeObject)
                stateData = runtimeObject.OutputPort(1).Data;
                opData = runtimeObject.OutputPort(2).Data;
                if numel(stateData) == masterCount
                    masterState = double(stateData(:));
                end
                if numel(opData) == masterCount
                    masterOp = logical(opData(:));
                end
            end
        end
        if modelActive
            safetyFault = ~logical(readRuntimeDisplayScalar( ...
                [data.applicationPath '/Safety Permission Display'], 0));
        end
    catch
        masterState(:) = 0;
        masterOp(:) = false;
        safetyFault = false;
    end
end

for masterIndex = 1:masterCount
    if ishandle(data.masterStateText(masterIndex))
        set(data.masterStateText(masterIndex), ...
            'String', sprintf('State: %d', masterState(masterIndex)));
    end
    if ishandle(data.masterOpText(masterIndex))
        if masterOp(masterIndex) && masterState(masterIndex) == 8
            set(data.masterOpText(masterIndex), ...
                'String', 'OP', 'ForegroundColor', [0 0.55 0]);
        else
            set(data.masterOpText(masterIndex), ...
                'String', 'NOT OP', 'ForegroundColor', [0.75 0 0]);
        end
    end
end

if safetyFault
    set(data.safetyStatusText, 'String', 'FAULT', ...
        'ForegroundColor', [0.75 0 0]);
    set(data.safetyDetailText, 'String', 'controller_enable: 0');
else
    set(data.safetyStatusText, 'String', 'READY', ...
        'ForegroundColor', [0 0.55 0]);
    set(data.safetyDetailText, 'String', 'controller_enable: 1');
end

faultChanged = safetyFault ~= data.lastSafetyFault;
if faultChanged
    if safetyFault
        set(data.messageText, 'String', ...
            ['Safety fault latched. Controller disabled and CSP position ' ...
             'hold requested.']);
    elseif data.lastSafetyFault
        set(data.messageText, 'String', ...
            'Safety fault cleared. Click Apply again to re-enable motion.');
    end
end
data.lastSafetyFault = safetyFault;
guidata(figureHandle, data);
setTargetControlsEnabled(figureHandle);
refreshRecorderControls(figureHandle);
end

function recorderCallback(action, figureHandle)
data = guidata(figureHandle);
if data.recordingBusy
    return;
end
if strcmp(action, 'start') && get(data.runModePopup, 'Value') ~= 2
    errordlg('DataRecorder records real hardware only. Select Hardware first.', ...
        'Data Recorder', 'modal');
    return;
end
if strcmp(action, 'start')
    categoryIndex = get(data.recordCategoryPopup, 'Value') - 1;
    if categoryIndex < 1 || categoryIndex > numel(data.recordCategories)
        errordlg('Choose Dynamic, Static, or Friction before recording.', ...
            'Data Recorder', 'modal');
        return;
    end
    category = data.recordCategories{categoryIndex};
end
data.recordingBusy = true;
guidata(figureHandle, data);
cleanup = onCleanup(@() finishRecorderAction(figureHandle)); %#ok<NASGU>
refreshRecorderControls(figureHandle);
try
    if strcmp(action, 'start')
        state = DataRecorderModule(action, data.modelName, category);
    else
        state = DataRecorderModule(action, data.modelName);
    end
    set(data.recordStatusText, 'String', state.message, ...
        'TooltipString', state.message);
catch recorderError
    errordlg(recorderError.message, 'Data Recorder', 'modal');
end
end

function finishRecorderAction(figureHandle)
if ~ishandle(figureHandle)
    return;
end
data = guidata(figureHandle);
data.recordingBusy = false;
guidata(figureHandle, data);
refreshRecorderControls(figureHandle);
end

function refreshRecorderControls(figureHandle)
data = guidata(figureHandle);
state = DataRecorderModule('status', data.modelName);
hardware = get(data.runModePopup, 'Value') == 2;
busy = data.recordingBusy;
% The running session owns its category, including after the panel reopens.
if strcmp(state.phase, 'recording') && isstruct(state.info) && ...
        isfield(state.info, 'recorder') && isfield(state.info.recorder, 'category')
    categoryIndex = find(strcmp(data.recordCategories, ...
        state.info.recorder.category), 1);
    if ~isempty(categoryIndex)
        set(data.recordCategoryPopup, 'Value', categoryIndex + 1);
    end
end
categorySelected = get(data.recordCategoryPopup, 'Value') > 1;
startAllowed = hardware && categorySelected && ~busy && ...
    any(strcmp(state.phase, {'idle', 'saved'}));
stopAllowed = ~busy && strcmp(state.phase, 'recording');
saveAllowed = ~busy && strcmp(state.phase, 'pending');
options = {'off', 'on'};
set(data.recordStartButton, 'Enable', options{1+startAllowed});
set(data.recordStopButton, 'Enable', options{1+stopAllowed});
set(data.recordSaveButton, 'Enable', options{1+saveAllowed});
categoryAllowed = ~busy && ~strcmp(state.phase, 'recording');
set(data.recordCategoryPopup, 'Enable', options{1+categoryAllowed});
set(data.recordStatusText, 'String', state.message, ...
    'TooltipString', state.message);
end

function value = readRuntimeDisplayScalar(blockPath, fallback)
value = fallback;
runtimeObject = get_param(blockPath, 'RuntimeObject');
if isempty(runtimeObject) || isempty(runtimeObject.InputPort)
    return;
end
candidate = runtimeObject.InputPort(1).Data;
if isscalar(candidate) && isfinite(double(candidate))
    value = double(candidate);
end
end

function closePanelCallback(figureHandle, ~)
if ~ishandle(figureHandle)
    return;
end
data = guidata(figureHandle);
if isstruct(data) && isfield(data, 'timer') && ~isempty(data.timer)
    try
        stop(data.timer);
    catch
    end
    try
        delete(data.timer);
    catch
    end
end
delete(figureHandle);
end

function closeApplicationPanel(modelName)
figures = findall(0, 'Type', 'figure', 'Tag', panelTag(modelName));
for figureIndex = 1:numel(figures)
    closePanelCallback(figures(figureIndex), []);
end
end

function tag = panelTag(modelName)
tag = ['RobotApplicationPanel_' ...
    regexprep(modelName, '[^A-Za-z0-9_]', '_')];
end

function tf = isGeneratedApplication(metadata)
tf = isstruct(metadata) && isfield(metadata, 'GeneratedBy') && ...
    strcmp(metadata.GeneratedBy, 'ApplicationModule');
end

function tf = applicationIsCurrent(metadata, ApplicationInfo, ...
        ProjectConfig, generatorVersion)
tf = isGeneratedApplication(metadata) && ...
    isfield(metadata, 'GeneratorVersion') && ...
    metadata.GeneratorVersion == generatorVersion && ...
    isfield(metadata, 'SourceURDF') && ...
    strcmp(metadata.SourceURDF, ApplicationInfo.sourceURDF) && ...
    isfield(metadata, 'AxisJointNames') && ...
    isequal(metadata.AxisJointNames, ApplicationInfo.axisJointNames) && ...
    isfield(metadata, 'MasterNames') && ...
    isequal(metadata.MasterNames, ApplicationInfo.masterNames) && ...
    isfield(metadata, 'ChainNames') && ...
    isequal(metadata.ChainNames, ApplicationInfo.chainNames) && ...
    isfield(metadata, 'SystemConfigSignature') && ...
    strcmp(metadata.SystemConfigSignature, ProjectConfig.signature);
end

function tf = applicationStructureMatches(metadata, ApplicationInfo)
tf = isGeneratedApplication(metadata) && ...
    isfield(metadata, 'SourceURDF') && ...
    strcmp(metadata.SourceURDF, ApplicationInfo.sourceURDF) && ...
    isfield(metadata, 'AxisJointNames') && ...
    isequal(metadata.AxisJointNames, ApplicationInfo.axisJointNames) && ...
    isfield(metadata, 'MasterNames') && ...
    isequal(metadata.MasterNames, ApplicationInfo.masterNames) && ...
    isfield(metadata, 'ChainNames') && ...
    isequal(metadata.ChainNames, ApplicationInfo.chainNames);
end

function publishRunMode(runMode)
runMode = double(runMode);
if ~isscalar(runMode) || ~isfinite(runMode) || ...
        ~any(runMode == [0 1])
    error('ApplicationModule:RunMode', ...
        'run_mode must be 0 (Simulation) or 1 (Hardware).');
end
assignin('base', 'RUN_MODE', uint8(runMode));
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
        blocks{blockIndex}(prefixLength:end); %#ok<AGROW>
    layout.Positions{end+1} = ...
        get_param(blocks{blockIndex}, 'Position'); %#ok<AGROW>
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

function text = columnVectorExpression(values)
values = double(values(:));
if isempty(values)
    text = 'zeros(0,1)';
    return;
end
parts = cell(numel(values), 1);
for valueIndex = 1:numel(values)
    parts{valueIndex} = sprintf('%.17g', values(valueIndex));
end
text = ['[' strjoin(parts, ';') ']'];
end

function requireFields(value, fieldNames, context)
if ~isstruct(value) || numel(value) ~= 1
    error('ApplicationModule:ExpectedStruct', ...
        '%s must be one structure.', context);
end
for fieldIndex = 1:numel(fieldNames)
    if ~isfield(value, fieldNames{fieldIndex})
        error('ApplicationModule:MissingField', ...
            '%s is missing "%s".', context, fieldNames{fieldIndex});
    end
end
end
