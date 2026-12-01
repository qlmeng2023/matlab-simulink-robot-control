function varargout = SafetyModule(modelName, action, RobotModel, ProjectConfig)
%SAFETYMODULE Observe robot feedback and report one safety permission flag.
% Inputs: q_real, dq_real, ddq_real, tau_real, clear_sequence.
% Output: controller_enable (1=safe, 0=latched unsafe condition).
% The existing Variant feedback continues directly to Controller. Safety
% observes a parallel branch and never forwards or changes robot feedback.

if nargin < 1 || isempty(modelName)
    error('SafetyModule:ModelRequired', 'Pass the loaded root model name.');
end
if nargin < 2 || isempty(action)
    action = 'apply';
end
if nargin < 3 || isempty(RobotModel)
    RobotModel = evalin('base', 'RobotModel');
end
if nargin < 4 || isempty(ProjectConfig)
    ProjectConfig = evalin('base', 'ProjectConfig');
end
SafetyInfo = validateSafetyConfiguration(RobotModel, ProjectConfig);
if strcmpi(char(action), 'apply')
    synchronizeSafety(char(modelName), SafetyInfo, ProjectConfig);
elseif ~any(strcmpi(char(action), {'load', 'validate'}))
    error('SafetyModule:UnknownAction', 'Use "validate" or "apply".');
end
assignin('base', 'SafetyInfo', SafetyInfo);
if nargout > 0
    varargout{1} = SafetyInfo;
end
end

function info = validateSafetyConfiguration(RobotModel, ProjectConfig)
names = {ProjectConfig.HardwareConfig.axes.joint_name};
config = ProjectConfig.SafetyConfig;
limits = double(config.velocity_limit_rad_s(:));
if ~isequal(names, config.axis_joint_names) || numel(limits) ~= numel(names)
    error('SafetyModule:AxisOrder', 'Safety limits must match all hardware axes.');
end
if any(~isfinite(limits)) || any(limits <= 0)
    error('SafetyModule:VelocityLimit', 'Safety limits must be finite and positive.');
end
info = struct('schemaVersion', uint32(2), ...
    'sourceURDF', char(RobotModel.sourceURDF), ...
    'axisCount', uint32(numel(names)), 'axisJointNames', {names}, ...
    'velocityLimit', limits, 'systemConfigSignature', ProjectConfig.signature);
end

function synchronizeSafety(modelName, info, ProjectConfig)
if ~bdIsLoaded(modelName)
    error('SafetyModule:ModelNotLoaded', 'Load the model before applying Safety.');
end
path = [modelName '/Safety'];
axisCount = double(info.axisCount);
if getSimulinkBlockHandle(path) == -1
    add_block('built-in/Subsystem', path, 'Position', [560 360 860 650]);
    buildSafety(path, axisCount);
else
    metadata = get_param(path, 'UserData');
    if ~isstruct(metadata) || ~isfield(metadata, 'GeneratedBy') || ...
            ~strcmp(metadata.GeneratedBy, 'SafetyModule')
        error('SafetyModule:ExistingSafety', ...
            'A non-generated Safety block exists and was not modified.');
    end
    if ~isfield(metadata, 'GeneratorVersion') || metadata.GeneratorVersion ~= uint32(2)
        error('SafetyModule:UnexpectedVersion', ...
            'The Safety block does not use the agreed five-input/one-output interface.');
    end
end
% Refresh numeric dimensions/parameters in place for any configured axis count.
feedbackNames = {'q_real', 'dq_real', 'ddq_real', 'tau_real'};
for k = 1:4
    set_param([path '/' feedbackNames{k}], 'PortDimensions', num2str(axisCount));
end
set_param([path '/VelocityLimit/dq_real'], 'PortDimensions', num2str(axisCount));
set_param([path '/VelocityLimit/velocity_limit'], 'PortDimensions', num2str(axisCount));
set_param([path '/Safety Velocity Limit'], 'Value', 'SafetyConfig.velocity_limit_rad_s');
set_param(path, 'Description', ...
    'Observe feedback; latch velocity faults; output controller_enable only.');
metadata = struct('GeneratedBy', 'SafetyModule', 'GeneratorVersion', uint32(2), ...
    'SystemConfigSignature', ProjectConfig.signature, 'SafetyInfo', info);
set_param(path, 'UserData', metadata, 'UserDataPersistent', 'on');
connectSafetyTopology(modelName);
fprintf('Safety: %d monitored axes; one controller_enable output.\n', axisCount);
end

function buildSafety(path, axisCount)
set_param(path, 'BackgroundColor', 'lightBlue', 'FontWeight', 'bold');
names = {'q_real', 'dq_real', 'ddq_real', 'tau_real', 'clear_sequence'};
for k = 1:5
    width = axisCount;
    if k == 5, width = 1; end
    y = 35 + (k-1)*60;
    add_block('simulink/Sources/In1', [path '/' names{k}], ...
        'Port', num2str(k), 'PortDimensions', num2str(width), ...
        'Position', [25 y 55 y+20]);
end
add_block('simulink/Sources/Constant', [path '/Safety Velocity Limit'], ...
    'Value', 'SafetyConfig.velocity_limit_rad_s', ...
    'OutDataTypeStr', 'double', 'Position', [100 340 255 370]);
velocityPath = [path '/VelocityLimit'];
add_block('built-in/Subsystem', velocityPath, 'Position', [300 75 500 175]);
add_block('simulink/Sources/In1', [velocityPath '/dq_real'], ...
    'Port', '1', 'Position', [25 35 55 55]);
add_block('simulink/Sources/In1', [velocityPath '/velocity_limit'], ...
    'Port', '2', 'Position', [25 95 55 115]);
add_block('simulink/User-Defined Functions/MATLAB Function', ...
    [velocityPath '/Check Velocity'], 'Position', [150 30 340 125]);
setChartScript([velocityPath '/Check Velocity'], sprintf([ ...
    'function fault_active = CheckVelocity(dq_real,velocity_limit)\n' ...
    '%%#codegen\n' ...
    'fault_active = VelocityLimitStep(dq_real,velocity_limit);\nend\n']));
add_block('simulink/Sinks/Out1', [velocityPath '/fault_active'], ...
    'Port', '1', 'Position', [420 60 450 80]);
add_line(velocityPath, 'dq_real/1', 'Check Velocity/1');
add_line(velocityPath, 'velocity_limit/1', 'Check Velocity/2');
add_line(velocityPath, 'Check Velocity/1', 'fault_active/1');

add_block('simulink/User-Defined Functions/MATLAB Function', ...
    [path '/Fault Latch'], 'Position', [560 195 760 290]);
setChartScript([path '/Fault Latch'], sprintf([ ...
    'function controller_enable = LatchSafety(fault_active,clear_sequence)\n' ...
    '%%#codegen\n' ...
    'controller_enable = SafetySupervisorStep(fault_active,clear_sequence);\nend\n']));
add_block('simulink/Sinks/Out1', [path '/controller_enable'], ...
    'Port', '1', 'Position', [840 225 870 245]);
add_line(path, 'dq_real/1', 'VelocityLimit/1');
add_line(path, 'Safety Velocity Limit/1', 'VelocityLimit/2');
add_line(path, 'VelocityLimit/1', 'Fault Latch/1');
add_line(path, 'clear_sequence/1', 'Fault Latch/2');
add_line(path, 'Fault Latch/1', 'controller_enable/1');
% Future detectors can consume these observations without adding top-level ports.
for k = [1 3 4]
    y = 35 + (k-1)*60;
    add_block('simulink/Sinks/Terminator', [path '/Reserved ' names{k}], ...
        'Position', [165 y 185 y+20]);
    add_line(path, [names{k} '/1'], ['Reserved ' names{k} '/1']);
end
end

function setChartScript(path, script)
root = sfroot;
chart = root.find('-isa', 'Stateflow.EMChart', 'Path', path);
if numel(chart) ~= 1
    error('SafetyModule:Chart', 'Cannot locate MATLAB Function: %s.', path);
end
chart.Script = script;
end

function connectSafetyTopology(modelName)
app = get_param([modelName '/Application'], 'PortHandles');
controller = get_param([modelName '/Controller'], 'PortHandles');
safety = get_param([modelName '/Safety'], 'PortHandles');
names = {'q_real', 'dq_real', 'ddq_real', 'tau_real'};
for k = 1:4
    variant = get_param([modelName '/Variant ' names{k}], 'PortHandles');
    connectIfMissing(modelName, variant.Outport(1), safety.Inport(k), names{k});
    % The direct feedback path remains owned by InterfaceModule.
end
connectIfMissing(modelName, app.Outport(8), safety.Inport(5), 'clear_sequence');
connectIfMissing(modelName, safety.Outport(1), controller.Inport(11), 'controller_enable');
connectIfMissing(modelName, safety.Outport(1), app.Inport(2), 'controller_enable');
end

function connectIfMissing(parent, source, destination, signalName)
incoming = get_param(destination, 'Line');
if incoming ~= -1
    if get_param(incoming, 'SrcPortHandle') == source, return; end
    error('SafetyModule:OccupiedPort', ...
        'Safety connection destination already has a different source.');
end
line = add_line(parent, source, destination);
if isempty(get_param(line, 'Name'))
    set_param(line, 'Name', signalName);
end
end

function text = vectorExpression(values)
parts = arrayfun(@(x) sprintf('%.17g', x), double(values(:)), 'UniformOutput', false);
text = ['[' strjoin(parts, ';') ']'];
end
