function ProjectConfig = SystemConfig(RobotModel, modelName, action, configFile)
%SYSTEMCONFIG Load, validate, and optionally apply the modular robot setup.
%
%   ProjectConfig = SystemConfig(RobotModel)
%   ProjectConfig = SystemConfig(RobotModel, modelName, 'apply')
%   ProjectConfig = SystemConfig(..., configFile)
%
% The JSON root contains RobotModelConfig, RealTimeTargetConfig, the system
% base sample time Ts, IKConfig, ControllerConfig, derived SafetyConfig,
% and HardwareConfig.
% IKConfig.chains and HardwareConfig.axes are variable-length arrays. No arm
% count, joint count, joint name, trajectory-planner count, or master count
% is assumed.
%
% 'load'  : read, normalize, validate, and publish the configuration.
% 'apply' : additionally synchronize the Hardware Init subsystem in modelName.

moduleFolder = fileparts(mfilename('fullpath'));
projectRoot = fileparts(fileparts(moduleFolder));

if nargin < 1 || isempty(RobotModel)
    if evalin('base', 'exist(''RobotModel'', ''var'')')
        RobotModel = evalin('base', 'RobotModel');
    else
        error('SystemConfig:RobotModelRequired', ...
            'Run initializeProject first or pass RobotModel explicitly.');
    end
end
if nargin < 2
    modelName = '';
end
if nargin < 3 || isempty(action)
    action = 'load';
end
if nargin < 4 || isempty(configFile)
    configFile = fullfile(moduleFolder, 'system_config.json');
elseif ~isAbsolutePath(configFile)
    configFile = fullfile(projectRoot, char(configFile));
end

configFile = canonicalPath(char(configFile));
if ~isfile(configFile)
    error('SystemConfig:ConfigNotFound', ...
        'System configuration file does not exist: %s', configFile);
end

rawText = fileread(configFile);
try
    rawConfig = jsondecode(rawText);
catch jsonError
    error('SystemConfig:InvalidJson', ...
        'Cannot parse JSON file "%s".\nReason: %s', ...
        configFile, jsonError.message);
end

ProjectConfig = normalizeAndValidate(rawConfig, RobotModel, ...
    projectRoot, configFile, rawText);
publishConfig(ProjectConfig);

switch lower(char(action))
    case {'load', 'validate'}
        % Validation and publication are complete.
    case 'refresh_values'
        if isempty(modelName) || ~bdIsLoaded(modelName)
            error('SystemConfig:ModelRequired','Load the model before refreshing numeric parameters.');
        end
        refreshModelParameters(char(modelName), ...
            [char(modelName) '/Initialization/Hardware Init'],ProjectConfig);
    case 'apply'
        if isempty(modelName)
            error('SystemConfig:ModelRequired', ...
                'A loaded Simulink model name is required for action "apply".');
        end
        synchronizeModel(char(modelName), ProjectConfig);
    otherwise
        error('SystemConfig:UnknownAction', ...
            'Unknown action "%s". Use "load" or "apply".', char(action));
end

fprintf(['SystemConfig loaded: %d kinematic chain(s), %d EtherCAT ' ...
    'master(s), %d hardware axis/axes. Controller planner: %s.\n'], ...
    numel(ProjectConfig.IKConfig.chains), ...
    numel(ProjectConfig.HardwareConfig.masters), ...
    numel(ProjectConfig.HardwareConfig.axes), ...
    ProjectConfig.ControllerConfig.trajectory_files.joint);
if ~isempty(ProjectConfig.validation.warnings)
    for warningIndex = 1:numel(ProjectConfig.validation.warnings)
        fprintf('SystemConfig notice: %s\n', ...
            ProjectConfig.validation.warnings{warningIndex});
    end
end
end

function ProjectConfig = normalizeAndValidate(raw, RobotModel, ...
        projectRoot, configFile, rawText)
requireFields(raw, {'RobotModelConfig', 'RealTimeTargetConfig', 'Ts', ...
    'IKConfig', 'ControllerConfig', 'HardwareConfig', ...
    'DataRecorderConfig'}, 'root');

ProjectConfig = struct();
ProjectConfig.schemaVersion = getOptionalScalar(raw, 'schema_version', 1);
ProjectConfig.projectRoot = projectRoot;
ProjectConfig.configFile = configFile;
ProjectConfig.RobotModelConfig = validateRobotModelConfig( ...
    raw.RobotModelConfig, RobotModel, projectRoot);
ProjectConfig.RealTimeTargetConfig = validateRealTimeTargetConfig( ...
    raw.RealTimeTargetConfig);
ProjectConfig.Ts = requirePositiveScalar(raw.Ts, 'Ts');
ProjectConfig.IKConfig = validateIkConfig(raw.IKConfig, RobotModel);
[ProjectConfig.HardwareConfig, hardwareWarnings] = ...
    validateHardwareConfig(raw.HardwareConfig, RobotModel, projectRoot);
ProjectConfig.ControllerConfig = ...
    validateControllerConfig(raw.ControllerConfig, ...
        ProjectConfig.IKConfig, ProjectConfig.HardwareConfig, projectRoot);
[ProjectConfig.ControllerConfig, ProjectConfig.DynamicsParameters] = ...
    validateCstConfig(ProjectConfig.ControllerConfig, ProjectConfig);
ProjectConfig.SafetyConfig = validateSafetyConfig( ...
    ProjectConfig.IKConfig, ProjectConfig.HardwareConfig);
validateSampleTimes(ProjectConfig.Ts, ProjectConfig.HardwareConfig);
ProjectConfig.DataRecorderConfig = validateDataRecorderConfig( ...
    raw.DataRecorderConfig, ProjectConfig);

ProjectConfig.validation = struct();
ProjectConfig.validation.isValid = true;
ProjectConfig.validation.warnings = hardwareWarnings;
ProjectConfig.validation.chainCount = ...
    uint32(numel(ProjectConfig.IKConfig.chains));
ProjectConfig.validation.masterCount = ...
    uint32(numel(ProjectConfig.HardwareConfig.masters));
ProjectConfig.validation.axisCount = ...
    uint32(numel(ProjectConfig.HardwareConfig.axes));
ProjectConfig.signature = makeSignature(rawText, ...
    ProjectConfig.HardwareConfig.masters, RobotModel);
end

function config = validateDataRecorderConfig(config, ProjectConfig)
requireFields(config, {'output_directory', 'scope_number', ...
    'buffer_samples', 'decimation', 'write_size_bytes'}, ...
    'DataRecorderConfig');
folder = requireText(config.output_directory, ...
    'DataRecorderConfig.output_directory');
if isAbsolutePath(folder)
    error('SystemConfig:RecorderRelativePath', ...
        'DataRecorderConfig.output_directory must be project-relative.');
end
root = canonicalPath(ProjectConfig.projectRoot);
destination = canonicalPath(fullfile(root, normalizeSeparators(folder)));
prefix = [root filesep];
if ~strncmpi(destination, prefix, numel(prefix))
    error('SystemConfig:RecorderOutsideProject', ...
        'DataRecorderConfig.output_directory must stay inside the project.');
end
config.output_directory = normalizeSeparators(folder);
config.scope_number = requirePositiveInteger(config.scope_number, ...
    'DataRecorderConfig.scope_number');
if config.scope_number > 20
    error('SystemConfig:RecorderScopeNumber', ...
        'DataRecorderConfig.scope_number must be between 1 and 20.');
end
config.buffer_samples = requirePositiveInteger(config.buffer_samples, ...
    'DataRecorderConfig.buffer_samples');
config.decimation = requirePositiveInteger(config.decimation, ...
    'DataRecorderConfig.decimation');
config.write_size_bytes = requirePositiveInteger(config.write_size_bytes, ...
    'DataRecorderConfig.write_size_bytes');
if mod(config.write_size_bytes, 512) ~= 0
    error('SystemConfig:RecorderWriteSize', ...
        'DataRecorderConfig.write_size_bytes must be a multiple of 512.');
end
channelCount = 6*numel(ProjectConfig.HardwareConfig.axes) + 2;
if config.buffer_samples * channelCount * 8 < config.write_size_bytes
    error('SystemConfig:RecorderBufferTooSmall', ...
        'Recorder memory buffer must hold at least one write_size_bytes block.');
end
config.sample_time = ProjectConfig.Ts;
config.record_period = ProjectConfig.Ts * config.decimation;
% Embed a 48-bit exact-in-double token in every target sample. Besides
% checking the deployed axis mapping, this distinguishes valid all-zero
% robot states from zero padding at the end of an interrupted File Scope.
schema = struct('version', 2, 'Ts', ProjectConfig.Ts, ...
    'axes', ProjectConfig.HardwareConfig.axes);
digest = java.security.MessageDigest.getInstance('SHA-256');
digest.update(unicode2native(jsonencode(schema), 'UTF-8'));
bytes = typecast(digest.digest(), 'uint8');
config.schema_token = hex2dec(reshape(dec2hex(bytes(1:6), 2).', 1, []));
if config.schema_token == 0
    config.schema_token = 1;
end
end

function RealTimeTargetConfig = validateRealTimeTargetConfig( ...
        RealTimeTargetConfig)
requireFields(RealTimeTargetConfig, ...
    {'target_ip', 'connection_type'}, ...
    'RealTimeTargetConfig');

targetIp = requireTextOrEmpty(RealTimeTargetConfig.target_ip, ...
    'RealTimeTargetConfig.target_ip');
connectionType = lower(requireText( ...
    RealTimeTargetConfig.connection_type, ...
    'RealTimeTargetConfig.connection_type'));
if ~strcmp(connectionType, 'ethernet')
    error('SystemConfig:RealTimeConnectionType', ...
        ['RealTimeTargetConfig.connection_type must be "ethernet" ' ...
         'for the R2018a Simulink Real-Time target connection.']);
end
if ~isempty(targetIp)
    ipParts = regexp(targetIp, '\.', 'split');
    validIp = numel(ipParts) == 4;
    if validIp
        for partIndex = 1:4
            partText = ipParts{partIndex};
            partValue = str2double(partText);
            if isempty(regexp(partText, '^\d{1,3}$', 'once')) || ...
                    ~isfinite(partValue) || partValue < 0 || ...
                    partValue > 255 || fix(partValue) ~= partValue
                validIp = false;
                break;
            end
        end
    end
    if ~validIp
        error('SystemConfig:RealTimeTargetIp', ...
            ['RealTimeTargetConfig.target_ip must be empty or a valid ' ...
             'IPv4 address such as "192.168.1.20".']);
    end
end

RealTimeTargetConfig.target_ip = targetIp;
RealTimeTargetConfig.connection_type = connectionType;
end

function RobotModelConfig = validateRobotModelConfig( ...
        RobotModelConfig, RobotModel, projectRoot)
requireFields(RobotModelConfig, {'description_folder'}, ...
    'RobotModelConfig');
relativeFolder = requireText(RobotModelConfig.description_folder, ...
    'RobotModelConfig.description_folder');
if isAbsolutePath(relativeFolder)
    error('SystemConfig:RobotDescriptionMustBeRelative', ...
        ['RobotModelConfig.description_folder must be relative to ' ...
         'Initialization/ModelInit.']);
end

modelInitFolder = fullfile(projectRoot, 'Initialization', 'ModelInit');
descriptionRoot = canonicalPath(fullfile(modelInitFolder, ...
    'RobotDescription'));
configuredFolder = canonicalPath(fullfile(modelInitFolder, ...
    relativeFolder));
rootPrefix = [lower(descriptionRoot) filesep];
if ~strcmpi(configuredFolder, descriptionRoot) && ...
        ~strncmp(lower(configuredFolder), rootPrefix, numel(rootPrefix))
    error('SystemConfig:RobotDescriptionOutsideRoot', ...
        ['RobotModelConfig.description_folder must stay below ' ...
         'Initialization/ModelInit/RobotDescription.']);
end
if ~isfolder(configuredFolder)
    error('SystemConfig:RobotDescriptionNotFound', ...
        'Configured robot description folder does not exist: %s', ...
        configuredFolder);
end

sourceURDF = canonicalPath(char(RobotModel.sourceURDF));
folderPrefix = [lower(configuredFolder) filesep];
if ~strncmp(lower(sourceURDF), folderPrefix, numel(folderPrefix))
    error('SystemConfig:RobotDescriptionMismatch', ...
        ['The loaded RobotModel does not belong to the robot selected by ' ...
         'RobotModelConfig.description_folder.']);
end
RobotModelConfig.description_folder = relativeFolder;
RobotModelConfig.description_folder_absolute = configuredFolder;
RobotModelConfig.source_urdf = sourceURDF;
end

function SafetyConfig = validateSafetyConfig(IKConfig, HardwareConfig)
axisJointNames = HardwareConfig.axis_joint_names;
axisCount = numel(axisJointNames);
velocityLimit = zeros(axisCount, 1);
assignmentCount = zeros(axisCount, 1);

for chainIndex = 1:numel(IKConfig.chains)
    chain = IKConfig.chains(chainIndex);
    for jointIndex = 1:numel(chain.joints_name)
        match = find(strcmp(axisJointNames, ...
            chain.joints_name{jointIndex}), 1);
        if isempty(match)
            error('SystemConfig:SafetyJointNotHardwareAxis', ...
                ['IK chain "%s" joint "%s" is not present in ' ...
                 'HardwareConfig.axes.'], chain.name, ...
                chain.joints_name{jointIndex});
        end
        assignmentCount(match) = assignmentCount(match) + 1;
        velocityLimit(match) = ...
            chain.safety_velocity_limit_rad_s(jointIndex);
    end
end

if any(assignmentCount > 1)
    duplicateNames = axisJointNames(assignmentCount > 1);
    error('SystemConfig:SafetyJointDuplicated', ...
        'Hardware axes occur in more than one safety chain: %s.', ...
        strjoin(duplicateNames, ', '));
end
if any(assignmentCount == 0)
    missingNames = axisJointNames(assignmentCount == 0);
    error('SystemConfig:SafetyJointMissing', ...
        ['Velocity safety monitoring requires every HardwareConfig axis ' ...
         'to belong to one IKConfig chain. Missing axes: %s.'], ...
        strjoin(missingNames, ', '));
end
if any(~isfinite(velocityLimit) | velocityLimit <= 0)
    error('SystemConfig:SafetyVelocityLimit', ...
        'All safety velocity limits must be finite and positive.');
end

SafetyConfig = struct();
SafetyConfig.axis_joint_names = axisJointNames;
SafetyConfig.velocity_unit = 'rad/s';
SafetyConfig.velocity_limit_rad_s = velocityLimit;
end

function ControllerConfig = validateControllerConfig( ...
        ControllerConfig, IKConfig, HardwareConfig, projectRoot)
requireFields(ControllerConfig, {'trajectory_files', ...
    'cartesian_linear_velocity', 'cartesian_angular_velocity_deg_s'}, ...
    'ControllerConfig');
files = ControllerConfig.trajectory_files;
requireFields(files, {'joint', 'cartesian', 'excitation'}, ...
    'ControllerConfig.trajectory_files');
types = {'joint', 'cartesian', 'excitation'};
for k = 1:numel(types)
    kind = types{k};
    files.(kind) = requireText(files.(kind), ...
        ['ControllerConfig.trajectory_files.' kind]);
    validateTrajectoryFile(files.(kind), projectRoot, kind);
end
[~, planner] = fileparts(files.joint);

axisJointNames = HardwareConfig.axis_joint_names;
axisCount = numel(axisJointNames);
velocityLimit = zeros(axisCount, 1);
assignmentCount = zeros(axisCount, 1);
for chainIndex = 1:numel(IKConfig.chains)
    chain = IKConfig.chains(chainIndex);
    for jointIndex = 1:numel(chain.joints_name)
        match = find(strcmp(axisJointNames, ...
            chain.joints_name{jointIndex}), 1);
        if isempty(match)
            error('SystemConfig:ControllerJointNotHardwareAxis', ...
                ['IK chain "%s" joint "%s" is not present in ' ...
                 'HardwareConfig.axes.'], chain.name, ...
                chain.joints_name{jointIndex});
        end
        assignmentCount(match) = assignmentCount(match) + 1;
        velocityLimit(match) = ...
            chain.joint_velocity_limit_rad_s(jointIndex);
    end
end

if any(assignmentCount > 1)
    duplicateNames = axisJointNames(assignmentCount > 1);
    error('SystemConfig:ControllerJointDuplicated', ...
        'Hardware axes occur in more than one IK chain: %s.', ...
        strjoin(duplicateNames, ', '));
end
if any(assignmentCount == 0)
    missingNames = axisJointNames(assignmentCount == 0);
    error('SystemConfig:ControllerJointMissing', ...
        ['The joint planner requires every HardwareConfig axis to ' ...
         'belong to one IKConfig chain. Missing axes: %s.'], ...
        strjoin(missingNames, ', '));
end
if any(~isfinite(velocityLimit) | velocityLimit <= 0)
    error('SystemConfig:ControllerVelocityLimit', ...
        'All joint planner velocity limits must be finite and positive.');
end

ControllerConfig.planner = planner;
ControllerConfig.trajectory_files = files;
ControllerConfig.axis_joint_names = axisJointNames;
ControllerConfig.velocity_limit_rad_s = velocityLimit;
% Derived alias for older consumers, never an independent JSON selector.
ControllerConfig.planner_file = files.joint;
ControllerConfig.cartesian_linear_velocity = requirePositiveScalar( ...
    ControllerConfig.cartesian_linear_velocity, ...
    'ControllerConfig.cartesian_linear_velocity');
ControllerConfig.cartesian_angular_velocity_deg_s = requirePositiveScalar( ...
    ControllerConfig.cartesian_angular_velocity_deg_s, ...
    'ControllerConfig.cartesian_angular_velocity_deg_s');
ControllerConfig.cartesian_angular_velocity_rad_s = ...
    ControllerConfig.cartesian_angular_velocity_deg_s * pi / 180;
end

function [control, dynamics] = validateCstConfig(control, project)
names = project.HardwareConfig.axis_joint_names;
count = numel(names);
control.cst_parameters = zeros(count,5);
control.cst_settings = zeros(2,1);
control.cst_ready = false;
control.dynamics_axis_order = (1:count).';
dynamics = struct('joint_names',{names(:)}, ...
    'inertial_parameters',zeros(count,1),'inertial_is_placeholder',true);
if ~isfield(control,'dynamics_file') || isempty(control.dynamics_file)
    control.dynamics_file = '';
    return;
end
relative = requireText(control.dynamics_file,'ControllerConfig.dynamics_file');
if isAbsolutePath(relative)
    error('SystemConfig:DynamicsRelativePath','dynamics_file must be project-relative.');
end
root = canonicalPath(project.projectRoot);
file = canonicalPath(fullfile(root,normalizeSeparators(relative)));
if ~strncmpi(file,[root filesep],numel(root)+1) || exist(file,'file') ~= 2
    error('SystemConfig:DynamicsFile','Dynamics MAT must exist inside the project: %s',relative);
end
saved = load(file,'DynamicsParameters');
requireFields(saved,{'DynamicsParameters'},'Dynamics MAT');
dynamics = saved.DynamicsParameters;
requireFields(dynamics,{'joint_names','inertial_parameters', ...
    'inertial_is_placeholder','robot_description'},'DynamicsParameters');
if ~strcmp(normalizeSeparators(char(dynamics.robot_description)), ...
        normalizeSeparators(project.RobotModelConfig.description_folder))
    error('SystemConfig:DynamicsRobotMismatch', ...
        'Dynamics MAT belongs to another RobotModelConfig.description_folder.');
end
if ~iscellstr(dynamics.joint_names) || numel(dynamics.joint_names) ~= count || ...
        numel(unique(dynamics.joint_names)) ~= count
    error('SystemConfig:DynamicsJointNames','Dynamics joint names must match all hardware axes.');
end
order = zeros(count,1);
for k=1:count
    match = find(strcmp(names,dynamics.joint_names{k}),1);
    if isempty(match)
        error('SystemConfig:DynamicsJointMismatch','Unknown dynamics joint: %s',dynamics.joint_names{k});
    end
    order(k) = match;
end
if ~isnumeric(dynamics.inertial_parameters) || ~isreal(dynamics.inertial_parameters) || ...
        any(~isfinite(dynamics.inertial_parameters(:))) || ...
        ~isscalar(dynamics.inertial_is_placeholder) || ...
        ~any(double(dynamics.inertial_is_placeholder) == [0 1])
    error('SystemConfig:DynamicsParameters','Invalid numeric gravity data or placeholder flag.');
end
dynamics.inertial_parameters = double(dynamics.inertial_parameters);
control.dynamics_axis_order = order;
requireFields(control,{'cst'},'ControllerConfig');
requireFields(control.cst,{'transition_time','mode_timeout','joint_parameters'}, ...
    'ControllerConfig.cst');
control.cst_settings = [requirePositiveScalar(control.cst.transition_time, ...
    'ControllerConfig.cst.transition_time'); requirePositiveScalar( ...
    control.cst.mode_timeout,'ControllerConfig.cst.mode_timeout')];
rows = control.cst.joint_parameters;
if ~isstruct(rows) || numel(rows) ~= count
    error('SystemConfig:CstJointCount','CST must configure every hardware joint once.');
end
used = false(count,1);
for k=1:numel(rows)
    requireFields(rows(k),{'joint_name','Kp','Kd','torque_limit','torque_rate_limit', ...
        'impedance_torque_limit'}, ...
        'ControllerConfig.cst.joint_parameters');
    match = find(strcmp(names,char(rows(k).joint_name)),1);
    if isempty(match) || used(match)
        error('SystemConfig:CstJointName','CST contains an unknown/duplicate joint name.');
    end
    used(match) = true;
    kp = double(rows(k).Kp); kd = double(rows(k).Kd);
    if ~isscalar(kp) || ~isscalar(kd) || ~isfinite(kp) || ~isfinite(kd) || kp<0 || kd<0
        error('SystemConfig:CstGains','Kp and Kd must be finite nonnegative scalars.');
    end
    control.cst_parameters(match,:) = [kp kd ...
        requirePositiveScalar(rows(k).torque_limit,'CST torque_limit') ...
        requirePositiveScalar(rows(k).torque_rate_limit,'CST torque_rate_limit') ...
        requirePositiveScalar(rows(k).impedance_torque_limit,'CST impedance_torque_limit')];
end
control.cst_ready = ~logical(dynamics.inertial_is_placeholder) && ...
    all([project.HardwareConfig.axes.torque_units_per_nm] ~= 0);
end

function validateTrajectoryFile(fileName, projectRoot, kind)
[folder, functionName, extension] = fileparts(fileName);
if ~isempty(folder) || ~strcmp(extension, '.m') || ~isvarname(functionName)
    error('SystemConfig:TrajectoryFileName', ...
        'trajectory_files.%s must be a .m function filename, without a folder.', kind);
end
switch kind
    case 'joint'
        categoryFolder = 'Joint';
    case 'cartesian'
        categoryFolder = 'Cartesian';
    case 'excitation'
        categoryFolder = 'Excitation';
end
trajectoryFolder = fullfile(projectRoot, 'Controller', ...
    'TrajectoryGenerator', categoryFolder);
filePath = fullfile(trajectoryFolder, fileName);
if ~isfile(filePath)
    error('SystemConfig:TrajectoryFileNotFound', ...
        'Configured %s trajectory file does not exist: %s', kind, filePath);
end
if ~strcmp(kind, 'joint')
    % Cartesian/excitation files may be placeholders until their distinct
    % interfaces and algorithms are agreed. Do not impose the joint API.
    return;
end
header = regexp(fileread(filePath), ...
    '(?m)^\s*function\s+\[[^\]]+\]\s*=\s*([A-Za-z]\w*)\s*\(', 'tokens', 'once');
if isempty(header) || ~strcmp(header{1}, functionName)
    error('SystemConfig:JointTrajectoryNotImplemented', ...
        'The selected joint trajectory file must implement its same-named function: %s', fileName);
end
addpath(trajectoryFolder);
if ~strcmpi(canonicalPath(which(functionName)), canonicalPath(filePath))
    error('SystemConfig:TrajectoryPathShadowed', ...
        'Another file shadows the selected joint planner: %s', functionName);
end
if nargin(functionName) ~= 11 || nargout(functionName) ~= 3
    error('SystemConfig:JointTrajectoryInterface', ...
        ['%s must follow the eleven-input, three-output joint planner ' ...
         'interface (including apply_sequence and controller_enable).'], fileName);
end
end

function validateSampleTimes(baseSampleTime, HardwareConfig)
for masterIndex = 1:numel(HardwareConfig.masters)
    masterTs = HardwareConfig.masters(masterIndex).sample_time;
    ratio = masterTs / baseSampleTime;
    if abs(ratio - round(ratio)) > 1e-9 * max(1, abs(ratio))
        error('SystemConfig:SampleTimeRatio', ...
            ['Master "%s" sample_time (%g) must be an integer multiple ' ...
             'of the root Ts (%g).'], ...
            HardwareConfig.masters(masterIndex).name, masterTs, baseSampleTime);
    end
end
end

function IKConfig = validateIkConfig(IKConfig, RobotModel)
requireFields(IKConfig, {'velocity_unit', 'chains'}, 'IKConfig');
velocityUnit = requireText(IKConfig.velocity_unit, ...
    'IKConfig.velocity_unit');
if ~strcmpi(velocityUnit, 'deg/s') && ~strcmpi(velocityUnit, 'rad/s')
    error('SystemConfig:VelocityUnit', ...
        'IKConfig.velocity_unit must be "deg/s" or "rad/s".');
end

chains = requireStructArray(IKConfig.chains, 'IKConfig.chains');
if isempty(chains)
    error('SystemConfig:NoKinematicChains', ...
        'IKConfig.chains must contain at least one configured chain.');
end

actuatedNames = {RobotModel.ActuatedJointInfo.Name};
linkNames = {RobotModel.LinkInfo.Name};
chainNames = cell(1, numel(chains));

for chainIndex = 1:numel(chains)
    context = sprintf('IKConfig.chains(%d)', chainIndex);
    requireFields(chains(chainIndex), {'name', 'joints_name', ...
        'rest_j_pos', 'joint_velocity_limit', 'safety_velocity_limit', ...
        'ee_link_name', ...
        'base_link_name'}, context);

    chainNames{chainIndex} = requireText(chains(chainIndex).name, ...
        [context '.name']);
    names = requireTextList(chains(chainIndex).joints_name, ...
        [context '.joints_name']);
    if isempty(names)
        error('SystemConfig:EmptyChain', ...
            '%s.joints_name cannot be empty.', context);
    end
    if numel(unique(names)) ~= numel(names)
        error('SystemConfig:DuplicateChainJoint', ...
            '%s.joints_name contains a duplicate name.', context);
    end
    assertNamesExist(names, actuatedNames, [context '.joints_name']);

    rest = requireNumericVector(chains(chainIndex).rest_j_pos, ...
        [context '.rest_j_pos']);
    velocity = requireNumericVector( ...
        chains(chainIndex).joint_velocity_limit, ...
        [context '.joint_velocity_limit']);
    safetyVelocity = requireNumericVector( ...
        chains(chainIndex).safety_velocity_limit, ...
        [context '.safety_velocity_limit']);
    if numel(rest) ~= numel(names) || numel(velocity) ~= numel(names) || ...
            numel(safetyVelocity) ~= numel(names)
        error('SystemConfig:ChainLengthMismatch', ...
            ['%s must have equal lengths for joints_name, rest_j_pos, ' ...
             'joint_velocity_limit, and safety_velocity_limit.'], context);
    end
    if any(~isfinite(rest)) || any(~isfinite(velocity)) || ...
            any(velocity <= 0) || any(~isfinite(safetyVelocity)) || ...
            any(safetyVelocity <= 0)
        error('SystemConfig:InvalidChainNumericValue', ...
            '%s contains a non-finite value or a non-positive velocity.', ...
            context);
    end

    eeLink = requireText(chains(chainIndex).ee_link_name, ...
        [context '.ee_link_name']);
    baseLink = requireText(chains(chainIndex).base_link_name, ...
        [context '.base_link_name']);
    assertNamesExist({eeLink, baseLink}, linkNames, ...
        [context ' link names']);
    validateConfiguredPath(names, baseLink, eeLink, RobotModel, context);

    chains(chainIndex).name = chainNames{chainIndex};
    chains(chainIndex).joints_name = names(:).';
    chains(chainIndex).rest_j_pos = rest(:).';
    chains(chainIndex).joint_velocity_limit = velocity(:).';
    chains(chainIndex).safety_velocity_limit = safetyVelocity(:).';
    if strcmpi(velocityUnit, 'deg/s')
        chains(chainIndex).joint_velocity_limit_rad_s = ...
            velocity(:).' * pi / 180;
        chains(chainIndex).safety_velocity_limit_rad_s = ...
            safetyVelocity(:).' * pi / 180;
    else
        chains(chainIndex).joint_velocity_limit_rad_s = velocity(:).';
        chains(chainIndex).safety_velocity_limit_rad_s = ...
            safetyVelocity(:).';
    end
    chains(chainIndex).ee_link_name = eeLink;
    chains(chainIndex).base_link_name = baseLink;
end

if numel(unique(chainNames)) ~= numel(chainNames)
    error('SystemConfig:DuplicateChainName', ...
        'Every IKConfig chain name must be unique.');
end

IKConfig.velocity_unit = velocityUnit;
IKConfig.chains = chains;
IKConfig.chain_count = uint32(numel(chains));
end

function validateConfiguredPath(configuredJoints, baseLink, eeLink, ...
        RobotModel, context)
joints = RobotModel.JointInfo;
currentLink = eeLink;
pathJointsReversed = {};
visited = {};

while ~strcmp(currentLink, baseLink)
    if any(strcmp(visited, currentLink))
        error('SystemConfig:KinematicCycle', ...
            'A cycle was found while checking %s.', context);
    end
    visited{end + 1} = currentLink; %#ok<AGROW>
    jointIndex = find(strcmp({joints.ChildLink}, currentLink), 1);
    if isempty(jointIndex)
        error('SystemConfig:BaseNotAncestor', ...
            ['%s.base_link_name "%s" is not an ancestor of ' ...
             'ee_link_name "%s".'], context, baseLink, eeLink);
    end
    if joints(jointIndex).DoF > 0
        pathJointsReversed{end + 1} = joints(jointIndex).Name; %#ok<AGROW>
    end
    currentLink = joints(jointIndex).ParentLink;
end

pathJoints = fliplr(pathJointsReversed);
if ~isequal(pathJoints(:), configuredJoints(:))
    error('SystemConfig:KinematicPathMismatch', ...
        ['%s.joints_name does not match the actuated URDF path from "%s" ' ...
         'to "%s". Expected: %s'], context, baseLink, eeLink, ...
        strjoin(pathJoints, ', '));
end
end

function [HardwareConfig, warnings] = validateHardwareConfig( ...
        HardwareConfig, RobotModel, projectRoot)
requireFields(HardwareConfig, {'fault_reset_hold_time', ...
    'operation_modes', 'masters', 'pdo_names', 'axes'}, 'HardwareConfig');

resetTime = requirePositiveScalar( ...
    HardwareConfig.fault_reset_hold_time, ...
    'HardwareConfig.fault_reset_hold_time');
operationModes = validateOperationModes(HardwareConfig.operation_modes);
masters = requireStructArray(HardwareConfig.masters, ...
    'HardwareConfig.masters');
axes = requireStructArray(HardwareConfig.axes, 'HardwareConfig.axes');
if isempty(masters)
    error('SystemConfig:NoEthercatMaster', ...
        'HardwareConfig.masters must contain at least one master.');
end
if isempty(axes)
    error('SystemConfig:NoHardwareAxes', ...
        'HardwareConfig.axes must contain at least one axis.');
end
if numel(masters) > 255
    error('SystemConfig:TooManyMasters', ...
        'Hardware Init supports at most 255 configured masters.');
end

masterNames = cell(1, numel(masters));
deviceIds = zeros(1, numel(masters));
for masterIndex = 1:numel(masters)
    context = sprintf('HardwareConfig.masters(%d)', masterIndex);
    requireFields(masters(masterIndex), {'name', 'eni_file', ...
        'device_id', 'pci_bus', 'pci_slot', 'pci_function', ...
        'sample_time', 'dc_enabled', 'dc_mode'}, context);
    masterNames{masterIndex} = requireText(masters(masterIndex).name, ...
        [context '.name']);
    masters(masterIndex).name = masterNames{masterIndex};
    eniRelative = requireText(masters(masterIndex).eni_file, ...
        [context '.eni_file']);
    if isAbsolutePath(eniRelative)
        eniAbsolute = canonicalPath(eniRelative);
    else
        eniAbsolute = canonicalPath(fullfile(projectRoot, ...
            normalizeSeparators(eniRelative)));
    end
    if ~isfile(eniAbsolute)
        error('SystemConfig:EniNotFound', ...
            '%s.eni_file does not exist: %s', context, eniAbsolute);
    end
    masters(masterIndex).eni_file = eniRelative;
    masters(masterIndex).eni_absolute = eniAbsolute;
    deviceIds(masterIndex) = requireNonnegativeInteger( ...
        masters(masterIndex).device_id, [context '.device_id']);
    masters(masterIndex).device_id = deviceIds(masterIndex);
    masters(masterIndex).pci_bus = requireNonnegativeInteger( ...
        masters(masterIndex).pci_bus, [context '.pci_bus']);
    masters(masterIndex).pci_slot = requireNonnegativeInteger( ...
        masters(masterIndex).pci_slot, [context '.pci_slot']);
    masters(masterIndex).pci_function = requireNonnegativeInteger( ...
        masters(masterIndex).pci_function, [context '.pci_function']);
    masters(masterIndex).sample_time = requirePositiveScalar( ...
        masters(masterIndex).sample_time, [context '.sample_time']);
    masters(masterIndex).dc_enabled = requireLogicalScalar( ...
        masters(masterIndex).dc_enabled, [context '.dc_enabled']);
    masters(masterIndex).dc_mode = requireNonnegativeInteger( ...
        masters(masterIndex).dc_mode, [context '.dc_mode']);
    masters(masterIndex).process_image = parseEniProcessImage(eniAbsolute);
end
if numel(unique(masterNames)) ~= numel(masterNames)
    error('SystemConfig:DuplicateMasterName', ...
        'Every HardwareConfig master name must be unique.');
end
if numel(unique(deviceIds)) ~= numel(deviceIds)
    error('SystemConfig:DuplicateDeviceId', ...
        'Every HardwareConfig master device_id must be unique.');
end

pdoFields = {'status_word', 'error_code', 'control_word', ...
    'mode_command', 'mode_display', 'target_position', ...
    'target_torque', 'position_actual', 'velocity_actual', ...
    'torque_actual'};
requireFields(HardwareConfig.pdo_names, pdoFields, ...
    'HardwareConfig.pdo_names');
pdoNames = HardwareConfig.pdo_names;
for pdoFieldIndex = 1:numel(pdoFields)
    fieldName = pdoFields{pdoFieldIndex};
    pdoNames.(fieldName) = requireText(pdoNames.(fieldName), ...
        ['HardwareConfig.pdo_names.' fieldName]);
end

actuatedNames = {RobotModel.ActuatedJointInfo.Name};
axisJointNames = cell(1, numel(axes));
masterIndices = zeros(1, numel(axes));
slaveKeys = cell(1, numel(axes));
hasTorqueScale = isfield(axes,'torque_units_per_nm');
warnings = {};
for axisIndex = 1:numel(axes)
    context = sprintf('HardwareConfig.axes(%d)', axisIndex);
    requireFields(axes(axisIndex), {'joint_name', 'master', ...
        'slave_name', 'driver_id', 'motor_encoder_bits', 'gear_ratio', ...
        'motor_direction', 'zero_offset_count'}, context);
    jointName = requireText(axes(axisIndex).joint_name, ...
        [context '.joint_name']);
    assertNamesExist({jointName}, actuatedNames, [context '.joint_name']);
    axisJointNames{axisIndex} = jointName;
    axes(axisIndex).joint_name = jointName;

    masterName = requireText(axes(axisIndex).master, ...
        [context '.master']);
    masterIndex = find(strcmp(masterNames, masterName), 1);
    if isempty(masterIndex)
        error('SystemConfig:UnknownAxisMaster', ...
            '%s.master references unknown master "%s".', context, masterName);
    end
    masterIndices(axisIndex) = masterIndex;
    axes(axisIndex).master = masterName;
    axes(axisIndex).master_index = uint8(masterIndex);
    axes(axisIndex).device_id = masters(masterIndex).device_id;
    axes(axisIndex).sample_time = masters(masterIndex).sample_time;

    slaveName = requireText(axes(axisIndex).slave_name, ...
        [context '.slave_name']);
    axes(axisIndex).slave_name = slaveName;
    slaveKeys{axisIndex} = sprintf('%d|%s', masterIndex, slaveName);
    axes(axisIndex).driver_id = requireNonnegativeInteger( ...
        axes(axisIndex).driver_id, [context '.driver_id']);
    axes(axisIndex).motor_encoder_bits = requirePositiveInteger( ...
        axes(axisIndex).motor_encoder_bits, ...
        [context '.motor_encoder_bits']);
    axes(axisIndex).gear_ratio = requirePositiveScalar( ...
        axes(axisIndex).gear_ratio, [context '.gear_ratio']);
    axes(axisIndex).motor_direction = requireMotorDirection( ...
        axes(axisIndex).motor_direction, [context '.motor_direction']);
    axes(axisIndex).zero_offset_count = requireInt32Integer( ...
        axes(axisIndex).zero_offset_count, [context '.zero_offset_count']);
    if hasTorqueScale
        scale = double(axes(axisIndex).torque_units_per_nm);
        if ~isscalar(scale) || ~isfinite(scale) || scale == 0
            error('SystemConfig:TorqueScale','%s.torque_units_per_nm must be finite and nonzero.',context);
        end
        axes(axisIndex).torque_units_per_nm = scale;
    else
        % No torque calibration: position control remains available; CST is blocked.
        axes(axisIndex).torque_units_per_nm = 0;
    end
    % Derived numeric fields are republished on every JSON load, not baked
    % into Interface gains when the subsystem is generated.
    axes(axisIndex).counts_per_rad = axes(axisIndex).motor_direction * ...
        axes(axisIndex).gear_ratio * 2^axes(axisIndex).motor_encoder_bits / (2*pi);
    axes(axisIndex).rad_per_count = axes(axisIndex).motor_direction * ...
        (2*pi) / (axes(axisIndex).gear_ratio * 2^axes(axisIndex).motor_encoder_bits);

    image = masters(masterIndex).process_image;
    axes(axisIndex).status_pdo = findPdo(image.inputs, ...
        slaveName, pdoNames.status_word, context);
    axes(axisIndex).error_pdo = findPdo(image.inputs, ...
        slaveName, pdoNames.error_code, context);
    axes(axisIndex).control_pdo = findPdo(image.outputs, ...
        slaveName, pdoNames.control_word, context);
    axes(axisIndex).mode_command_pdo = findPdo(image.outputs, ...
        slaveName, pdoNames.mode_command, context);
    axes(axisIndex).mode_display_pdo = findPdo(image.inputs, ...
        slaveName, pdoNames.mode_display, context);
    axes(axisIndex).target_position_pdo = findPdo(image.outputs, ...
        slaveName, pdoNames.target_position, context);
    axes(axisIndex).target_torque_pdo = findPdo(image.outputs, ...
        slaveName, pdoNames.target_torque, context);
    axes(axisIndex).position_actual_pdo = findPdo(image.inputs, ...
        slaveName, pdoNames.position_actual, context);
    axes(axisIndex).velocity_actual_pdo = findPdo(image.inputs, ...
        slaveName, pdoNames.velocity_actual, context);
    axes(axisIndex).torque_actual_pdo = findPdo(image.inputs, ...
        slaveName, pdoNames.torque_actual, context);
    axes(axisIndex).reset_hold_cycles = uint32(max(1, ...
        ceil(resetTime / masters(masterIndex).sample_time)));

end

if numel(unique(axisJointNames)) ~= numel(axisJointNames)
    error('SystemConfig:DuplicateHardwareJoint', ...
        'Every HardwareConfig axis joint_name must be unique.');
end
if numel(unique(slaveKeys)) ~= numel(slaveKeys)
    error('SystemConfig:DuplicateHardwareSlave', ...
        'A master/slave_name pair is assigned to more than one axis.');
end
HardwareConfig.fault_reset_hold_time = resetTime;
HardwareConfig.operation_modes = operationModes;
HardwareConfig.torque_conversion_ready = all([axes.torque_units_per_nm] ~= 0);
if HardwareConfig.torque_conversion_ready
    HardwareConfig.torque_units_per_nm = [axes.torque_units_per_nm].';
    HardwareConfig.nm_per_torque_unit = 1 ./ HardwareConfig.torque_units_per_nm;
else
    HardwareConfig.torque_units_per_nm = zeros(numel(axes),1);
    HardwareConfig.nm_per_torque_unit = ones(numel(axes),1);
end
HardwareConfig.masters = masters;
HardwareConfig.pdo_names = pdoNames;
HardwareConfig.axes = axes;
HardwareConfig.master_count = uint32(numel(masters));
HardwareConfig.axis_count = uint32(numel(axes));
HardwareConfig.axis_joint_names = axisJointNames(:).';
HardwareConfig.axis_master_index = uint8(masterIndices(:));
HardwareConfig.reset_hold_cycles = uint32(reshape( ...
    [axes.reset_hold_cycles], [], 1));
warnings = unique(warnings, 'stable');
end

function operationModes = validateOperationModes(operationModes)
requireFields(operationModes, {'CSP', 'CST'}, ...
    'HardwareConfig.operation_modes');
cspCode = requireInt8Integer(operationModes.CSP, ...
    'HardwareConfig.operation_modes.CSP');
cstCode = requireInt8Integer(operationModes.CST, ...
    'HardwareConfig.operation_modes.CST');
if cspCode ~= 8 || cstCode ~= 10
    error('SystemConfig:CiA402ModeCode', ...
        ['CiA 402 requires CSP mode code 8 and CST mode code 10. ' ...
         'Configured values are CSP=%d and CST=%d.'], cspCode, cstCode);
end
operationModes.CSP = int8(cspCode);
operationModes.CST = int8(cstCode);
operationModes.names = {'CSP', 'CST'};
operationModes.values = int8([cspCode; cstCode]);
end

function image = parseEniProcessImage(eniFile)
try
    document = xmlread(eniFile);
catch xmlError
    error('SystemConfig:InvalidEniXml', ...
        'Cannot parse ENI file "%s".\nReason: %s', eniFile, xmlError.message);
end

processNodes = document.getElementsByTagName('ProcessImage');
if processNodes.getLength() ~= 1
    error('SystemConfig:EniProcessImage', ...
        'ENI must contain exactly one ProcessImage element: %s', eniFile);
end
processImage = processNodes.item(0);
image = struct();
image.inputs = parseEniDirection(processImage, 'Inputs', eniFile);
image.outputs = parseEniDirection(processImage, 'Outputs', eniFile);
end

function signals = parseEniDirection(processImage, directionName, eniFile)
directionNodes = processImage.getElementsByTagName(directionName);
if directionNodes.getLength() ~= 1
    error('SystemConfig:EniDirection', ...
        'ENI ProcessImage must contain one %s element: %s', ...
        directionName, eniFile);
end
variableNodes = directionNodes.item(0).getElementsByTagName('Variable');
emptySignal = struct('name', '', 'data_type', '', 'simulink_type', '', ...
    'bit_size', 0, 'bit_offset', 0);
signals = repmat(emptySignal, double(variableNodes.getLength()), 1);
for variableIndex = 1:numel(signals)
    node = variableNodes.item(variableIndex - 1);
    signals(variableIndex).name = getXmlChildText(node, 'Name');
    signals(variableIndex).data_type = getXmlChildText(node, 'DataType');
    signals(variableIndex).simulink_type = eniTypeToSimulinkType( ...
        signals(variableIndex).data_type);
    signals(variableIndex).bit_size = str2double( ...
        getXmlChildText(node, 'BitSize'));
    signals(variableIndex).bit_offset = str2double( ...
        getXmlChildText(node, 'BitOffs'));
    if isnan(signals(variableIndex).bit_size) || ...
            isnan(signals(variableIndex).bit_offset)
        error('SystemConfig:EniNumericField', ...
            'ENI Variable BitSize and BitOffs must be numeric: %s', eniFile);
    end
end
end

function pdo = findPdo(signals, slaveName, leafName, context)
prefix = [slaveName '.'];
suffix = ['.' leafName];
matches = false(1, numel(signals));
for signalIndex = 1:numel(signals)
    signalName = signals(signalIndex).name;
    matches(signalIndex) = startsWith(signalName, prefix) && ...
        endsWith(signalName, suffix);
end
matchIndices = find(matches);
if numel(matchIndices) ~= 1
    error('SystemConfig:PdoMatch', ...
        ['%s: expected exactly one ENI ProcessImage variable for slave ' ...
         '"%s" ending in "%s"; found %d.'], ...
        context, slaveName, leafName, numel(matchIndices));
end
pdo = signals(matchIndices);
if isempty(pdo.simulink_type)
    error('SystemConfig:UnsupportedSelectedEniDataType', ...
        '%s selected ENI variable "%s" with unsupported data type "%s".', ...
        context, pdo.name, pdo.data_type);
end
end

function dataType = eniTypeToSimulinkType(eniType)
switch upper(strtrim(eniType))
    case 'BOOL'
        dataType = 'boolean';
    case 'SINT'
        dataType = 'int8';
    case 'USINT'
        dataType = 'uint8';
    case 'INT'
        dataType = 'int16';
    case 'UINT'
        dataType = 'uint16';
    case 'DINT'
        dataType = 'int32';
    case 'UDINT'
        dataType = 'uint32';
    case 'LINT'
        dataType = 'int64';
    case 'ULINT'
        dataType = 'uint64';
    case 'REAL'
        dataType = 'single';
    case 'LREAL'
        dataType = 'double';
    otherwise
        % ENI files can contain vendor-specific non-PDO entries.  They are
        % retained for matching, but only a selected PDO must be supported.
        dataType = '';
end
end

function text = getXmlChildText(parent, tagName)
nodes = parent.getElementsByTagName(tagName);
if nodes.getLength() < 1 || isempty(nodes.item(0).getFirstChild())
    error('SystemConfig:MissingEniField', ...
        'ENI Variable is missing %s.', tagName);
end
text = strtrim(char(nodes.item(0).getFirstChild().getData()));
end

function synchronizeModel(modelName, ProjectConfig)
if ~bdIsLoaded(modelName)
    load_system(modelName);
end
load_system('simulink');
load_system('xpcethercatlib');

initializationPath = [modelName '/Initialization'];
if getSimulinkBlockHandle(initializationPath) == -1
    error('SystemConfig:InitializationMissing', ...
        'Model "%s" has no Initialization subsystem.', modelName);
end

ensureSystemConfigBlock(initializationPath, ProjectConfig.configFile);
hardwarePath = [initializationPath '/Hardware Init'];
savedLayout = emptyBlockLayout();
if getSimulinkBlockHandle(hardwarePath) == -1
    add_block('built-in/Subsystem', hardwarePath, ...
        'Position', [420 60 700 330]);
end

generatorVersion = uint32(2);
if hardwareIsCurrent(hardwarePath, ProjectConfig, generatorVersion)
    refreshModelParameters(modelName, hardwarePath, ProjectConfig);
    installCallbacks(modelName);
    fprintf('Hardware Init already matches SystemConfig; topology unchanged.\n');
    return;
end

savedLayout = captureBlockLayout(hardwarePath);
clearSubsystem(hardwarePath);
set_param(hardwarePath, ...
    'Description', ['Generated from SystemConfig JSON. EtherCAT startup and ' ...
    'CiA402 Operation Enabled only; no operation mode or motion target.'], ...
    'BackgroundColor', 'orange', ...
    'FontSize', '12', ...
    'FontWeight', 'bold');

masters = ProjectConfig.HardwareConfig.masters;
axes = ProjectConfig.HardwareConfig.axes;
masterBlockNames = cell(1, numel(masters));
for masterIndex = 1:numel(masters)
    masterBlockNames{masterIndex} = sprintf('Master %02d %s EtherCAT Init', ...
        masterIndex, safeBlockText(masters(masterIndex).name));
    blockPath = [hardwarePath '/' masterBlockNames{masterIndex}];
    y = 30 + (masterIndex - 1) * 65;
    add_block('xpcethercatlib/EtherCAT Init ', blockPath, ...
        'Position', [35 y 275 y+45]);
    configureMaster(blockPath, masters(masterIndex), masterIndex);
end

[masterStatusSource, masterMuxName] = makeMasterStatusSignal( ...
    hardwarePath, masterBlockNames);
[statusSource, errorSource, controlDestination] = makeAxisSignalBlocks( ...
    hardwarePath, axes);

axisMasterValue = vectorExpression('uint8', ...
    double(ProjectConfig.HardwareConfig.axis_master_index));
resetCycleValue = 'HardwareConfig.reset_hold_cycles';

add_block('simulink/Sources/Constant', ...
    [hardwarePath '/Axis Master Index'], ...
    'Value', axisMasterValue, 'OutDataTypeStr', 'uint8', ...
    'Position', [720 45 900 80]);
add_block('simulink/Sources/Constant', ...
    [hardwarePath '/Fault Reset Hold Cycles'], ...
    'Value', resetCycleValue, 'OutDataTypeStr', 'uint32', ...
    'Position', [720 100 900 135]);

stateMachine = [hardwarePath '/Drive Enable State Machine'];
add_block('simulink/User-Defined Functions/MATLAB Function', stateMachine, ...
    'Position', [760 260 1040 465]);
root = sfroot;
chart = root.find('-isa', 'Stateflow.EMChart', 'Path', stateMachine);
if numel(chart) ~= 1
    error('SystemConfig:StateMachineChart', ...
        'Unable to locate the generated MATLAB Function chart.');
end
chart.Script = driveEnableScript();

add_line(hardwarePath, statusSource, ...
    'Drive Enable State Machine/1', 'autorouting', 'on');
add_line(hardwarePath, masterStatusSource, ...
    'Drive Enable State Machine/2', 'autorouting', 'on');
add_line(hardwarePath, 'Axis Master Index/1', ...
    'Drive Enable State Machine/3', 'autorouting', 'on');
add_line(hardwarePath, 'Fault Reset Hold Cycles/1', ...
    'Drive Enable State Machine/4', 'autorouting', 'on');
add_line(hardwarePath, 'Drive Enable State Machine/1', ...
    controlDestination, 'autorouting', 'on');

outputNames = {'ethercat_status', 'drive_status_word', ...
    'drive_error_code', 'drive_control_word', 'drive_enable_state', ...
    'drive_operation_enabled', 'all_operational'};
sourcePorts = {masterStatusSource, statusSource, errorSource, ...
    'Drive Enable State Machine/1', 'Drive Enable State Machine/2', ...
    'Drive Enable State Machine/3', 'Drive Enable State Machine/4'};
firstOutputY = 260 + numel(axes) * 36 + 60;
for outputIndex = 1:numel(outputNames)
    y = firstOutputY + (outputIndex - 1) * 48;
    add_block('simulink/Sinks/Out1', ...
        [hardwarePath '/' outputNames{outputIndex}], ...
        'Port', num2str(outputIndex), ...
        'Position', [1480 y 1510 y+20]);
    add_line(hardwarePath, sourcePorts{outputIndex}, ...
        [outputNames{outputIndex} '/1'], 'autorouting', 'on');
end

connectParentOutputs(initializationPath, outputNames);
restoreBlockLayout(hardwarePath, savedLayout);
metadata = struct();
metadata.SystemConfigSignature = ProjectConfig.signature;
metadata.GeneratorVersion = generatorVersion;
metadata.MasterBlockNames = masterBlockNames;
metadata.MasterStatusMux = masterMuxName;
set_param(hardwarePath, 'UserData', metadata, 'UserDataPersistent', 'on');
refreshModelParameters(modelName, hardwarePath, ProjectConfig);
installCallbacks(modelName);

fprintf(['Hardware Init synchronized: %d EtherCAT Init, %d PDO Receive, ' ...
    '%d PDO Transmit block(s).\n'], numel(masters), ...
    2 * numel(axes), numel(axes));
end

function ensureSystemConfigBlock(initializationPath, configFile)
blockPath = [initializationPath '/System Config'];
if getSimulinkBlockHandle(blockPath) == -1
    add_block('built-in/Subsystem', blockPath, ...
        'Position', [210 60 370 145]);
end
description = sprintf( ...
    ['Configuration source: %s\nRoot Ts plus IKConfig, ' ...
     'ControllerConfig, and HardwareConfig'], ...
    configFile);
setParamIfDifferent(blockPath, 'Description', description);
setParamIfDifferent(blockPath, 'BackgroundColor', 'yellow');
setParamIfDifferent(blockPath, 'FontWeight', 'bold');
end

function [source, muxName] = makeMasterStatusSignal( ...
        hardwarePath, masterBlockNames)
if numel(masterBlockNames) == 1
    source = [masterBlockNames{1} '/1'];
    muxName = '';
    return;
end
muxName = 'EtherCAT Status Mux';
add_block('simulink/Signal Routing/Mux', [hardwarePath '/' muxName], ...
    'Inputs', num2str(numel(masterBlockNames)), ...
    'Position', [330 40 335 40 + 55 * numel(masterBlockNames)]);
for masterIndex = 1:numel(masterBlockNames)
    add_line(hardwarePath, [masterBlockNames{masterIndex} '/1'], ...
        sprintf('%s/%d', muxName, masterIndex), 'autorouting', 'on');
end
source = [muxName '/1'];
end

function [statusSource, errorSource, controlDestination] = ...
        makeAxisSignalBlocks(hardwarePath, axes)
axisCount = numel(axes);
statusBlockNames = cell(1, axisCount);
errorBlockNames = cell(1, axisCount);
controlBlockNames = cell(1, axisCount);

for axisIndex = 1:axisCount
    label = safeBlockText(axes(axisIndex).joint_name);
    statusBlockNames{axisIndex} = sprintf('Status %02d %s', axisIndex, label);
    errorBlockNames{axisIndex} = sprintf('Error %02d %s', axisIndex, label);
    controlBlockNames{axisIndex} = sprintf('Control %02d %s', axisIndex, label);
    y = 230 + (axisIndex - 1) * 36;

    statusPath = [hardwarePath '/' statusBlockNames{axisIndex}];
    errorPath = [hardwarePath '/' errorBlockNames{axisIndex}];
    controlPath = [hardwarePath '/' controlBlockNames{axisIndex}];
    add_block('xpcethercatlib/EtherCAT PDO Receive', statusPath, ...
        'Position', [35 y 280 y+22]);
    add_block('xpcethercatlib/EtherCAT PDO Receive', errorPath, ...
        'Position', [315 y 560 y+22]);
    add_block('xpcethercatlib/EtherCAT PDO Transmit ', controlPath, ...
        'Position', [1170 y 1415 y+22]);
    configurePdo(statusPath, axes(axisIndex).status_pdo, ...
        axes(axisIndex).device_id, sprintf('HardwareConfig.axes(%d).sample_time', axisIndex));
    configurePdo(errorPath, axes(axisIndex).error_pdo, ...
        axes(axisIndex).device_id, sprintf('HardwareConfig.axes(%d).sample_time', axisIndex));
    configurePdo(controlPath, axes(axisIndex).control_pdo, ...
        axes(axisIndex).device_id, sprintf('HardwareConfig.axes(%d).sample_time', axisIndex));
end

if axisCount == 1
    statusSource = [statusBlockNames{1} '/1'];
    errorSource = [errorBlockNames{1} '/1'];
    controlDestination = [controlBlockNames{1} '/1'];
    return;
end

add_block('simulink/Signal Routing/Mux', ...
    [hardwarePath '/Status Word Mux'], ...
    'Inputs', num2str(axisCount), ...
    'Position', [620 225 625 225 + 36 * axisCount]);
add_block('simulink/Signal Routing/Mux', ...
    [hardwarePath '/Error Code Mux'], ...
    'Inputs', num2str(axisCount), ...
    'Position', [665 225 670 225 + 36 * axisCount]);
add_block('simulink/Signal Routing/Demux', ...
    [hardwarePath '/Control Word Demux'], ...
    'Outputs', num2str(axisCount), ...
    'Position', [1100 225 1105 225 + 36 * axisCount]);
for axisIndex = 1:axisCount
    add_line(hardwarePath, [statusBlockNames{axisIndex} '/1'], ...
        sprintf('Status Word Mux/%d', axisIndex), 'autorouting', 'on');
    add_line(hardwarePath, [errorBlockNames{axisIndex} '/1'], ...
        sprintf('Error Code Mux/%d', axisIndex), 'autorouting', 'on');
    add_line(hardwarePath, sprintf('Control Word Demux/%d', axisIndex), ...
        [controlBlockNames{axisIndex} '/1'], 'autorouting', 'on');
end
statusSource = 'Status Word Mux/1';
errorSource = 'Error Code Mux/1';
controlDestination = 'Control Word Demux/1';
end

function configureMaster(blockPath, master, masterIndex)
if master.dc_enabled
    dcSetting = 'on';
else
    dcSetting = 'off';
end
set_param(blockPath, ...
    'config_file', master.eni_absolute, ...
    'device_id', num2str(master.device_id), ...
    'pci_bus', num2str(master.pci_bus), ...
    'pci_slot', num2str(master.pci_slot), ...
    'pci_function', num2str(master.pci_function), ...
    'dctuning', '0', ...
    'enaDC', dcSetting, ...
    'DCMode', num2str(master.dc_mode), ...
    'sample_time', sprintf('HardwareConfig.masters(%d).sample_time', masterIndex), ...
    'Priority', '1');
end

function configurePdo(blockPath, pdo, deviceId, sampleTime)
if isnumeric(sampleTime)
    sampleTime = numberText(sampleTime);
end
set_param(blockPath, ...
    'sig_name', pdo.name, ...
    'sig_offset', num2str(pdo.bit_offset), ...
    'sig_type', pdo.simulink_type, ...
    'type_size', num2str(pdo.bit_size), ...
    'sig_dim', '1', ...
    'device_id', num2str(deviceId), ...
    'sample_time', sampleTime);
end

function refreshModelParameters(modelName, hardwarePath, ProjectConfig)
masters = ProjectConfig.HardwareConfig.masters;
axes = ProjectConfig.HardwareConfig.axes;
for axisIndex = 1:numel(axes)
    axes(axisIndex).sample_time = ...
        masters(double(axes(axisIndex).master_index)).sample_time;
end
ProjectConfig.HardwareConfig.axes = axes;

metadata = get_param(hardwarePath, 'UserData');
if isstruct(metadata) && isfield(metadata, 'MasterBlockNames') && ...
        numel(metadata.MasterBlockNames) == numel(masters)
    for masterIndex = 1:numel(masters)
        blockPath = [hardwarePath '/' metadata.MasterBlockNames{masterIndex}];
        if getSimulinkBlockHandle(blockPath) ~= -1
            setParamIfDifferent(blockPath, 'config_file', ...
                masters(masterIndex).eni_absolute);
            setParamIfDifferent(blockPath,'sample_time', ...
                sprintf('HardwareConfig.masters(%d).sample_time',masterIndex));
        end
    end
end
for k=1:numel(axes)
    suffix=sprintf('%02d %s',k,safeBlockText(axes(k).joint_name));
    names={['Status ' suffix],['Error ' suffix],['Control ' suffix]};
    for j=1:numel(names)
        block=[hardwarePath '/' names{j}];
        if getSimulinkBlockHandle(block) ~= -1
            setParamIfDifferent(block,'sample_time', ...
                sprintf('HardwareConfig.axes(%d).sample_time',k));
        end
    end
end
setParamIfDifferent(modelName, 'SolverType', 'Fixed-step');
setParamIfDifferent(modelName, 'Solver', 'FixedStepDiscrete');
setParamIfDifferent(modelName, 'FixedStep', 'Ts');
setParamIfDifferent(modelName, 'SystemTargetFile', 'slrt.tlc');
end

function connectParentOutputs(initializationPath, outputNames)
for outputIndex = 1:numel(outputNames)
    blockPath = [initializationPath '/' outputNames{outputIndex}];
    y = 70 + (outputIndex - 1) * 38;
    if getSimulinkBlockHandle(blockPath) == -1
        add_block('simulink/Sinks/Out1', blockPath, ...
            'Position', [770 y 800 y+20]);
    end
    set_param(blockPath, 'Port', num2str(outputIndex));
    portHandles = get_param(blockPath, 'PortHandles');
    incomingLine = get_param(portHandles.Inport, 'Line');
    if incomingLine ~= -1
        delete_line(incomingLine);
    end
    add_line(initializationPath, sprintf('Hardware Init/%d', outputIndex), ...
        [outputNames{outputIndex} '/1'], 'autorouting', 'on');
end
end

function tf = hardwareIsCurrent(hardwarePath, ProjectConfig, generatorVersion)
tf = false;
metadata = get_param(hardwarePath, 'UserData');
if ~isstruct(metadata) || ...
        ~isfield(metadata, 'SystemConfigSignature') || ...
        ~isfield(metadata, 'GeneratorVersion')
    return;
end
if ~strcmp(metadata.SystemConfigSignature, ProjectConfig.signature) || ...
        metadata.GeneratorVersion ~= generatorVersion
    return;
end

[initCount, rxCount, txCount] = countEthercatBlocks(hardwarePath);
tf = initCount == numel(ProjectConfig.HardwareConfig.masters) && ...
    rxCount == 2 * numel(ProjectConfig.HardwareConfig.axes) && ...
    txCount == numel(ProjectConfig.HardwareConfig.axes) && ...
    getSimulinkBlockHandle([hardwarePath '/Drive Enable State Machine']) ~= -1;
end

function [initCount, rxCount, txCount] = countEthercatBlocks(hardwarePath)
blocks = find_system(hardwarePath, 'SearchDepth', 1, 'Type', 'Block');
references = cell(size(blocks));
for blockIndex = 1:numel(blocks)
    try
        references{blockIndex} = get_param(blocks{blockIndex}, 'ReferenceBlock');
    catch
        references{blockIndex} = '';
    end
end
initCount = sum(strcmp(references, 'xpcethercatlib/EtherCAT Init '));
rxCount = sum(strcmp(references, 'xpcethercatlib/EtherCAT PDO Receive'));
txCount = sum(strcmp(references, 'xpcethercatlib/EtherCAT PDO Transmit '));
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
end

function installCallbacks(modelName)
callbackPrefix = sprintf([ ...
    'projectRoot = fileparts(get_param(bdroot,''FileName''));\n' ...
    'addpath(fullfile(projectRoot,''Initialization''));\n' ...
    'addpath(fullfile(projectRoot,''Initialization'',''ModelInit''));\n' ...
    'addpath(fullfile(projectRoot,''Initialization'',''SystemConfig''));\n']);
postLoadFcn = [callbackPrefix sprintf([ ...
    '[RobotModel, ProjectConfig] = initializeProject([], bdroot, ''load'');\n' ...
    'clear projectRoot;'])];
initFcn = [callbackPrefix sprintf([ ...
    '[RobotModel, ProjectConfig] = initializeProject([], bdroot, ''load'');\n' ...
    'clear projectRoot;'])];
setParamIfDifferent(modelName, 'PostLoadFcn', postLoadFcn);
setParamIfDifferent(modelName, 'InitFcn', initFcn);
end

function script = driveEnableScript()
lines = { ...
    'function [controlWord, enableState, operationEnabled, allOperational] = DriveEnable(statusWord, ethercatStatus, axisMasterIndex, resetHoldCycles)' ...
    '%#codegen' ...
    '% Automatic CiA402 drive enabling. No operation mode is selected.' ...
    'persistent state faultResetCounter' ...
    'if isempty(state)' ...
    '    state = zeros(size(statusWord), ''uint32'');' ...
    '    faultResetCounter = zeros(size(statusWord), ''uint32'');' ...
    'end' ...
    '' ...
    'CTRL_SHUTDOWN = uint16(hex2dec(''0006''));' ...
    'CTRL_SWITCH_ON = uint16(hex2dec(''0007''));' ...
    'CTRL_ENABLE_OPERATION = uint16(hex2dec(''000F''));' ...
    'CTRL_FAULT_RESET = uint16(hex2dec(''0080''));' ...
    'STAT_READY = uint16(hex2dec(''0001''));' ...
    'STAT_SWITCHED_ON = uint16(hex2dec(''0002''));' ...
    'STAT_OPERATION_ENABLED = uint16(hex2dec(''0004''));' ...
    'STAT_FAULT = uint16(hex2dec(''0008''));' ...
    'STATE_SHUTDOWN = uint32(0);' ...
    'STATE_SWITCH_ON = uint32(1);' ...
    'STATE_ENABLE_OPERATION = uint32(2);' ...
    'STATE_RUNNING = uint32(3);' ...
    'STATE_FAULT_RESET = uint32(4);' ...
    'STATE_WAIT_FAULT_CLEAR = uint32(5);' ...
    '' ...
    'controlWord = zeros(size(statusWord), ''uint16'');' ...
    'enableState = zeros(size(statusWord), ''uint32'');' ...
    'operationEnabled = false(size(statusWord));' ...
    'allOperational = true;' ...
    '' ...
    'for k = 1:numel(statusWord)' ...
    '    masterIndex = double(axisMasterIndex(k));' ...
    '    masterStateIndex = (masterIndex - 1) * 6 + 2;' ...
    '    networkReady = masterIndex >= 1 && masterStateIndex <= numel(ethercatStatus) && ethercatStatus(masterStateIndex) == 8;' ...
    '    sw = uint16(statusWord(k));' ...
    '    holdCycles = uint32(resetHoldCycles(k));' ...
    '    faultActive = bitand(sw, STAT_FAULT) == STAT_FAULT;' ...
    '' ...
    '    if ~networkReady' ...
    '        controlWord(k) = CTRL_SHUTDOWN;' ...
    '        state(k) = STATE_SHUTDOWN;' ...
    '        faultResetCounter(k) = uint32(0);' ...
    '    elseif state(k) == STATE_WAIT_FAULT_CLEAR' ...
    '        controlWord(k) = CTRL_SHUTDOWN;' ...
    '        if ~faultActive' ...
    '            state(k) = STATE_SHUTDOWN;' ...
    '            faultResetCounter(k) = uint32(0);' ...
    '        end' ...
    '    elseif state(k) == STATE_FAULT_RESET' ...
    '        if faultResetCounter(k) < holdCycles' ...
    '            controlWord(k) = CTRL_FAULT_RESET;' ...
    '            faultResetCounter(k) = faultResetCounter(k) + uint32(1);' ...
    '        else' ...
    '            controlWord(k) = CTRL_SHUTDOWN;' ...
    '            state(k) = STATE_WAIT_FAULT_CLEAR;' ...
    '        end' ...
    '    elseif faultActive' ...
    '        controlWord(k) = CTRL_FAULT_RESET;' ...
    '        state(k) = STATE_FAULT_RESET;' ...
    '        faultResetCounter(k) = uint32(1);' ...
    '    elseif state(k) == STATE_SHUTDOWN' ...
    '        controlWord(k) = CTRL_SHUTDOWN;' ...
    '        if bitand(sw, STAT_READY) == STAT_READY' ...
    '            state(k) = STATE_SWITCH_ON;' ...
    '        end' ...
    '    elseif state(k) == STATE_SWITCH_ON' ...
    '        controlWord(k) = CTRL_SWITCH_ON;' ...
    '        if bitand(sw, STAT_SWITCHED_ON) == STAT_SWITCHED_ON' ...
    '            state(k) = STATE_ENABLE_OPERATION;' ...
    '        end' ...
    '    elseif state(k) == STATE_ENABLE_OPERATION' ...
    '        controlWord(k) = CTRL_ENABLE_OPERATION;' ...
    '        if bitand(sw, STAT_OPERATION_ENABLED) == STAT_OPERATION_ENABLED' ...
    '            state(k) = STATE_RUNNING;' ...
    '        end' ...
    '    elseif state(k) == STATE_RUNNING' ...
    '        controlWord(k) = CTRL_ENABLE_OPERATION;' ...
    '    else' ...
    '        controlWord(k) = CTRL_SHUTDOWN;' ...
    '        state(k) = STATE_SHUTDOWN;' ...
    '        faultResetCounter(k) = uint32(0);' ...
    '    end' ...
    '' ...
    '    operationEnabled(k) = networkReady && bitand(sw, STAT_OPERATION_ENABLED) == STAT_OPERATION_ENABLED;' ...
    '    enableState(k) = state(k);' ...
    '    allOperational = allOperational && operationEnabled(k);' ...
    'end' ...
    'end'};
script = sprintf('%s\n', lines{:});
end

function publishConfig(ProjectConfig)
assignin('base', 'ProjectConfig', ProjectConfig);
assignin('base', 'Ts', ProjectConfig.Ts);
assignin('base', 'RobotModelConfig', ProjectConfig.RobotModelConfig);
assignin('base', 'RealTimeTargetConfig', ...
    ProjectConfig.RealTimeTargetConfig);
assignin('base', 'IKConfig', ProjectConfig.IKConfig);
assignin('base', 'ControllerConfig', ProjectConfig.ControllerConfig);
assignin('base', 'DynamicsParameters', ProjectConfig.DynamicsParameters);
assignin('base','CstParameters',ProjectConfig.ControllerConfig.cst_parameters);
assignin('base','CstSettings',ProjectConfig.ControllerConfig.cst_settings);
assignin('base','CstReady',logical(ProjectConfig.ControllerConfig.cst_ready));
assignin('base','InertialParameters',ProjectConfig.DynamicsParameters.inertial_parameters);
assignin('base','GravityAxisOrder',ProjectConfig.ControllerConfig.dynamics_axis_order);
assignin('base', 'SafetyConfig', ProjectConfig.SafetyConfig);
assignin('base', 'HardwareConfig', ProjectConfig.HardwareConfig);
assignin('base', 'DataRecorderConfig', ProjectConfig.DataRecorderConfig);
if ~evalin('base', 'exist(''RUN_MODE'', ''var'') == 1') || ...
        ~any(double(evalin('base', 'RUN_MODE')) == [0 1])
    assignin('base', 'RUN_MODE', uint8(0));
end
evalin('base', 'clear ControlParam ReferenceGeneratorConfig ReferenceGeneratorInfo');
end

function signature = makeSignature(rawText, masters, RobotModel)
bytes = double(unicode2native(rawText, 'UTF-8'));
indices = mod(1:numel(bytes), 65521) + 1;
weighted = mod(sum(bytes .* indices), 4294967291);
parts = {sprintf('v1-%d-%0.0f-%0.0f', numel(bytes), sum(bytes), weighted)};
for masterIndex = 1:numel(masters)
    info = dir(masters(masterIndex).eni_absolute);
    parts{end + 1} = sprintf('%s-%d-%.12f', ...
        masters(masterIndex).name, info.bytes, info.datenum); %#ok<AGROW>
end
parts{end + 1} = strjoin({RobotModel.JointInfo.Name}, '|');
parts{end + 1} = strjoin({RobotModel.LinkInfo.Name}, '|');
signature = strjoin(parts, ';');
end

function expression = vectorExpression(typeName, values)
tokens = arrayfun(@(value) sprintf('%.0f', value), ...
    values(:), 'UniformOutput', false);
expression = sprintf('%s([%s])', typeName, strjoin(tokens, ';'));
end

function text = safeBlockText(value)
text = regexprep(char(value), '[/\n\r]', '_');
end

function setParamIfDifferent(target, parameter, value)
current = get_param(target, parameter);
if ~isequal(current, value)
    set_param(target, parameter, value);
end
end

function text = numberText(value)
text = sprintf('%.15g', value);
end

function requireFields(value, fieldNames, context)
if ~isstruct(value) || numel(value) ~= 1
    error('SystemConfig:ExpectedObject', '%s must be a JSON object.', context);
end
for fieldIndex = 1:numel(fieldNames)
    if ~isfield(value, fieldNames{fieldIndex})
        error('SystemConfig:MissingField', ...
            '%s is missing required field "%s".', ...
            context, fieldNames{fieldIndex});
    end
end
end

function value = getOptionalScalar(owner, fieldName, defaultValue)
if isfield(owner, fieldName)
    value = owner.(fieldName);
    if ~isnumeric(value) || ~isscalar(value) || ~isfinite(value)
        error('SystemConfig:InvalidScalar', ...
            '%s must be one finite numeric value.', fieldName);
    end
else
    value = defaultValue;
end
end

function values = requireStructArray(value, context)
if ~isstruct(value)
    error('SystemConfig:ExpectedObjectArray', ...
        '%s must be a JSON array of objects.', context);
end
values = value(:).';
end

function text = requireText(value, context)
if isstring(value) && isscalar(value)
    text = char(value);
elseif ischar(value) && (isrow(value) || isempty(value))
    text = value;
else
    error('SystemConfig:ExpectedText', '%s must be text.', context);
end
text = strtrim(text);
if isempty(text)
    error('SystemConfig:EmptyText', '%s cannot be empty.', context);
end
end

function text = requireTextOrEmpty(value, context)
if isstring(value) && isscalar(value)
    text = char(value);
elseif ischar(value) && (isrow(value) || isempty(value))
    text = value;
else
    error('SystemConfig:ExpectedText', '%s must be text.', context);
end
text = strtrim(text);
end

function values = requireTextList(value, context)
if isstring(value)
    values = cellstr(value(:));
elseif iscell(value)
    values = cell(size(value));
    for index = 1:numel(value)
        values{index} = requireText(value{index}, ...
            sprintf('%s{%d}', context, index));
    end
elseif ischar(value)
    values = {requireText(value, context)};
else
    error('SystemConfig:ExpectedTextArray', ...
        '%s must be a JSON array of text values.', context);
end
values = values(:).';
end

function values = requireNumericVector(value, context)
if ~isnumeric(value) || ~isvector(value) || isempty(value)
    error('SystemConfig:ExpectedNumericVector', ...
        '%s must be a non-empty numeric vector.', context);
end
values = double(value(:).');
end

function value = requirePositiveScalar(value, context)
if ~isnumeric(value) || ~isscalar(value) || ~isfinite(value) || value <= 0
    error('SystemConfig:ExpectedPositiveScalar', ...
        '%s must be one positive finite number.', context);
end
value = double(value);
end

function value = requireNonnegativeInteger(value, context)
if ~isnumeric(value) || ~isscalar(value) || ~isfinite(value) || ...
        value < 0 || value ~= floor(value)
    error('SystemConfig:ExpectedNonnegativeInteger', ...
        '%s must be one nonnegative integer.', context);
end
value = double(value);
end

function value = requireLogicalScalar(value, context)
if islogical(value) && isscalar(value)
    return;
end
if isnumeric(value) && isscalar(value) && any(value == [0 1])
    value = logical(value);
    return;
end
error('SystemConfig:ExpectedLogicalScalar', ...
    '%s must be true or false.', context);
end

function value = requireMotorDirection(value, context)
if ~isnumeric(value) || ~isscalar(value) || ~any(value == [-1 1])
    error('SystemConfig:MotorDirection', ...
        '%s must be -1 or 1.', context);
end
value = double(value);
end

function value = requirePositiveInteger(value, context)
value = requireNonnegativeInteger(value, context);
if value == 0
    error('SystemConfig:ExpectedPositiveInteger', ...
        '%s must be one positive integer.', context);
end
end

function value = requireInt32Integer(value, context)
if ~isnumeric(value) || ~isscalar(value) || ~isfinite(value) || ...
        value ~= floor(value) || value < double(intmin('int32')) || ...
        value > double(intmax('int32'))
    error('SystemConfig:ExpectedInt32Integer', ...
        '%s must be an integer in the int32 range.', context);
end
value = double(value);
end

function value = requireInt8Integer(value, context)
if ~isnumeric(value) || ~isscalar(value) || ~isfinite(value) || ...
        value ~= floor(value) || value < double(intmin('int8')) || ...
        value > double(intmax('int8'))
    error('SystemConfig:ExpectedInt8Integer', ...
        '%s must be an integer in the int8 range.', context);
end
value = double(value);
end

function assertNamesExist(names, availableNames, context)
missing = names(~ismember(names, availableNames));
if ~isempty(missing)
    error('SystemConfig:UnknownName', ...
        '%s contains unknown name(s): %s', context, strjoin(missing, ', '));
end
end

function pathText = normalizeSeparators(pathText)
pathText = strrep(char(pathText), '/', filesep);
pathText = strrep(pathText, '\', filesep);
end

function result = canonicalPath(pathText)
result = char(java.io.File(char(pathText)).getCanonicalPath());
end

function tf = isAbsolutePath(pathText)
pathText = char(pathText);
tf = ~isempty(regexp(pathText, '^[A-Za-z]:[\\/]', 'once')) || ...
    startsWith(pathText, filesep);
end
