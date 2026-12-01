function varargout = ControllerModule(modelName, action, RobotModel, ProjectConfig)
%CONTROLLERMODULE Build the modular reference and command controller.
%
% Inputs:
%   q_goal, pose_goal, q_real, dq_real, ddq_real, tau_real,
%   run_mode, operation_mode, command_mode, chain_selection,
%   controller_enable, apply_sequence, cst_selection, mode_real
% Outputs include the effective operation_mode_cmd selected by Controller.
% Outputs:
%   q_cmd, tau_cmd
%
% Internal boundary:
%   Trajectory Generator -> q_ref, dq_ref, ddq_ref -> Control Law
%
% command_mode:
%   1 - q_goal -> joint-space trajectory
%   2 - pose_goal -> IK -> joint-space trajectory
%   3 - Cartesian samples -> IK -> joint-space trajectory (reserved)

if nargin < 1 || isempty(modelName)
    error('ControllerModule:ModelRequired', ...
        'Pass the loaded root model name to ControllerModule.');
end
modelName = char(modelName);
if nargin < 2 || isempty(action)
    action = 'apply';
else
    action = lower(char(action));
end
if nargin < 3 || isempty(RobotModel)
    RobotModel = evalin('base', 'RobotModel');
end
if nargin < 4 || isempty(ProjectConfig)
    ProjectConfig = evalin('base', 'ProjectConfig');
end

if strcmp(action, 'select_trajectory_files')
    selectJointTrajectoryFunction(modelName, ...
        ProjectConfig.ControllerConfig.trajectory_files.joint);
    if nargout > 0
        varargout{1} = [];
    end
    return;
end

ControllerInfo = validateControllerConfiguration(RobotModel, ProjectConfig);
if strcmp(action, 'update_cst_path')
    upgradeCstPath(modelName,ControllerInfo);
elseif strcmp(action, 'update_motion_path')
    controllerPath = [modelName '/Controller'];
    metadata = get_param(controllerPath,'UserData');
    if ~isGeneratedController(metadata)
        error('ControllerModule:NotGenerated','Controller is not project-generated.');
    end
    upgradeTimedPlanner(controllerPath, ControllerInfo);
    refreshControllerParameters(controllerPath, ControllerInfo);
    metadata.GeneratorVersion = uint32(8);
    metadata.ControllerInfo = ControllerInfo;
    metadata.SystemConfigSignature = ProjectConfig.signature;
    set_param(controllerPath,'UserData',metadata,'UserDataPersistent','on');
elseif strcmp(action, 'apply')
    synchronizeController(modelName, ControllerInfo, ProjectConfig);
    upgradeCstPath(modelName,ControllerInfo);
elseif ~any(strcmp(action, {'load', 'validate'}))
    error('ControllerModule:UnknownAction', ...
        'Unknown action "%s". Use "validate" or "apply".', action);
end

assignin('base', 'ControllerInfo', ControllerInfo);
if nargout > 0
    varargout{1} = ControllerInfo;
end
end

function ControllerInfo = validateControllerConfiguration( ...
        RobotModel, ProjectConfig)
requireFields(RobotModel, {'sourceURDF', 'outputMAT', 'JointInfo'}, ...
    'RobotModel');
requireFields(ProjectConfig, {'Ts', 'IKConfig', 'HardwareConfig', ...
    'ControllerConfig', 'signature'}, 'ProjectConfig');
requireFields(ProjectConfig.IKConfig, {'chains'}, ...
    'ProjectConfig.IKConfig');
requireFields(ProjectConfig.HardwareConfig, {'axes', 'operation_modes'}, ...
    'ProjectConfig.HardwareConfig');

axesConfig = ProjectConfig.HardwareConfig.axes;
chains = ProjectConfig.IKConfig.chains;
if isempty(axesConfig) || ~isstruct(axesConfig)
    error('ControllerModule:NoAxes', ...
        'HardwareConfig.axes must contain at least one commanded axis.');
end
if isempty(chains) || ~isstruct(chains)
    error('ControllerModule:NoChains', ...
        'IKConfig.chains must contain at least one kinematic chain.');
end

config = ProjectConfig.ControllerConfig;
requireFields(config, {'planner', 'trajectory_files', 'axis_joint_names', ...
    'velocity_limit_rad_s', 'planner_file', ...
    'cartesian_linear_velocity', 'cartesian_angular_velocity_rad_s'}, ...
    'ProjectConfig.ControllerConfig');
axisJointNames = {axesConfig.joint_name};
if ~isequal(axisJointNames, config.axis_joint_names)
    error('ControllerModule:TrajectoryConfiguration', ...
        'Controller trajectory configuration does not match hardware axes.');
end

axisCount = numel(axisJointNames);
chainCount = numel(chains);
if numel(config.velocity_limit_rad_s) ~= axisCount
    error('ControllerModule:VelocityLimitSize', ...
        'Trajectory velocity limits must match the hardware axis count.');
end

chainNames = cell(1, chainCount);
chainJointNames = cell(1, chainCount);
chainBaseLinkNames = cell(1, chainCount);
chainEndEffectorLinkNames = cell(1, chainCount);
chainAxisMap = zeros(axisCount, chainCount);
for chainIndex = 1:chainCount
    requireFields(chains(chainIndex), {'name', 'joints_name', ...
        'base_link_name', 'ee_link_name'}, ...
        sprintf('ProjectConfig.IKConfig.chains(%d)', chainIndex));
    chainNames{chainIndex} = char(chains(chainIndex).name);
    chainJointNames{chainIndex} = chains(chainIndex).joints_name(:).';
    chainBaseLinkNames{chainIndex} = char(chains(chainIndex).base_link_name);
    chainEndEffectorLinkNames{chainIndex} = ...
        char(chains(chainIndex).ee_link_name);
    for jointIndex = 1:numel(chainJointNames{chainIndex})
        axisIndex = find(strcmp(axisJointNames, ...
            chainJointNames{chainIndex}{jointIndex}), 1);
        if isempty(axisIndex)
            error('ControllerModule:ChainJointNotAxis', ...
                'Chain "%s" joint "%s" is not a configured hardware axis.', ...
                chainNames{chainIndex}, ...
                chainJointNames{chainIndex}{jointIndex});
        end
        chainAxisMap(axisIndex, chainIndex) = 1;
    end
end

robotModelMAT = char(RobotModel.outputMAT);
if ~isfile(robotModelMAT)
    error('ControllerModule:RobotModelMATNotFound', ...
        'Robot model MAT-file does not exist: %s', robotModelMAT);
end
savedRobot = load(robotModelMAT, 'RobotModel');
if ~isfield(savedRobot, 'RobotModel') || ...
        ~isstruct(savedRobot.RobotModel) || ...
        ~isfield(savedRobot.RobotModel, 'sourceURDF') || ...
        ~strcmp(char(savedRobot.RobotModel.sourceURDF), ...
        char(RobotModel.sourceURDF))
    error('ControllerModule:RobotModelMATMismatch', ...
        'Robot model MAT-file does not match the active URDF.');
end

IKData = buildDeployableIKData(RobotModel, axesConfig, chains);

ControllerInfo = struct();
ControllerInfo.schemaVersion = uint32(3);
ControllerInfo.sourceURDF = RobotModel.sourceURDF;
ControllerInfo.robotModelMAT = robotModelMAT;
ControllerInfo.axisCount = uint32(axisCount);
ControllerInfo.axisJointNames = axisJointNames;
ControllerInfo.chainCount = uint32(chainCount);
ControllerInfo.chainNames = chainNames;
ControllerInfo.chainJointNames = chainJointNames;
ControllerInfo.chainBaseLinkNames = chainBaseLinkNames;
ControllerInfo.chainEndEffectorLinkNames = chainEndEffectorLinkNames;
ControllerInfo.chainAxisMap = chainAxisMap;
ControllerInfo.poseGoalWidth = uint32(7 * chainCount);
ControllerInfo.planner = config.planner;
ControllerInfo.plannerFile = config.trajectory_files.joint;
ControllerInfo.trajectoryFiles = config.trajectory_files;
ControllerInfo.velocityLimit = double(config.velocity_limit_rad_s(:));
ControllerInfo.cartesianLinearVelocity = ...
    double(config.cartesian_linear_velocity);
ControllerInfo.cartesianAngularVelocity = ...
    double(config.cartesian_angular_velocity_rad_s);
ControllerInfo.Ts = double(ProjectConfig.Ts);
ControllerInfo.commandModes = struct('JointGoal', uint8(1), ...
    'PoseGoalIK', uint8(2), 'CartesianTrajectory', uint8(3));
ControllerInfo.operationModes = ...
    ProjectConfig.HardwareConfig.operation_modes;
ControllerInfo.ikImplementation = 'codegen_damped_least_squares';
ControllerInfo.ikPathJointCount = IKData.pathJointCount;
ControllerInfo.ikPathData = IKData.pathData;
ControllerInfo.ikJointLower = IKData.qLower;
ControllerInfo.ikJointUpper = IKData.qUpper;
ControllerInfo.ikMaxIterations = uint16(60);
ControllerInfo.ikDamping = 0.03;
ControllerInfo.ikPositionTolerance = 5e-4;
ControllerInfo.ikOrientationTolerance = 3e-3;
ControllerInfo.ikMaxJointStep = 0.20;
ControllerInfo.controllerType = 'modular_reference_controller';
ControllerInfo.qReferenceUnit = 'rad';
ControllerInfo.qCommandUnit = 'rad';
ControllerInfo.torqueCommandUnit = 'N*m';
ControllerInfo.systemConfigSignature = ProjectConfig.signature;
end

function IKData = buildDeployableIKData(RobotModel, axesConfig, chains)
% Convert each configured URDF path into fixed-size numeric constants.
joints = RobotModel.JointInfo;
axisJointNames = {axesConfig.joint_name};
axisCount = numel(axisJointNames);
chainCount = numel(chains);
pathIndices = cell(1, chainCount);
maxPathLength = 0;

for chainIndex = 1:chainCount
    currentLink = char(chains(chainIndex).ee_link_name);
    baseLink = char(chains(chainIndex).base_link_name);
    reversed = zeros(1, 0);
    while ~strcmp(currentLink, baseLink)
        jointIndex = find(strcmp({joints.ChildLink}, currentLink), 1);
        if isempty(jointIndex)
            error('ControllerModule:IKBaseNotAncestor', ...
                'Cannot build the URDF path from "%s" to "%s".', ...
                baseLink, char(chains(chainIndex).ee_link_name));
        end
        reversed(end + 1) = jointIndex; %#ok<AGROW>
        currentLink = joints(jointIndex).ParentLink;
    end
    pathIndices{chainIndex} = fliplr(reversed);
    maxPathLength = max(maxPathLength, numel(reversed));
end

pathJointCount = zeros(chainCount, 1);
pathData = zeros(maxPathLength, 11 * chainCount);
qLower = nan(axisCount, 1);
qUpper = nan(axisCount, 1);
for chainIndex = 1:chainCount
    indices = pathIndices{chainIndex};
    pathJointCount(chainIndex) = numel(indices);
    columnOffset = (chainIndex - 1) * 11;
    for pathIndex = 1:numel(indices)
        joint = joints(indices(pathIndex));
        switch lower(char(joint.Type))
            case 'fixed'
                typeCode = 0;
                axisIndex = 0;
                axis = [0 0 0];
            case {'revolute', 'continuous'}
                typeCode = 1;
                axisIndex = find(strcmp(axisJointNames, joint.Name), 1);
                axis = double(joint.Axis(:).');
            case 'prismatic'
                typeCode = 2;
                axisIndex = find(strcmp(axisJointNames, joint.Name), 1);
                axis = double(joint.Axis(:).');
            otherwise
                error('ControllerModule:IKJointType', ...
                    ['Deployable IK supports fixed, revolute, continuous, ' ...
                     'and prismatic joints. Joint "%s" has type "%s".'], ...
                    joint.Name, joint.Type);
        end
        if typeCode ~= 0
            if isempty(axisIndex)
                error('ControllerModule:IKJointNotHardwareAxis', ...
                    'IK path joint "%s" is not a HardwareConfig axis.', ...
                    joint.Name);
            end
            axisNorm = norm(axis);
            if ~isfinite(axisNorm) || axisNorm < 1e-12
                error('ControllerModule:IKJointAxis', ...
                    'IK path joint "%s" has an invalid axis.', joint.Name);
            end
            axis = axis / axisNorm;
            if strcmpi(joint.Type, 'continuous')
                qLower(axisIndex) = -inf;
                qUpper(axisIndex) = inf;
            else
                qLower(axisIndex) = double(joint.LowerLimit);
                qUpper(axisIndex) = double(joint.UpperLimit);
            end
        end
        pathData(pathIndex, columnOffset + (1:11)) = [ ...
            typeCode, axisIndex, double(joint.OriginXYZ(:).'), ...
            double(joint.OriginRPY(:).'), axis];
    end
end
if any(isnan(qLower)) || any(isnan(qUpper))
    missing = axisJointNames(isnan(qLower) | isnan(qUpper));
    error('ControllerModule:IKJointLimitMissing', ...
        ['Every deployable IK axis must have finite URDF limits or be a ' ...
         'continuous joint. Missing: %s.'], strjoin(missing, ', '));
end

IKData = struct();
IKData.pathJointCount = pathJointCount;
IKData.pathData = pathData;
IKData.qLower = qLower;
IKData.qUpper = qUpper;
end

function synchronizeController(modelName, ControllerInfo, ProjectConfig)
if ~bdIsLoaded(modelName)
    error('ControllerModule:ModelNotLoaded', ...
        'The Simulink model "%s" must be loaded.', modelName);
end

controllerPath = [modelName '/Controller'];
generatorVersion = uint32(8);
savedLayout = emptyBlockLayout();
if getSimulinkBlockHandle(controllerPath) == -1
    add_block('built-in/Subsystem', controllerPath, ...
        'Position', [820 410 1110 650]);
else
    metadata = get_param(controllerPath, 'UserData');
    if isGeneratedController(metadata)
        if controllerIsCurrent(metadata, ControllerInfo, ...
                ProjectConfig, generatorVersion)
            refreshControllerParameters(controllerPath, ControllerInfo);
            connectControllerTopology(modelName);
            fprintf('Controller already matches SystemConfig; topology unchanged.\n');
            return;
        end
        if controllerConfigurationMatches(metadata, ControllerInfo, ...
                ProjectConfig) && isfield(metadata, 'GeneratorVersion') && ...
                metadata.GeneratorVersion == uint32(4)
            upgradeIkSolverBlock(controllerPath, ControllerInfo);
            upgradeControllerSafetyEnable(controllerPath);
            refreshControllerParameters(controllerPath, ControllerInfo);
            metadata.GeneratorVersion = generatorVersion;
            metadata.ControllerInfo = ControllerInfo;
            set_param(controllerPath, 'UserData', metadata, ...
                'UserDataPersistent', 'on');
            connectControllerTopology(modelName);
            fprintf(['Controller IK upgraded in place to the deployable ' ...
                'numeric solver; other Controller blocks were unchanged.\n']);
            return;
        end
        if controllerStructureMatches(metadata, ControllerInfo) && ...
                isfield(metadata, 'GeneratorVersion') && ...
                any(metadata.GeneratorVersion == uint32([5 6 7 8]))
            upgradeControllerSafetyEnable(controllerPath);
            upgradeTimedPlanner(controllerPath, ControllerInfo);
            refreshControllerParameters(controllerPath, ControllerInfo);
            metadata.GeneratorVersion = generatorVersion;
            metadata.SystemConfigSignature = ProjectConfig.signature;
            metadata.ControllerInfo = ControllerInfo;
            set_param(controllerPath, 'UserData', metadata, ...
                'UserDataPersistent', 'on');
            connectControllerTopology(modelName);
            fprintf(['Controller safety-enable input added or refreshed ' ...
                'in place; existing block positions were unchanged.\n']);
            return;
        end
        savedLayout = captureBlockLayout(controllerPath);
        clearSubsystem(controllerPath);
    elseif subsystemHasContent(controllerPath)
        error('ControllerModule:ExistingController', ...
            ['A non-generated, non-empty Controller subsystem exists. ' ...
             'It was not modified.']);
    end
end

axisCount = double(ControllerInfo.axisCount);
set_param(controllerPath, ...
    'BackgroundColor', 'lightBlue', ...
    'FontWeight', 'bold', ...
    'Description', sprintf([ ...
        'R2018a modular controller. Internal references are ' ...
        'q_ref/dq_ref/ddq_ref; external outputs are q_cmd/tau_cmd. ' ...
        'Axis count: %d.'], axisCount));

inputNames = {'q_goal', 'pose_goal', 'q_real', 'dq_real', ...
    'ddq_real', 'tau_real', 'run_mode', 'operation_mode', ...
    'command_mode', 'chain_selection', 'controller_enable', 'apply_sequence'};
inputWidths = [axisCount, double(ControllerInfo.poseGoalWidth), ...
    axisCount, axisCount, axisCount, axisCount, 1, 1, 1, 1, 1, 1];
for inputIndex = 1:numel(inputNames)
    y = 35 + (inputIndex - 1) * 47;
    add_block('simulink/Sources/In1', ...
        [controllerPath '/' inputNames{inputIndex}], ...
        'Port', num2str(inputIndex), ...
        'PortDimensions', num2str(inputWidths(inputIndex)), ...
        'Position', [35 y 65 y+20]);
end

trajectoryPath = [controllerPath '/Trajectory Generator'];
add_block('built-in/Subsystem', trajectoryPath, ...
    'Position', [245 45 500 270]);
buildTrajectoryGenerator(trajectoryPath, ControllerInfo);

kinematicsPath = [controllerPath '/Kinematics'];
add_block('built-in/Subsystem', kinematicsPath, ...
    'Position', [245 315 500 450]);
buildKinematics(kinematicsPath, ControllerInfo);

controlLawPath = [controllerPath '/Control Law'];
add_block('built-in/Subsystem', controlLawPath, ...
    'Position', [525 230 735 455]);
buildControlLaw(controlLawPath, ControllerInfo);

add_block('simulink/Sinks/Out1', [controllerPath '/q_cmd'], ...
    'Port', '1', 'Position', [650 70 680 90]);
add_block('simulink/Sinks/Out1', [controllerPath '/tau_cmd'], ...
    'Port', '2', 'Position', [650 150 680 170]);
add_block('simulink/Sinks/Out1', [controllerPath '/operation_mode_cmd'], ...
    'Port', '3', 'Position', [1280 630 1310 650]);

add_line(controllerPath, 'q_goal/1', ...
    'Trajectory Generator/1', 'autorouting', 'on');
add_line(controllerPath, 'pose_goal/1', ...
    'Kinematics/1', 'autorouting', 'on');
add_line(controllerPath, 'q_real/1', ...
    'Kinematics/2', 'autorouting', 'on');
add_line(controllerPath, 'command_mode/1', ...
    'Kinematics/3', 'autorouting', 'on');
add_line(controllerPath, 'chain_selection/1', ...
    'Kinematics/4', 'autorouting', 'on');
add_line(controllerPath, 'Kinematics/1', ...
    'Trajectory Generator/2', 'autorouting', 'on');
add_line(controllerPath, 'q_real/1', ...
    'Trajectory Generator/3', 'autorouting', 'on');
add_line(controllerPath, 'dq_real/1', ...
    'Trajectory Generator/4', 'autorouting', 'on');
add_line(controllerPath, 'command_mode/1', ...
    'Trajectory Generator/5', 'autorouting', 'on');
add_line(controllerPath, 'chain_selection/1', ...
    'Trajectory Generator/6', 'autorouting', 'on');
connectBlockPortsIfMissing(controllerPath, [controllerPath '/apply_sequence'], ...
    1, trajectoryPath, 7);
connectBlockPortsIfMissing(controllerPath, [controllerPath '/controller_enable'], ...
    1, trajectoryPath, 8);

add_line(controllerPath, 'Trajectory Generator/1', ...
    'Control Law/1', 'autorouting', 'on');
add_line(controllerPath, 'Trajectory Generator/2', ...
    'Control Law/2', 'autorouting', 'on');
add_line(controllerPath, 'Trajectory Generator/3', ...
    'Control Law/3', 'autorouting', 'on');
add_line(controllerPath, 'q_real/1', ...
    'Control Law/4', 'autorouting', 'on');
add_line(controllerPath, 'dq_real/1', ...
    'Control Law/5', 'autorouting', 'on');
add_line(controllerPath, 'ddq_real/1', ...
    'Control Law/6', 'autorouting', 'on');
add_line(controllerPath, 'tau_real/1', ...
    'Control Law/7', 'autorouting', 'on');
add_line(controllerPath, 'run_mode/1', ...
    'Control Law/8', 'autorouting', 'on');
add_line(controllerPath, 'operation_mode/1', ...
    'Control Law/9', 'autorouting', 'on');
add_line(controllerPath, 'controller_enable/1', ...
    'Control Law/10', 'autorouting', 'on');
add_line(controllerPath, 'apply_sequence/1', 'Control Law/11');
add_line(controllerPath, 'Control Law/1', ...
    'q_cmd/1', 'autorouting', 'on');
add_line(controllerPath, 'Control Law/2', ...
    'tau_cmd/1', 'autorouting', 'on');
add_line(controllerPath, 'Control Law/3', 'operation_mode_cmd/1');

annotationHandle = Simulink.Annotation(controllerPath, sprintf([ ...
    'Mode 1 active path: q_goal -> Trajectory Generator -> ' ...
    'q_ref/dq_ref/ddq_ref -> Control Law -> q_cmd/tau_cmd\n' ...
    'Mode 2 active path: pose_goal -> deployable IK -> Trajectory Generator\n' ...
    'Mode 3 continuous Cartesian sampler will be added later\n' ...
    'FK is intentionally empty in this phase\n' ...
    'Selected chain only; unselected axes hold q_real\n' ...
    'Robot model MAT: %s'], ControllerInfo.robotModelMAT));
annotationHandle.Position = [760 260 1160 430];

restoreBlockLayout(controllerPath, savedLayout);

metadata = struct();
metadata.GeneratedBy = 'ControllerModule';
metadata.GeneratorVersion = generatorVersion;
metadata.SourceURDF = ControllerInfo.sourceURDF;
metadata.RobotModelMAT = ControllerInfo.robotModelMAT;
metadata.AxisJointNames = ControllerInfo.axisJointNames;
metadata.ChainNames = ControllerInfo.chainNames;
metadata.SystemConfigSignature = ProjectConfig.signature;
metadata.ControllerInfo = ControllerInfo;
set_param(controllerPath, 'UserData', metadata, ...
    'UserDataPersistent', 'on');

connectControllerTopology(modelName);
fprintf(['Controller synchronized: internal q_ref/dq_ref/ddq_ref and ' ...
    'external q_cmd/tau_cmd for %d axis/axes.\n'], axisCount);
end

function buildTrajectoryGenerator(trajectoryPath, ControllerInfo)
axisCount = double(ControllerInfo.axisCount);
axisCountText = num2str(axisCount);
inputNames = {'q_goal', 'q_goal_ik', 'q_real', 'dq_real', ...
    'command_mode', 'chain_selection', 'apply_sequence', 'controller_enable'};
inputWidths = [axisCount, axisCount, axisCount, axisCount, 1, 1, 1, 1];
for inputIndex = 1:numel(inputNames)
    y = 35 + (inputIndex - 1) * 53;
    add_block('simulink/Sources/In1', ...
        [trajectoryPath '/' inputNames{inputIndex}], ...
        'Port', num2str(inputIndex), ...
        'PortDimensions', num2str(inputWidths(inputIndex)), ...
        'Position', [25 y 55 y+20]);
end

add_block('simulink/Sources/Constant', ...
    [trajectoryPath '/Joint Velocity Limit'], ...
    'Value', 'ControllerConfig.velocity_limit_rad_s', ...
    'OutDataTypeStr', 'double', ...
    'Position', [95 365 250 395]);
add_block('simulink/Sources/Constant', [trajectoryPath '/Ts'], ...
    'Value', 'Ts', ...
    'OutDataTypeStr', 'double', ...
    'Position', [95 420 250 450]);
add_block('simulink/Sources/Constant', ...
    [trajectoryPath '/Chain Axis Map'], ...
    'Value', matrixExpression(ControllerInfo.chainAxisMap), ...
    'OutDataTypeStr', 'double', ...
    'Position', [95 475 250 505]);

plannerPath = [trajectoryPath '/Joint Linear Planner'];
add_block('simulink/User-Defined Functions/MATLAB Function', ...
    plannerPath, 'Position', [315 65 580 250]);
root = sfroot;
chart = root.find('-isa', 'Stateflow.EMChart', 'Path', plannerPath);
if numel(chart) ~= 1
    error('ControllerModule:PlannerChart', ...
        'Unable to locate the generated Joint Linear Planner chart.');
end
chart.Script = plannerWrapperScript(ControllerInfo.plannerFile);

outputNames = {'q_ref', 'dq_ref', 'ddq_ref'};
for outputIndex = 1:numel(outputNames)
    y = 80 + (outputIndex - 1) * 75;
    add_block('simulink/Sinks/Out1', ...
        [trajectoryPath '/' outputNames{outputIndex}], ...
        'Port', num2str(outputIndex), ...
        'Position', [670 y 700 y+20]);
    add_line(trajectoryPath, ...
        sprintf('Joint Linear Planner/%d', outputIndex), ...
        [outputNames{outputIndex} '/1'], 'autorouting', 'on');
end

for inputIndex = 1:6
    add_line(trajectoryPath, sprintf('%s/1', inputNames{inputIndex}), ...
        sprintf('Joint Linear Planner/%d', inputIndex), ...
        'autorouting', 'on');
end
add_line(trajectoryPath, 'Joint Velocity Limit/1', ...
    'Joint Linear Planner/7', 'autorouting', 'on');
add_line(trajectoryPath, 'Ts/1', ...
    'Joint Linear Planner/8', 'autorouting', 'on');
add_line(trajectoryPath, 'Chain Axis Map/1', ...
    'Joint Linear Planner/9', 'autorouting', 'on');
add_line(trajectoryPath,'apply_sequence/1','Joint Linear Planner/10');
add_line(trajectoryPath,'controller_enable/1','Joint Linear Planner/11');
end

function buildKinematics(kinematicsPath, ControllerInfo)
axisCountText = num2str(double(ControllerInfo.axisCount));
poseWidthText = num2str(double(ControllerInfo.poseGoalWidth));
inputNames = {'pose_goal', 'q_real', 'command_mode', 'chain_selection'};
inputWidths = {poseWidthText, axisCountText, '1', '1'};
for inputIndex = 1:numel(inputNames)
    y = 35 + (inputIndex - 1) * 60;
    add_block('simulink/Sources/In1', ...
        [kinematicsPath '/' inputNames{inputIndex}], ...
        'Port', num2str(inputIndex), ...
        'PortDimensions', inputWidths{inputIndex}, ...
        'Position', [30 y 60 y+20]);
end

ikPath = [kinematicsPath '/IK'];
add_block('built-in/Subsystem', ikPath, ...
    'Position', [250 35 450 180]);
for inputIndex = 1:numel(inputNames)
    y = 25 + (inputIndex - 1) * 42;
    add_block('simulink/Sources/In1', ...
        [ikPath '/' inputNames{inputIndex}], ...
        'Port', num2str(inputIndex), ...
        'PortDimensions', inputWidths{inputIndex}, ...
        'Position', [25 y 55 y+20]);
end
add_block('simulink/Signal Routing/Mux', [ikPath '/Pack IK Inputs'], ...
    'Inputs', '4', 'Position', [115 35 120 170]);
add_block('simulink/Signal Attributes/Data Type Conversion', ...
    [ikPath '/Command Mode to double'], ...
    'OutDataTypeStr', 'double', ...
    'Position', [75 110 105 130]);
add_block('simulink/Signal Attributes/Data Type Conversion', ...
    [ikPath '/Chain Selection to double'], ...
    'OutDataTypeStr', 'double', ...
    'Position', [75 150 105 170]);
solverPath = [ikPath '/IK Solver'];
add_block('simulink/User-Defined Functions/MATLAB Function', ...
    solverPath, 'Position', [190 75 330 115]);
root = sfroot;
chart = root.find('-isa', 'Stateflow.EMChart', 'Path', solverPath);
if numel(chart) ~= 1
    error('ControllerModule:IKChart', ...
        'Unable to locate the generated deployable IK chart.');
end
chart.Script = ikWrapperScript(ControllerInfo);
add_block('simulink/Sinks/Out1', [ikPath '/q_goal_ik'], ...
    'Port', '1', 'Position', [385 85 415 105]);
add_line(ikPath, 'pose_goal/1', 'Pack IK Inputs/1', ...
    'autorouting', 'on');
add_line(ikPath, 'q_real/1', 'Pack IK Inputs/2', ...
    'autorouting', 'on');
add_line(ikPath, 'command_mode/1', 'Command Mode to double/1', ...
    'autorouting', 'on');
add_line(ikPath, 'Command Mode to double/1', 'Pack IK Inputs/3', ...
    'autorouting', 'on');
add_line(ikPath, 'chain_selection/1', 'Chain Selection to double/1', ...
    'autorouting', 'on');
add_line(ikPath, 'Chain Selection to double/1', 'Pack IK Inputs/4', ...
    'autorouting', 'on');
add_line(ikPath, 'Pack IK Inputs/1', 'IK Solver/1', ...
    'autorouting', 'on');
add_line(ikPath, 'IK Solver/1', 'q_goal_ik/1', ...
    'autorouting', 'on');

fkPath = [kinematicsPath '/FK'];
add_block('built-in/Subsystem', fkPath, ...
    'Position', [250 220 450 285]);
add_block('simulink/Sources/In1', [fkPath '/q_real'], ...
    'Port', '1', 'PortDimensions', axisCountText, ...
    'Position', [30 35 60 55]);
add_block('simulink/Sinks/Terminator', [fkPath '/Reserved q_real'], ...
    'Position', [155 35 175 55]);
add_line(fkPath, 'q_real/1', 'Reserved q_real/1', ...
    'autorouting', 'on');

add_block('simulink/Sinks/Out1', [kinematicsPath '/q_goal_ik'], ...
    'Port', '1', 'Position', [540 80 570 100]);
for inputIndex = 1:numel(inputNames)
    add_line(kinematicsPath, sprintf('%s/1', inputNames{inputIndex}), ...
        sprintf('IK/%d', inputIndex), 'autorouting', 'on');
end
add_line(kinematicsPath, 'q_real/1', 'FK/1', 'autorouting', 'on');
add_line(kinematicsPath, 'IK/1', 'q_goal_ik/1', 'autorouting', 'on');
end

function upgradeIkSolverBlock(controllerPath, ControllerInfo)
% Replace only the interpreted IK block, preserving the surrounding model.
ikPath = [controllerPath '/Kinematics/IK'];
solverPath = [ikPath '/IK Solver'];
position = [190 75 330 115];
inputPoints = [];
outputPoints = [];
if getSimulinkBlockHandle(solverPath) ~= -1
    position = get_param(solverPath, 'Position');
    ports = get_param(solverPath, 'PortHandles');
    if ~isempty(ports.Inport)
        lineHandle = get_param(ports.Inport(1), 'Line');
        if lineHandle ~= -1
            inputPoints = get_param(lineHandle, 'Points');
            delete_line(lineHandle);
        end
    end
    if ~isempty(ports.Outport)
        lineHandle = get_param(ports.Outport(1), 'Line');
        if lineHandle ~= -1
            outputPoints = get_param(lineHandle, 'Points');
            delete_line(lineHandle);
        end
    end
    delete_block(solverPath);
end

add_block('simulink/User-Defined Functions/MATLAB Function', ...
    solverPath, 'Position', position);
root = sfroot;
chart = root.find('-isa', 'Stateflow.EMChart', 'Path', solverPath);
if numel(chart) ~= 1
    error('ControllerModule:IKUpgradeChart', ...
        'Unable to create the deployable IK MATLAB Function block.');
end
chart.Script = ikWrapperScript(ControllerInfo);

muxPorts = get_param([ikPath '/Pack IK Inputs'], 'PortHandles');
solverPorts = get_param(solverPath, 'PortHandles');
outputPorts = get_param([ikPath '/q_goal_ik'], 'PortHandles');
inputLine = add_line(ikPath, muxPorts.Outport(1), solverPorts.Inport(1));
outputLine = add_line(ikPath, solverPorts.Outport(1), outputPorts.Inport(1));
try
    if ~isempty(inputPoints)
        set_param(inputLine, 'Points', inputPoints);
    end
    if ~isempty(outputPoints)
        set_param(outputLine, 'Points', outputPoints);
    end
catch
    % The solver keeps the same position, so default straight lines remain
    % local even if this R2018a build rejects restoring saved bend points.
end
end

function buildControlLaw(controlLawPath, ControllerInfo)
axisCount = double(ControllerInfo.axisCount);
axisCountText = num2str(axisCount);
inputNames = {'q_ref', 'dq_ref', 'ddq_ref', 'q_real', 'dq_real', ...
    'ddq_real', 'tau_real', 'run_mode', 'operation_mode', ...
    'controller_enable', 'apply_sequence'};
inputWidths = [repmat(axisCount, 1, 7), 1, 1, 1, 1];
for inputIndex = 1:numel(inputNames)
    y = 25 + (inputIndex - 1) * 42;
    add_block('simulink/Sources/In1', ...
        [controlLawPath '/' inputNames{inputIndex}], ...
        'Port', num2str(inputIndex), ...
        'PortDimensions', num2str(inputWidths(inputIndex)), ...
        'Position', [25 y 55 y+20]);
end

lawPath = [controlLawPath '/Command Law'];
add_block('simulink/User-Defined Functions/MATLAB Function', ...
    lawPath, 'Position', [250 70 500 280]);
root = sfroot;
chart = root.find('-isa', 'Stateflow.EMChart', 'Path', lawPath);
if numel(chart) ~= 1
    error('ControllerModule:ControlLawChart', ...
        'Unable to locate the generated Command Law chart.');
end
chart.Script = controlLawWrapperScript();

add_block('simulink/Sinks/Out1', [controlLawPath '/q_cmd'], ...
    'Port', '1', 'Position', [610 110 640 130]);
add_block('simulink/Sinks/Out1', [controlLawPath '/tau_cmd'], ...
    'Port', '2', 'Position', [610 210 640 230]);
add_block('simulink/Sinks/Out1', [controlLawPath '/operation_mode_cmd'], ...
    'Port', '3', 'Position', [610 420 640 440]);
for inputIndex = 1:numel(inputNames)
    add_line(controlLawPath, sprintf('%s/1', inputNames{inputIndex}), ...
        sprintf('Command Law/%d', inputIndex), 'autorouting', 'on');
end
add_line(controlLawPath, 'Command Law/1', 'q_cmd/1', ...
    'autorouting', 'on');
add_line(controlLawPath, 'Command Law/2', 'tau_cmd/1', ...
    'autorouting', 'on');
add_line(controlLawPath, 'Command Law/3', 'operation_mode_cmd/1');
end

function connectControllerTopology(modelName)
controllerPath = [modelName '/Controller'];
applicationPath = [modelName '/Application'];
simulationPath = [modelName '/Simulation'];
requiredPaths = {controllerPath, applicationPath};
for pathIndex = 1:numel(requiredPaths)
    if getSimulinkBlockHandle(requiredPaths{pathIndex}) == -1
        error('ControllerModule:RequiredBlockMissing', ...
            'Required block does not exist: %s', requiredPaths{pathIndex});
    end
end

connectRootPort(modelName, applicationPath, 1, ...
    controllerPath, 1, 'q_goal');
connectRootPort(modelName, applicationPath, 2, ...
    controllerPath, 2, 'pose_goal');
connectRootPort(modelName, applicationPath, 3, ...
    controllerPath, 7, 'run_mode');
connectRootPort(modelName, applicationPath, 4, ...
    controllerPath, 8, 'operation_mode');
connectRootPort(modelName, applicationPath, 5, ...
    controllerPath, 9, 'command_mode');
connectRootPort(modelName, applicationPath, 6, ...
    controllerPath, 10, 'chain_selection');
connectRootPort(modelName, applicationPath, 7, ...
    controllerPath, 12, 'apply_sequence');

variantPaths = {[modelName '/Variant q_cmd'], ...
    [modelName '/Variant tau_cmd'], [modelName '/Variant q_real'], ...
    [modelName '/Variant dq_real'], [modelName '/Variant ddq_real'], ...
    [modelName '/Variant tau_real']};
hasVariantRouting = true;
for variantIndex = 1:numel(variantPaths)
    hasVariantRouting = hasVariantRouting && ...
        getSimulinkBlockHandle(variantPaths{variantIndex}) ~= -1;
end
if hasVariantRouting
    % InterfaceModule owns command/feedback routing once variants exist.
    return;
end
if getSimulinkBlockHandle(simulationPath) == -1
    error('ControllerModule:RequiredBlockMissing', ...
        'Required root block does not exist: %s', simulationPath);
end
connectRootPort(modelName, simulationPath, 1, ...
    controllerPath, 3, 'q_real');
connectRootPort(modelName, simulationPath, 2, ...
    controllerPath, 4, 'dq_real');
connectRootPort(modelName, simulationPath, 3, ...
    controllerPath, 5, 'ddq_real');
connectRootPort(modelName, simulationPath, 4, ...
    controllerPath, 6, 'tau_real');
connectRootPort(modelName, controllerPath, 1, simulationPath, 1, 'q_cmd');
connectRootPort(modelName, controllerPath, 2, simulationPath, 2, 'tau_cmd');
end

function script = plannerWrapperScript(plannerFile)
[~, plannerName, extension] = fileparts(char(plannerFile));
if ~isvarname(plannerName) || ~strcmp(extension, '.m')
    error('ControllerModule:JointTrajectoryFileName', 'Invalid joint trajectory filename.');
end
lines = { ...
    'function [q_ref,dq_ref,ddq_ref] = GenerateReferences(q_goal,q_goal_ik,q_real,dq_real,command_mode,chain_selection,velocity_limit,Ts,chain_axis_map,apply_sequence,controller_enable)' ...
    '%#codegen' ...
    ['[q_ref,dq_ref,ddq_ref] = ' plannerName '(q_goal,q_goal_ik,q_real,dq_real,velocity_limit,Ts,command_mode,chain_selection,chain_axis_map,apply_sequence,controller_enable);'] ...
    'end'};
script = sprintf('%s\n', lines{:});
end

function selectJointTrajectoryFunction(modelName, plannerFile)
% Only select the joint algorithm. Cartesian/excitation remain reserved.
% The existing chart interface, blocks and lines are never rebuilt here.
if ~bdIsLoaded(modelName)
    return;
end
path = [modelName '/Controller/Trajectory Generator/Joint Linear Planner'];
if getSimulinkBlockHandle(path) == -1
    return;
end
root = sfroot;
chart = root.find('-isa', 'Stateflow.EMChart', 'Path', path);
if numel(chart) ~= 1
    error('ControllerModule:PlannerChart', 'Unable to locate the joint planner chart.');
end
newScript = plannerWrapperScript(plannerFile);
if strcmp(chart.Script, newScript)
    return;
end
if any(strcmp(get_param(modelName, 'SimulationStatus'), ...
        {'running', 'paused', 'terminating'}))
    warning('ControllerModule:JointTrajectoryChangeDeferred', ...
        'Stop the current run; the joint planner change applies at the next initialization.');
    return;
end
chart.Script = newScript;
fprintf('Joint trajectory selected: %s; existing interface and wiring unchanged.\n', plannerFile);
end

function script = ikWrapperScript(ControllerInfo)
lines = { ...
    'function q_goal = SolveIK(packedInput)' ...
    '%#codegen' ...
    ['pathJointCount = ' columnVectorExpression( ...
        ControllerInfo.ikPathJointCount) ';'] ...
    ['pathData = ' matrixExpression(ControllerInfo.ikPathData) ';'] ...
    ['qLower = ' columnVectorExpression(ControllerInfo.ikJointLower) ';'] ...
    ['qUpper = ' columnVectorExpression(ControllerInfo.ikJointUpper) ';'] ...
    ['q_goal = IKSolver(packedInput, pathJointCount, pathData, ' ...
        'qLower, qUpper, ' ...
        numberText(ControllerInfo.ikMaxIterations) ', ' ...
        numberText(ControllerInfo.ikDamping) ', ' ...
        numberText(ControllerInfo.ikPositionTolerance) ', ' ...
        numberText(ControllerInfo.ikOrientationTolerance) ', ' ...
        numberText(ControllerInfo.ikMaxJointStep) ');'] ...
    'end'};
script = sprintf('%s\n', lines{:});
end

function script = controlLawWrapperScript()
lines = { ...
    'function [q_cmd,tau_cmd,operation_mode_cmd] = MakeCommands(q_ref,dq_ref,ddq_ref,q_real,dq_real,ddq_real,tau_real,run_mode,operation_mode,controller_enable,apply_sequence,cst_selection,mode_real,CstParameters,CstSettings,CstReady,InertialParameters,GravityAxisOrder,Ts)' ...
    '%#codegen' ...
    '[gModel,gValid] = GravityCompensation(q_real(GravityAxisOrder),InertialParameters);' ...
    'g = zeros(size(q_real)); g(GravityAxisOrder) = gModel;' ...
    '[q_cmd,tau_cmd,operation_mode_cmd] = ControlLawStep(q_ref,dq_ref,ddq_ref,q_real,dq_real,ddq_real,tau_real,run_mode,operation_mode,controller_enable,apply_sequence,cst_selection,mode_real,g,gValid && CstReady,CstParameters,CstSettings,Ts);' ...
    'end'};
script = sprintf('%s\n', lines{:});
end

function upgradeCstPath(modelName, info)
% Explicit incremental edit; never called from load/update callbacks.
path = [modelName '/Controller'];
law = [path '/Control Law'];
chartPath = [law '/Command Law'];
root = sfroot;
chart = root.find('-isa','Stateflow.EMChart','Path',chartPath);
if numel(chart) ~= 1, error('ControllerModule:CstChart','Missing Command Law.'); end
chart.Script = controlLawWrapperScript();
parameters = {'CstParameters','CstSettings','CstReady', ...
    'InertialParameters','GravityAxisOrder','Ts'};
for k=1:numel(parameters)
    data = chart.find('-isa','Stateflow.Data','Name',parameters{k});
    if isempty(data), data = Stateflow.Data(chart); data.Name = parameters{k}; end
    data.Scope = 'Parameter';
    data.Props.Array.Size=mat2str(size(evalin('base',parameters{k})));
    if strcmp(parameters{k},'InertialParameters'), data.Props.Array.Size='-1'; end
    data.Tunable=false;
    if strcmp(parameters{k},'CstReady'), data.DataType='boolean'; else, data.DataType='double'; end
end
outputs={'q_cmd','tau_cmd','operation_mode_cmd'};
for j=1:3
    data=chart.find('-isa','Stateflow.Data','Name',outputs{j});
    data.Props.Array.Size=sprintf('[%d 1]',info.axisCount);
    if j==3, data.DataType='int8'; else, data.DataType='double'; end
end
retired=chart.find('-isa','Stateflow.Data','Name','GravityParameters');
if ~isempty(retired), delete(retired); end
vectors={'q_ref','dq_ref','ddq_ref','q_real','dq_real','ddq_real','tau_real'};
for j=1:numel(vectors)
    data=chart.find('-isa','Stateflow.Data','Name',vectors{j});
    data.Props.Array.Size=sprintf('[%d 1]',info.axisCount); data.DataType='double';
end
names = {'cst_selection','mode_real'};
for k=1:2
    data = chart.find('-isa','Stateflow.Data','Name',names{k});
    if isempty(data), data=Stateflow.Data(chart); data.Name=names{k}; end
    data.Scope='Input'; data.Port=11+k;
    data.Props.Array.Size=sprintf('[%d 1]',info.axisCount);
    if k==1, data.DataType='boolean'; else, data.DataType='int8'; end
    input = [path '/' names{k}];
    if getSimulinkBlockHandle(input) == -1
        add_block('simulink/Sources/In1',input,'Port',num2str(12+k), ...
            'PortDimensions',num2str(info.axisCount),'Position',[25 800+45*k 55 820+45*k]);
    end
    inputLaw = [law '/' names{k}];
    if getSimulinkBlockHandle(inputLaw) == -1
        add_block('simulink/Sources/In1',inputLaw,'Port',num2str(11+k), ...
            'PortDimensions',num2str(info.axisCount),'Position',[25 550+45*k 55 570+45*k]);
    end
    connectBlockPortsIfMissing(path,input,1,law,11+k);
    connectBlockPortsIfMissing(law,inputLaw,1,chartPath,11+k);
end
connectBlockPortsIfMissing(modelName,[modelName '/Application'],9,path,13);
metadata = get_param(path,'UserData');
metadata.CstInterfaceVersion = uint32(1);
metadata.ControllerInfo = info;
set_param(path,'UserData',metadata,'UserDataPersistent','on');
end

function upgradeControllerSafetyEnable(controllerPath)
enablePath = [controllerPath '/controller_enable'];
if getSimulinkBlockHandle(enablePath) == -1
    add_block('simulink/Sources/In1', enablePath, ...
        'Port', '11', 'PortDimensions', '1', ...
        'Position', [810 600 840 620]);
else
    set_param(enablePath, 'Port', '11', 'PortDimensions', '1');
end
applyPath = [controllerPath '/apply_sequence'];
if getSimulinkBlockHandle(applyPath) == -1
    add_block('simulink/Sources/In1', applyPath, 'Port', '12', ...
        'PortDimensions', '1', 'Position', [810 650 840 670]);
end

controlLawPath = [controllerPath '/Control Law'];
controlEnablePath = [controlLawPath '/controller_enable'];
if getSimulinkBlockHandle(controlEnablePath) == -1
    add_block('simulink/Sources/In1', controlEnablePath, ...
        'Port', '10', 'PortDimensions', '1', ...
        'Position', [25 405 55 425]);
else
    set_param(controlEnablePath, 'Port', '10', 'PortDimensions', '1');
end
controlApplyPath = [controlLawPath '/apply_sequence'];
if getSimulinkBlockHandle(controlApplyPath) == -1
    add_block('simulink/Sources/In1', controlApplyPath, 'Port', '11', ...
        'PortDimensions', '1', 'Position', [25 450 55 470]);
end
modePath = [controllerPath '/operation_mode_cmd'];
if getSimulinkBlockHandle(modePath) == -1
    add_block('simulink/Sinks/Out1', modePath, 'Port', '3', ...
        'Position', [1280 630 1310 650]);
end
controlModePath = [controlLawPath '/operation_mode_cmd'];
if getSimulinkBlockHandle(controlModePath) == -1
    add_block('simulink/Sinks/Out1', controlModePath, 'Port', '3', ...
        'Position', [610 420 640 440]);
end

lawPath = [controlLawPath '/Command Law'];
root = sfroot;
chart = root.find('-isa', 'Stateflow.EMChart', 'Path', lawPath);
if numel(chart) ~= 1
    error('ControllerModule:ControlLawUpgradeChart', ...
        'Unable to locate the Command Law chart during safety upgrade.');
end
chart.Script = controlLawWrapperScript();

connectBlockPortsIfMissing(controllerPath, enablePath, 1, ...
    controlLawPath, 10);
connectBlockPortsIfMissing(controlLawPath, controlEnablePath, 1, ...
    lawPath, 10);
connectBlockPortsIfMissing(controllerPath, applyPath, 1, controlLawPath, 11);
connectBlockPortsIfMissing(controlLawPath, controlApplyPath, 1, lawPath, 11);
connectBlockPortsIfMissing(controlLawPath, lawPath, 3, controlModePath, 1);
connectBlockPortsIfMissing(controllerPath, controlLawPath, 3, modePath, 1);
end

function upgradeTimedPlanner(controllerPath, ControllerInfo)
% Explicit in-place upgrade only. Never called by model load callbacks.
path = [controllerPath '/Trajectory Generator'];
names = {'apply_sequence','controller_enable'};
for k=1:2
    inport = [path '/' names{k}];
    if getSimulinkBlockHandle(inport) == -1
        y = 560 + 55*(k-1);
        add_block('simulink/Sources/In1',inport,'Port',num2str(6+k), ...
            'PortDimensions','1','Position',[25 y 55 y+20]);
    end
end
selectJointTrajectoryFunction(bdroot(controllerPath),ControllerInfo.plannerFile);
for k=1:2
    connectBlockPortsIfMissing(path,[path '/' names{k}],1, ...
        [path '/Joint Linear Planner'],9+k);
    connectBlockPortsIfMissing(controllerPath,[controllerPath '/' names{k}], ...
        1,path,6+k);
end
end

function refreshControllerParameters(controllerPath, ControllerInfo)
selectJointTrajectoryFunction(bdroot(controllerPath), ControllerInfo.plannerFile);
velocityPath = [controllerPath '/Trajectory Generator/Joint Velocity Limit'];
sampleTimePath = [controllerPath '/Trajectory Generator/Ts'];
chainMapPath = [controllerPath '/Trajectory Generator/Chain Axis Map'];
if getSimulinkBlockHandle(velocityPath) ~= -1
    set_param(velocityPath, 'Value', 'ControllerConfig.velocity_limit_rad_s');
end
if getSimulinkBlockHandle(sampleTimePath) ~= -1
    set_param(sampleTimePath, 'Value', 'Ts');
end
if getSimulinkBlockHandle(chainMapPath) ~= -1
    set_param(chainMapPath, 'Value', ...
        matrixExpression(ControllerInfo.chainAxisMap));
end
ikPath = [controllerPath '/Kinematics/IK/IK Solver'];
if getSimulinkBlockHandle(ikPath) ~= -1
    root=sfroot;
    chart=root.find('-isa','Stateflow.EMChart','Path',ikPath);
    if numel(chart)==1
        script=ikWrapperScript(ControllerInfo);
        if ~strcmp(chart.Script,script), chart.Script=script; end
    end
end
end

function connectBlockPortsIfMissing(parentPath, sourcePath, sourceIndex, ...
        destinationPath, destinationIndex)
sourcePorts = get_param(sourcePath, 'PortHandles');
destinationPorts = get_param(destinationPath, 'PortHandles');
sourcePort = sourcePorts.Outport(sourceIndex);
destinationPort = destinationPorts.Inport(destinationIndex);
incomingLine = get_param(destinationPort, 'Line');
if incomingLine == -1
    add_line(parentPath, sourcePort, destinationPort);
    return;
end
if get_param(incomingLine, 'SrcPortHandle') ~= sourcePort
    error('ControllerModule:SafetyEnableDestinationOccupied', ...
        'The controller-enable destination is already connected.');
end
end

function connectRootPort(modelName, sourcePath, sourcePort, ...
        destinationPath, destinationPort, signalName)
removeDanglingSignalLines(modelName, signalName);
sourceHandles = get_param(sourcePath, 'PortHandles');
destinationHandles = get_param(destinationPath, 'PortHandles');
if numel(sourceHandles.Outport) < sourcePort || ...
        numel(destinationHandles.Inport) < destinationPort
    error('ControllerModule:RootPortMissing', ...
        'Cannot connect %s/%d to %s/%d.', ...
        sourcePath, sourcePort, destinationPath, destinationPort);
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
    if isempty(get_param(incomingLine, 'Name'))
        set_param(incomingLine, 'Name', signalName);
    end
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
error('ControllerModule:OccupiedDestination', ...
    ['The destination %s/%d is already connected to another source. ' ...
     'The existing line was not changed.'], ...
    destinationPath, destinationPort);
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

function tf = subsystemHasContent(subsystemPath)
blocks = find_system(subsystemPath, 'SearchDepth', 1, 'Type', 'Block');
blocks(strcmp(blocks, subsystemPath)) = [];
lines = find_system(subsystemPath, 'FindAll', 'on', ...
    'SearchDepth', 1, 'Type', 'line');
annotations = find_system(subsystemPath, 'FindAll', 'on', ...
    'SearchDepth', 1, 'Type', 'annotation');
tf = ~isempty(blocks) || ~isempty(lines) || ~isempty(annotations);
end

function tf = isGeneratedController(metadata)
tf = isstruct(metadata) && isfield(metadata, 'GeneratedBy') && ...
    strcmp(metadata.GeneratedBy, 'ControllerModule');
end

function tf = controllerIsCurrent(metadata, ControllerInfo, ...
        ProjectConfig, generatorVersion)
tf = isGeneratedController(metadata) && ...
    isfield(metadata, 'GeneratorVersion') && ...
    metadata.GeneratorVersion == generatorVersion && ...
    controllerConfigurationMatches(metadata, ControllerInfo, ProjectConfig);
end

function tf = controllerConfigurationMatches(metadata, ControllerInfo, ...
        ProjectConfig)
tf = isGeneratedController(metadata) && ...
    isfield(metadata, 'SourceURDF') && ...
    strcmp(metadata.SourceURDF, ControllerInfo.sourceURDF) && ...
    isfield(metadata, 'RobotModelMAT') && ...
    strcmp(metadata.RobotModelMAT, ControllerInfo.robotModelMAT) && ...
    isfield(metadata, 'AxisJointNames') && ...
    isequal(metadata.AxisJointNames, ControllerInfo.axisJointNames) && ...
    isfield(metadata, 'ChainNames') && ...
    isequal(metadata.ChainNames, ControllerInfo.chainNames) && ...
    isfield(metadata, 'SystemConfigSignature') && ...
    strcmp(metadata.SystemConfigSignature, ProjectConfig.signature);
end

function tf = controllerStructureMatches(metadata, ControllerInfo)
tf = isGeneratedController(metadata) && ...
    isfield(metadata, 'SourceURDF') && ...
    strcmp(metadata.SourceURDF, ControllerInfo.sourceURDF) && ...
    isfield(metadata, 'RobotModelMAT') && ...
    strcmp(metadata.RobotModelMAT, ControllerInfo.robotModelMAT) && ...
    isfield(metadata, 'AxisJointNames') && ...
    isequal(metadata.AxisJointNames, ControllerInfo.axisJointNames) && ...
    isfield(metadata, 'ChainNames') && ...
    isequal(metadata.ChainNames, ControllerInfo.chainNames);
end

function text = columnVectorExpression(values)
values = double(values(:));
parts = cell(numel(values), 1);
for valueIndex = 1:numel(values)
    parts{valueIndex} = sprintf('%.17g', values(valueIndex));
end
text = ['[' strjoin(parts, ';') ']'];
end

function text = matrixExpression(values)
values = double(values);
parts = cell(numel(values), 1);
linearValues = values(:);
for valueIndex = 1:numel(linearValues)
    parts{valueIndex} = sprintf('%.17g', linearValues(valueIndex));
end
text = sprintf('reshape([%s],%d,%d)', ...
    strjoin(parts, ';'), size(values, 1), size(values, 2));
end

function text = numberText(value)
text = sprintf('%.17g', double(value));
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

function requireFields(value, fieldNames, context)
if ~isstruct(value) || numel(value) ~= 1
    error('ControllerModule:ExpectedStruct', ...
        '%s must be one structure.', context);
end
for fieldIndex = 1:numel(fieldNames)
    if ~isfield(value, fieldNames{fieldIndex})
        error('ControllerModule:MissingField', ...
            '%s is missing "%s".', context, fieldNames{fieldIndex});
    end
end
end
