function [RobotModel, ProjectConfig] = initializeProject(urdfFile, modelName, action)
%INITIALIZEPROJECT Prepare model and system configuration for Simulink.
%
%   RobotModel = initializeProject()
%   [RobotModel, ProjectConfig] = initializeProject()
%   [...] = initializeProject([], modelName, 'apply')
%
% The active robot is selected by RobotModelConfig.description_folder in
% system_config.json. ModelInit reads the directory's only URDF and its
% referenced meshes. SystemConfig then validates the
% system base sample time, variable-length IK chains, and EtherCAT
% masters/axes.
% Passing action='apply' synchronizes Hardware Init, the URDF-based
% Simulation subsystem, EtherCAT Interface, configuration-driven
% Application panel, and the integrated Controller with Trajectory
% Generator and Kinematics modules. The selected Simulation/Interface
% feedback feeds Controller and Safety in parallel. Safety reports only a
% Boolean controller_enable; Controller owns stopping and mode selection.
% Simulation and Interface are isolated by the compile/update-time RUN_MODE
% variant control.

initializationFolder = fileparts(mfilename('fullpath'));
modelInitFolder = fullfile(initializationFolder, 'ModelInit');
systemConfigFolder = fullfile(initializationFolder, 'SystemConfig');
projectRoot = fileparts(initializationFolder);
simulationFolder = fullfile(projectRoot, 'Simulation');
interfaceFolder = fullfile(projectRoot, 'Interface');
applicationFolder = fullfile(projectRoot, 'Application');
controllerFolder = fullfile(projectRoot, 'Controller');
trajectoryGeneratorFolder = fullfile( ...
    controllerFolder, 'TrajectoryGenerator');
kinematicsIkFolder = fullfile(controllerFolder, 'Kinematics', 'IK');
controlLawFolder = fullfile(controllerFolder, 'ControlLaw');
safetyFolder = fullfile(projectRoot, 'Safety');
velocityLimitFolder = fullfile(safetyFolder, 'VelocityLimit');
dataRecorderFolder = fullfile(projectRoot, 'DataRecorder');
addpath(modelInitFolder);
addpath(systemConfigFolder);
addpath(simulationFolder);
addpath(interfaceFolder);
addpath(applicationFolder);
addpath(controllerFolder);
addpath(trajectoryGeneratorFolder);
addpath(fullfile(trajectoryGeneratorFolder, 'Joint'));
addpath(fullfile(trajectoryGeneratorFolder, 'Cartesian'));
addpath(fullfile(trajectoryGeneratorFolder, 'Excitation'));
addpath(kinematicsIkFolder);
addpath(controlLawFolder);
addpath(safetyFolder);
addpath(velocityLimitFolder);
addpath(dataRecorderFolder);
configureGeneratedFileStorage(projectRoot);

if nargin >= 1 && ~isempty(urdfFile)
    error('initializeProject:RobotSelectedByConfig', ...
        ['Do not select the robot in MATLAB code. Set ' ...
         'RobotModelConfig.description_folder in system_config.json ' ...
         'and pass [] as the first argument.']);
end
configFile = fullfile(systemConfigFolder, 'system_config.json');
urdfFile = resolveConfiguredUrdf(configFile, modelInitFolder);
RobotModel = ModelInit(urdfFile);
if nargin < 2
    modelName = '';
end
if nargin < 3 || isempty(action)
    action = 'load';
end

ProjectConfig = SystemConfig(RobotModel, modelName, action);
if strcmpi(char(action), 'apply') && ~isempty(modelName)
    SimulationModule(char(modelName), 'apply', RobotModel, ProjectConfig);
    ApplicationModule(char(modelName), 'apply', RobotModel, ProjectConfig);
    ControllerModule(char(modelName), 'apply', RobotModel, ProjectConfig);
    if removeDanglingGeneratedRootLines(char(modelName))
        ApplicationModule(char(modelName), 'apply', ...
            RobotModel, ProjectConfig);
        ControllerModule(char(modelName), 'apply', ...
            RobotModel, ProjectConfig);
    end
    InterfaceModule(char(modelName), 'apply', RobotModel, ProjectConfig);
    SafetyModule(char(modelName), 'apply', RobotModel, ProjectConfig);
    DataRecorderModule('apply', char(modelName), ProjectConfig);
elseif strcmpi(char(action), 'load') && ~isempty(modelName)
    % Update only the selected joint function call, without rebuilding.
    ControllerModule(char(modelName), 'select_trajectory_files', RobotModel, ProjectConfig);
end
assignin('base', 'RobotModel', RobotModel);
assignin('base', 'ProjectConfig', ProjectConfig);
end

function urdfFile = resolveConfiguredUrdf(configFile, modelInitFolder)
try
    rawConfig = jsondecode(fileread(configFile));
catch configError
    error('initializeProject:InvalidSystemConfig', ...
        'Cannot read system configuration "%s".\nReason: %s', ...
        configFile, configError.message);
end
if ~isfield(rawConfig, 'RobotModelConfig') || ...
        ~isstruct(rawConfig.RobotModelConfig) || ...
        ~isfield(rawConfig.RobotModelConfig, 'description_folder')
    error('initializeProject:MissingRobotModelConfig', ...
        ['system_config.json must define ' ...
         'RobotModelConfig.description_folder.']);
end
relativeFolder = strtrim(char( ...
    rawConfig.RobotModelConfig.description_folder));
if isempty(relativeFolder) || ...
        ~isempty(regexp(relativeFolder, ...
        '(^[A-Za-z]:[\\/])|(^[\\/]{1,2})', 'once'))
    error('initializeProject:RobotFolderMustBeRelative', ...
        ['RobotModelConfig.description_folder must be a non-empty path ' ...
         'relative to Initialization/ModelInit.']);
end

descriptionRoot = canonicalPath(fullfile(modelInitFolder, ...
    'RobotDescription'));
robotFolder = canonicalPath(fullfile(modelInitFolder, relativeFolder));
rootPrefix = [lower(descriptionRoot) filesep];
if ~strcmpi(robotFolder, descriptionRoot) && ...
        ~strncmp(lower(robotFolder), rootPrefix, numel(rootPrefix))
    error('initializeProject:RobotFolderOutsideDescriptionRoot', ...
        ['RobotModelConfig.description_folder must stay below ' ...
         'Initialization/ModelInit/RobotDescription.']);
end
if ~isfolder(robotFolder)
    error('initializeProject:RobotFolderNotFound', ...
        'Configured robot description folder does not exist: %s', ...
        robotFolder);
end

urdfEntries = dir(fullfile(robotFolder, '**', '*.urdf'));
urdfEntries = urdfEntries(~[urdfEntries.isdir]);
if isempty(urdfEntries)
    error('initializeProject:NoConfiguredUrdf', ...
        'No URDF was found below the configured folder: %s', robotFolder);
end
if numel(urdfEntries) ~= 1
    candidates = arrayfun(@(entry) ...
        fullfile(entry.folder, entry.name), urdfEntries, ...
        'UniformOutput', false);
    error('initializeProject:MultipleConfiguredUrdfs', ...
        ['The configured robot folder must contain exactly one URDF. ' ...
         'Found:%s'], sprintf('\n  %s', candidates{:}));
end
urdfFile = canonicalPath(fullfile(urdfEntries(1).folder, ...
    urdfEntries(1).name));
end

function pathText = canonicalPath(pathText)
pathText = char(java.io.File(char(pathText)).getCanonicalPath());
end

function wasRepaired = removeDanglingGeneratedRootLines(modelName)
% R2018a can retain obsolete root-level line segments after subsystem
% ports are regenerated. Remove only affected project-generated signals;
% valid user lines and valid generated lines are left untouched.
generatedNames = {'ethercat_status', 'q_goal', 'pose_goal', ...
    'q_ref', 'dq_ref', 'ddq_ref', 'q_cmd', 'tau_cmd', ...
    'q_real', 'dq_real', 'ddq_real', 'tau_real', ...
    'controller_enable', 'operation_mode_cmd', ...
    'apply_sequence', 'clear_sequence'};
lines = find_system(modelName, 'FindAll', 'on', ...
    'SearchDepth', 1, 'Type', 'line');
affectedNames = {};
for lineIndex = 1:numel(lines)
    lineName = get_param(lines(lineIndex), 'Name');
    if ~any(strcmp(lineName, generatedNames))
        continue;
    end
    sourcePort = get_param(lines(lineIndex), 'SrcPortHandle');
    destinationPorts = get_param(lines(lineIndex), 'DstPortHandle');
    if isempty(sourcePort) || any(sourcePort == -1) || ...
            isempty(destinationPorts) || any(destinationPorts == -1)
        affectedNames{end+1} = lineName; %#ok<AGROW>
    end
end
affectedNames = unique(affectedNames);
wasRepaired = ~isempty(affectedNames);
if ~wasRepaired
    return;
end

lines = find_system(modelName, 'FindAll', 'on', ...
    'SearchDepth', 1, 'Type', 'line');
for lineIndex = 1:numel(lines)
    try
        if any(strcmp(get_param(lines(lineIndex), 'Name'), affectedNames))
            delete_line(lines(lineIndex));
        end
    catch
        % A parent line deletion may also remove its branch handles.
    end
end
fprintf('Repaired generated root signals: %s.\n', ...
    strjoin(affectedNames, ', '));
end

function configureGeneratedFileStorage(projectRoot)
% Keep generated Simulink files inside the project-local Temp folder.
tempFolder = fullfile(projectRoot, 'Temp');
cacheFolder = fullfile(tempFolder, 'Cache');
codeGenerationFolder = fullfile(tempFolder, 'CodeGen');

if exist(tempFolder, 'dir') ~= 7
    mkdir(tempFolder);
end

Simulink.fileGenControl('set', ...
    'CacheFolder', cacheFolder, ...
    'CodeGenFolder', codeGenerationFolder, ...
    'keepPreviousPath', true, ...
    'createDir', true);

% The R2018a EtherCAT blocks create ecat_config_xml_*.c in the current
% working folder instead of honoring CodeGenFolder. Keep the MATLAB current
% folder in the project-local Temp directory so those generated files do
% not appear beside robot_control.slx.
if ~strcmpi(char(java.io.File(pwd).getCanonicalPath()), ...
        char(java.io.File(tempFolder).getCanonicalPath()))
    cd(tempFolder);
end
end
