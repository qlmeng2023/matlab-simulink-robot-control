function result = DataRecorderModule(action, modelName, varargin)
%DATARECORDERMODULE Passive, hardware-only SLRT acquisition (R2018a).
%   DataRecorderModule('apply', modelName, ProjectConfig)
%   DataRecorderModule('start', modelName, 'Dynamic'|'Static'|'Friction')
%   categories = DataRecorderModule('categories', modelName)
%   DataRecorderModule('stop', modelName)
%   DataRecorderModule('save', modelName)       % retry a pending download
%   DataRecorderModule('status', modelName)     % local session state only
%   DataRecorderModule('recover', modelName, localMatFile)
%   recording = DataRecorderModule('decode', modelName, decoded, sessionInfo)
%
% Only the target File Scope samples signals. No host timer/tic/toc is used
% for data or timestamps. Start/stop affect this scope only, never the robot
% application, drives, Controller, or Safety. Stationary/faulted samples are
% retained. Native target timestamps are preserved, not reconstructed.

if nargin < 2 || isempty(modelName)
    error('DataRecorderModule:ModelRequired', 'Pass the root model name.');
end
modelName = char(modelName);
action = lower(char(action));
switch action
    case {'apply', 'validate'}
        if isempty(varargin)
            config = evalin('base', 'ProjectConfig');
        else
            config = varargin{1};
        end
        if numel(varargin) >= 2
            result = recorderInfo(config, varargin{2});
        else
            result = recorderInfo(config);
        end
        if strcmp(action, 'apply')
            applyRecorder(modelName, result);
        end
    case 'start'
        if isempty(varargin)
            error('DataRecorderModule:CategoryRequired', ...
                'Choose Dynamic, Static, or Friction before starting recording.');
        end
        result = startRecording(modelName, varargin{1});
    case 'categories'
        result = recordingCategories();
    case 'stop'
        result = stopRecording(modelName);
    case 'save'
        result = saveRecording(modelName);
    case 'status'
        result = sessionState(modelName);
    case 'recover'
        loaded = load(char(varargin{1}), 'session_info');
        if ~isfield(loaded, 'session_info') || ...
                ~strcmp(loaded.session_info.modelName, modelName)
            error('DataRecorderModule:InvalidRecoveryFile', ...
                'The MAT file is not a recording session for this model.');
        end
        result = sessionState(modelName);
        if any(strcmp(result.phase, {'recording', 'pending'}))
            error('DataRecorderModule:SessionExists', ...
                'Stop/save the current session before recovering another.');
        end
        result.phase = 'recording';
        result.info = loaded.session_info;
        result.info.localFile = char(varargin{1});
        result.message = 'Session recovered. Use Stop Recording to finish/save.';
        putSession(modelName, result);
    case 'decode'
        result = decodeRecording(varargin{1}, varargin{2});
    otherwise
        error('DataRecorderModule:UnknownAction', ...
            'Unknown recorder action: %s', action);
end
end

function info = recorderInfo(config, category)
if ~isfield(config, 'DataRecorderConfig')
    error('DataRecorderModule:ConfigRequired', ...
        'Reload system_config.json with initializeProject first.');
end
info = config.DataRecorderConfig;
info.axisNames = {config.HardwareConfig.axes.joint_name};
info.axisCount = numel(info.axisNames);
info.fields = {'q_real', 'dq_real', 'ddq_real', 'tau_real', ...
    'q_cmd', 'tau_cmd'};
info.widths = repmat(info.axisCount, 1, numel(info.fields));
info.signalCount = sum(info.widths) + 1; % final schema/padding marker
info.outputFolder = fullfile(config.projectRoot, info.output_directory);
if nargin >= 2
    categories = recordingCategories();
    if ~ischar(category) || size(category, 1) ~= 1
        error('DataRecorderModule:InvalidCategory', ...
            'Recording category must be Dynamic, Static, or Friction.');
    end
    match = find(strcmpi(strtrim(category), categories), 1);
    if isempty(match)
        error('DataRecorderModule:InvalidCategory', ...
            'Recording category must be Dynamic, Static, or Friction.');
    end
    info.category = categories{match};
    info.outputFolder = fullfile(info.outputFolder, info.category);
end
info.feedbackSampleTimes = [config.HardwareConfig.axes.sample_time];
info.torqueFeedbackUnit = 'drive raw unit';
if isfield(config.HardwareConfig,'torque_conversion_ready') && ...
        config.HardwareConfig.torque_conversion_ready
    info.torqueFeedbackUnit = 'N*m';
end
end

function categories = recordingCategories()
categories = {'Dynamic', 'Static', 'Friction'};
end

function applyRecorder(modelName, info)
if ~bdIsLoaded(modelName) || ...
        ~strcmp(get_param(modelName, 'SimulationStatus'), 'stopped')
    error('DataRecorderModule:StoppedModelRequired', ...
        'Load the model and stop simulation before adding DataRecorder.');
end
path = [modelName '/DataRecorder'];
if getSimulinkBlockHandle(path) ~= -1
    metadata = get_param(path, 'UserData');
    if ~isstruct(metadata) || ~isfield(metadata, 'GeneratedBy') || ...
            ~strcmp(metadata.GeneratedBy, 'DataRecorderModule')
        error('DataRecorderModule:ExistingSubsystem', ...
            'The existing DataRecorder was not generated by this module.');
    end
    % Vector dimensions are inherited; changing axis count requires no new
    % ports, fixed-size constants, or rewiring. Refresh metadata only.
    removeAuxiliaryRecorderInputs(modelName, path);
else
    % Place only the NEW subsystem below existing blocks; never move/resize
    % existing modules or invoke automatic layout/routing.
    blocks = find_system(modelName, 'SearchDepth', 1, 'Type', 'Block');
    bottom = 0;
    for k = 1:numel(blocks)
        position = get_param(blocks{k}, 'Position');
        bottom = max(bottom, position(4));
    end
    add_block('built-in/Subsystem', path, ...
        'Position', [2330 bottom+120 2660 bottom+500]);
    for k = 1:numel(info.fields)
        name = info.fields{k};
        y = 30 + 45*(k-1);
        add_block('simulink/Sources/In1', [path '/' name], ...
            'Port', num2str(k), 'Position', [30 y 60 y+18]);
        conversion = [path '/As double ' name];
        add_block('simulink/Signal Attributes/Data Type Conversion', ...
            conversion, 'OutDataTypeStr', 'double', ...
            'Position', [120 y-5 195 y+23]);
        sample = [path '/Sample ' name];
        add_block('built-in/RateTransition', sample, ...
            'OutPortSampleTime', 'Ts', 'Integrity', 'on', ...
            'Deterministic', 'off', 'InitialCondition', '0', ...
            'Position', [250 y-5 315 y+23]);
        add_line(path, [name '/1'], ['As double ' name '/1']);
        add_line(path, ['As double ' name '/1'], ['Sample ' name '/1']);
    end
    add_block('simulink/Sources/Constant', [path '/Schema Token'], ...
        'Value', 'DataRecorderConfig.schema_token', 'SampleTime', 'Ts', ...
        'Position', [250 540 315 565]);
    add_block('simulink/Signal Routing/Mux', [path '/Record Sample'], ...
        'Inputs', num2str(numel(info.fields)+1), ...
        'Position', [390 25 395 570]);
    for k = 1:numel(info.fields)
        add_line(path, ['Sample ' info.fields{k} '/1'], ...
            ['Record Sample/' num2str(k)]);
    end
    add_line(path, 'Schema Token/1', ...
        ['Record Sample/' num2str(numel(info.fields)+1)]);
    add_block('simulink/Signal Routing/Variant Sink', ...
        [path '/Hardware Only'], 'Position', [465 250 505 290]);
    set_param([path '/Hardware Only'], ...
        'VariantControls', {'RUN_MODE == 0', 'RUN_MODE == 1'}, ...
        'ShowConditionOnBlock', 'on');
    add_block('simulink/Sinks/Terminator', [path '/No Simulation Recording'], ...
        'Position', [580 200 600 220]);
    load_system('slrtlib');
    add_block(sprintf('slrtlib/Displays and\nLogging/Scope '), ...
        [path '/Target File Scope'], 'Position', [575 320 725 390]);
    set_param([path '/Target File Scope'], ...
        'scopeno', 'DataRecorderConfig.scope_number', ...
        'scopetype', 'File', 'autostart', 'off', ...
        'nosamples', 'DataRecorderConfig.buffer_samples', ...
        'noprepostsamples', '0', ...
        'interleave', 'DataRecorderConfig.decimation', ...
        'triggermode', 'FreeRun', 'trigsignalfromport', 'off', ...
        'filename', 'RWAIT.DAT', 'mode', 'Commit', ...
        'writesize', 'DataRecorderConfig.write_size_bytes', ...
        'autorestart', 'on', 'dynamicfilemode', 'off');
    add_line(path, 'Record Sample/1', 'Hardware Only/1');
    add_line(path, 'Hardware Only/1', 'No Simulation Recording/1');
    add_line(path, 'Hardware Only/2', 'Target File Scope/1');
end
% Upgrade only this newly generated recorder's original sampling blocks.
% Integrity-protected latest-value transfer is needed when PDO feedback is
% slower than Ts. No global solver/tasking/diagnostic settings are changed.
for k = 1:numel(info.fields)
    samplePath = [path '/Sample ' info.fields{k}];
    if strcmp(get_param(samplePath, 'BlockType'), 'ZeroOrderHold')
        replace_block(path, 'SearchDepth', 1, ...
            'Name', ['Sample ' info.fields{k}], ...
            'built-in/RateTransition', 'noprompt');
    end
    set_param(samplePath, 'OutPortSampleTime', 'Ts', ...
        'Integrity', 'on', 'Deterministic', 'off', 'InitialCondition', '0');
end
metadata = struct('GeneratedBy', 'DataRecorderModule', ...
    'schemaVersion', 2, 'axisCount', info.axisCount, ...
    'fields', {info.fields}, 'timeSource', 'SLRT File Scope target timestamp');
set_param(path, 'UserData', metadata, 'UserDataPersistent', 'on');
% Passive branches from the ALREADY SELECTED feedback. No feedback is
% routed through this subsystem, and no existing line is deleted/rerouted.
sources = {'Variant q_real', 1; 'Variant dq_real', 1; ...
    'Variant ddq_real', 1; 'Variant tau_real', 1; ...
    'Controller', 1; 'Controller', 2};
destination = get_param(path, 'PortHandles');
for k = 1:size(sources, 1)
    source = get_param([modelName '/' sources{k,1}], 'PortHandles');
    sourcePort = source.Outport(sources{k,2});
    incoming = get_param(destination.Inport(k), 'Line');
    if incoming == -1
        add_line(modelName, sourcePort, destination.Inport(k));
    elseif get_param(incoming, 'SrcPortHandle') ~= sourcePort
        error('DataRecorderModule:InputOccupied', ...
            'Recorder input %s is already connected elsewhere.', info.fields{k});
    end
end
if exist(info.outputFolder, 'dir') ~= 7
    mkdir(info.outputFolder);
end
assignin('base', 'DataRecorderInfo', info);
end

function removeAuxiliaryRecorderInputs(modelName, path)
% Remove only the recorder's five retired inputs and their private nodes.
% Reverse order preserves the retained six port numbers. Other destinations
% on Application/Controller/Safety signal branches remain connected.
retired = {'run_mode', 'operation_mode', 'command_mode', ...
    'chain_selection', 'controller_enable'};
changed = false;
for k = numel(retired):-1:1
    inputPath = [path '/' retired{k}];
    if getSimulinkBlockHandle(inputPath) == -1
        continue;
    end
    inputNumber = str2double(get_param(inputPath, 'Port'));
    ports = get_param(path, 'PortHandles');
    line = get_param(ports.Inport(inputNumber), 'Line');
    if line ~= -1
        source = get_param(line, 'SrcPortHandle');
        if source ~= -1
            sourcePath = get_param(source, 'Parent');
            relativeSource = sourcePath(numel(modelName)+2:end);
            delete_line(modelName, ...
                sprintf('%s/%d', relativeSource, get_param(source, 'PortNumber')), ...
                sprintf('DataRecorder/%d', inputNumber));
        else
            delete_line(line);
        end
    end
    nodes = {['Sample ' retired{k}], ['As double ' retired{k}], retired{k}};
    for j = 1:numel(nodes)
        nodePath = [path '/' nodes{j}];
        if getSimulinkBlockHandle(nodePath) == -1
            continue;
        end
        nodePorts = get_param(nodePath, 'PortHandles');
        attached = [nodePorts.Inport nodePorts.Outport];
        for p = 1:numel(attached)
            attachedLine = get_param(attached(p), 'Line');
            if attachedLine ~= -1
                delete_line(attachedLine);
            end
        end
        delete_block(nodePath);
    end
    changed = true;
end
if changed
    muxPath = [path '/Record Sample'];
    muxPorts = get_param(muxPath, 'PortHandles');
    delete_line(path, 'Schema Token/1', ...
        ['Record Sample/' num2str(numel(muxPorts.Inport))]);
    set_param(muxPath, 'Inputs', '7');
    add_line(path, 'Schema Token/1', 'Record Sample/7');
end
end

function state = startRecording(modelName, category)
state = sessionState(modelName);
if any(strcmp(state.phase, {'recording', 'pending'}))
    error('DataRecorderModule:SessionExists', ...
        'Stop/save the current recording before starting a new one.');
end
config = evalin('base', 'ProjectConfig');
info = recorderInfo(config, category);
if ~evalin('base', 'exist(''RUN_MODE'', ''var'') == 1') || ...
        double(evalin('base', 'RUN_MODE')) ~= 1
    error('DataRecorderModule:HardwareOnly', ...
        'Only real hardware is recorded. Select Hardware first.');
end
[target, targetName] = configuredTarget(config.RealTimeTargetConfig.target_ip);
if ~strcmpi(char(target.Status), 'running')
    error('DataRecorderModule:TargetNotRunning', ...
        'The target application must already be running; recording does not start it.');
end
if ~strcmpi(char(target.Application), modelName)
    error('DataRecorderModule:WrongApplication', ...
        'The target is not running %s. No target state was changed.', modelName);
end
scope = getscope(target, info.scope_number);
verifyScope(target, scope, info);
if scopeIsActive(scope)
    error('DataRecorderModule:ScopeBusy', ...
        'This scope is already acquiring. It was not interrupted.');
end
filesystem = SimulinkRealTime.fileSystem(target);
targetFile = unusedTargetFile(filesystem);
if exist(info.outputFolder, 'dir') ~= 7
    mkdir(info.outputFolder);
end
localFile = unusedLocalFile(info.outputFolder);
session_info = struct('modelName', modelName, 'targetName', targetName, ...
    'targetIp', config.RealTimeTargetConfig.target_ip, ...
    'targetFile', targetFile, 'localFile', localFile, ...
    'scopeNumber', info.scope_number, 'recorder', info, ...
    'configSnapshot', config, 'hostCreatedAt', datestr(now, 31));
% Save the schema BEFORE acquisition so the file is recoverable after a
% closed MATLAB session. This is metadata, not a host-generated time axis.
save(localFile, 'session_info', '-v7.3');
scope.FileName = targetFile;
scope.NumSamples = info.buffer_samples;
scope.Decimation = info.decimation;
scope.NumPrePostSamples = 0;
scope.TriggerMode = 'FreeRun';
scope.AutoRestart = 'on';
scope.DynamicFileName = 'off';
scope.WriteMode = 'Commit';
scope.WriteSize = info.write_size_bytes;
state.phase = 'recording';
state.info = session_info;
state.message = sprintf('Recording %s hardware samples (including stationary states).', ...
    info.category);
putSession(modelName, state);
try
    start(scope); % only this scope: never start(target)
catch startError
    state.message = ['Scope start failed/uncertain: ' startError.message ...
        ' Use Stop Recording before retrying.'];
    putSession(modelName, state);
    rethrow(startError);
end
end

function verifyScope(target, scope, info)
if ~strcmpi(char(scope.Type), 'File') || ...
        numel(scope.Signals) ~= info.signalCount
    error('DataRecorderModule:ScopeSchemaMismatch', ...
        'The deployed recorder does not match this configuration. Rebuild first.');
end
names = cell(1, numel(scope.Signals));
for k = 1:numel(names)
    names{k} = char(getsignalname(target, scope.Signals(k)));
end
% Optimizations may preserve upstream signal names for virtual mux inputs.
% The recorder's schema marker must still be present, and its value below
% checks the exact deployed axis map without relying on display labels.
if ~any(~cellfun('isempty', regexp(names, '(^|/)DataRecorder/', 'once')))
    error('DataRecorderModule:ScopeNotOwned', ...
        'Scope %d does not contain the DataRecorder marker.', info.scope_number);
end
token = double(getsignal(target, scope.Signals(end)));
if ~isscalar(token) || token ~= info.schema_token || ...
        abs(double(target.SampleTime) - info.sample_time) > 1e-12
    error('DataRecorderModule:DeployedConfigMismatch', ...
        'Deployed axis mapping/conversions/Ts differ from the loaded JSON. Rebuild first.');
end
end

function [target, targetName] = configuredTarget(ip)
ip = strtrim(char(ip));
if isempty(ip)
    error('DataRecorderModule:TargetIpEmpty', ...
        ['RealTimeTargetConfig.target_ip is empty. Set the target IP in JSON ' ...
         'and reload before recording real hardware.']);
end
settings = SimulinkRealTime.getTargetSettings('-all');
matches = find(strcmp(strtrim({settings.TcpIpTargetAddress}), ip));
if numel(matches) ~= 1
    error('DataRecorderModule:TargetSettings', ...
        'Exactly one SLRT configured target must match IP %s.', ip);
end
targetName = char(settings(matches).Name);
target = SimulinkRealTime.target(targetName);
end

function filename = unusedTargetFile(filesystem)
entries = dir(filesystem, 'C:\');
existing = cell(1, numel(entries));
for k = 1:numel(entries)
    name = entries(k).name;
    if iscell(name)
        name = cellfun(@strtrim, name, 'UniformOutput', false);
        parts = name(~cellfun('isempty', name));
        existing{k} = strjoin(parts, '.');
    else
        existing{k} = strtrim(char(name));
    end
end
for k = 1:1000
    candidate = sprintf('R%07d.DAT', randi(9999999));
    if ~any(strcmpi(candidate, existing))
        filename = ['C:\' candidate];
        return;
    end
end
error('DataRecorderModule:NoFreeFilename', 'Could not choose an unused target filename.');
end

function filename = unusedLocalFile(folder)
base = ['recording_' datestr(now, 'yyyymmdd_HHMMSS_FFF')];
filename = fullfile(folder, [base '.mat']);
suffix = 0;
while exist(filename, 'file') == 2
    suffix = suffix + 1;
    filename = fullfile(folder, sprintf('%s_%03d.mat', base, suffix));
end
end

function state = stopRecording(modelName)
state = sessionState(modelName);
if ~any(strcmp(state.phase, {'recording', 'pending'}))
    error('DataRecorderModule:NoSession', 'There is no recording to stop/save.');
end
if strcmp(state.phase, 'recording')
    [target, ~] = configuredTarget(state.info.targetIp);
    if strcmpi(char(target.Application), modelName)
        scope = getscope(target, state.info.scopeNumber);
        if strcmpi(char(scope.FileName), state.info.targetFile)
            stop(scope); % never stop(target), no Controller/Safety mutation
        else
            error('DataRecorderModule:ScopeFileChanged', ...
                'The scope now uses another file. It was not stopped.');
        end
    end
    state.phase = 'pending';
    state.message = 'Recording stopped. Download/conversion pending.';
    putSession(modelName, state);
end
state = saveRecording(modelName);
end

function state = saveRecording(modelName)
state = sessionState(modelName);
if ~strcmp(state.phase, 'pending')
    error('DataRecorderModule:NotPending', 'Stop recording before saving.');
end
try
    [target, ~] = configuredTarget(state.info.targetIp);
    if strcmpi(char(target.Application), modelName)
        scope = getscope(target, state.info.scopeNumber);
        if scopeIsActive(scope) && ...
                strcmpi(char(scope.FileName), state.info.targetFile)
            error('DataRecorderModule:ScopeStillActive', ...
                'The recording scope is still acquiring; stop it first.');
        end
    end
    filesystem = SimulinkRealTime.fileSystem(target);
    handle = fopen(filesystem, state.info.targetFile);
    if handle < 0
        error('DataRecorderModule:TargetFileUnavailable', ...
            'The target recording file is not readable yet.');
    end
    closeFile = onCleanup(@() fclose(filesystem, handle));
    raw_scope_bytes = uint8(fread(filesystem, handle));
    clear closeFile;
    % Preserve native data before parsing; failed parsing loses no samples.
    save(state.info.localFile, 'raw_scope_bytes', '-append');
    decoded = SimulinkRealTime.utils.getFileScopeData(raw_scope_bytes);
    recording = decodeRecording(decoded, state.info);
    save(state.info.localFile, 'recording', '-append');
    state.phase = 'saved';
    state.message = sprintf('Saved %d samples: %s', ...
        numel(recording.time), state.info.localFile);
catch saveError
    % R2018a may keep the scope file locked until target execution ends.
    % Never stop the robot to unlock a file. The original remains on target.
    state.phase = 'pending';
    state.message = sprintf('Pending save (%s). Target file retained: %s', ...
        saveError.message, state.info.targetFile);
end
putSession(modelName, state);
end

function recording = decodeRecording(decoded, session)
info = session.recorder;
data = double(decoded.data);
if isempty(data) || size(data, 2) ~= info.signalCount + 1
    error('DataRecorderModule:InvalidDataWidth', ...
        'The file has no samples or its channel count differs from the saved schema.');
end
token = data(:, end-1);
valid = token == info.schema_token;
last = find(valid, 1, 'last');
if isempty(last) || any(~valid(1:last)) || ...
        any(any(data(last+1:end, :) ~= 0))
    error('DataRecorderModule:InvalidSchemaToken', ...
        'Invalid schema marker or missing/corrupt sample; raw data was retained.');
end
paddingRows = size(data, 1) - last;
data = data(1:last, :);
targetTime = data(:, end); % native target acquisition timestamps
if any(~isfinite(targetTime)) || any(diff(targetTime) <= 0)
    error('DataRecorderModule:InvalidTargetTime', ...
        'Target timestamps must be finite and strictly increasing.');
end
recording = struct();
recording.t_target = targetTime;
recording.time = targetTime - targetTime(1);
column = 1;
for k = 1:numel(info.fields)
    width = info.widths(k);
    recording.(info.fields{k}) = data(:, column:column+width-1);
    column = column + width;
end
metadata = struct();
metadata.timeSource = 'SLRT target File Scope acquisition timestamps';
metadata.timeZero = 'first recorded target sample (not motion onset)';
metadata.axisJointNames = info.axisNames;
metadata.nominalRecordPeriod = info.record_period;
metadata.feedbackSampleTimes = info.feedbackSampleTimes;
metadata.sampleGapAfterRow = find(abs(diff(targetTime) - info.record_period) > ...
    max(1e-10, info.record_period * 1e-6));
metadata.paddingRowsRemoved = paddingRows;
metadata.units = struct('time', 's', 'q_real', 'rad', 'dq_real', 'rad/s', ...
    'ddq_real', 'rad/s^2', 'tau_real', 'drive raw unit', ...
    'q_cmd', 'rad', 'tau_cmd', 'N*m (command, not measured torque)');
if isfield(info,'torqueFeedbackUnit')
    metadata.units.tau_real = info.torqueFeedbackUnit;
end
metadata.statePolicy = 'record immediately; no motion/Safety filtering';
metadata.targetFile = session.targetFile;
metadata.targetIp = session.targetIp;
metadata.configSnapshot = session.configSnapshot;
recording.metadata = metadata;
end

function active = scopeIsActive(scope)
active = ~any(strcmpi(strtrim(char(scope.Status)), ...
    {'Interrupted', 'Finished'}));
end

function state = sessionState(modelName)
key = ['RobotDataRecorder_' matlab.lang.makeValidName(modelName)];
if isappdata(0, key)
    state = getappdata(0, key);
else
    state = struct('phase', 'idle', 'info', [], ...
        'message', 'Hardware recording only. Start/stop manually.');
end
end

function putSession(modelName, state)
key = ['RobotDataRecorder_' matlab.lang.makeValidName(modelName)];
setappdata(0, key, state);
end
