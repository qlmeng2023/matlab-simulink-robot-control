function varargout = InterfaceModule(modelName, action, RobotModel, ProjectConfig)
%INTERFACEMODULE Build EtherCAT command/feedback I/O and variant routing.
%
% Inputs:  q_cmd [rad], tau_cmd [N*m], operation_mode [CiA 402 code]
% Outputs: q_real [rad], dq_real [rad/s], ddq_real [rad/s^2],
%          tau_real [N*m with complete calibration; otherwise drive raw unit]
%
% RUN_MODE is the compile/update-time variant control:
%   0 - Simulation
%   1 - Hardware Interface
%
% Controller owns per-axis CST admission and measured-torque handover.
% Missing torque calibration or placeholder gravity prevents CST admission.

if nargin < 1 || isempty(modelName)
    error('InterfaceModule:ModelRequired', ...
        'Pass the loaded root model name to InterfaceModule.');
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

InterfaceInfo = validateInterfaceConfiguration(RobotModel, ProjectConfig);
if strcmp(action, 'apply')
    ensureRunModeVariable();
    synchronizeInterface(modelName, InterfaceInfo, ProjectConfig);
    synchronizeInitializationVariants(modelName, InterfaceInfo);
    synchronizeRootVariants(modelName);
    upgradeCstInterface(modelName,InterfaceInfo,ProjectConfig);
elseif strcmp(action,'update_cst_path')
    upgradeCstInterface(modelName,InterfaceInfo,ProjectConfig);
elseif ~any(strcmp(action, {'load', 'validate'}))
    error('InterfaceModule:UnknownAction', ...
        'Unknown action "%s". Use "validate" or "apply".', action);
end

assignin('base', 'InterfaceInfo', InterfaceInfo);
if nargout > 0
    varargout{1} = InterfaceInfo;
end
end

function InterfaceInfo = validateInterfaceConfiguration(RobotModel, ProjectConfig)
requireFields(RobotModel, {'sourceURDF'}, 'RobotModel');
requireFields(ProjectConfig, {'Ts', 'HardwareConfig', 'signature'}, ...
    'ProjectConfig');
requireFields(ProjectConfig.HardwareConfig, ...
    {'masters', 'axes', 'operation_modes'}, 'HardwareConfig');

axesConfig = ProjectConfig.HardwareConfig.axes;
masters = ProjectConfig.HardwareConfig.masters;
if isempty(axesConfig) || ~isstruct(axesConfig)
    error('InterfaceModule:NoAxes', ...
        'HardwareConfig.axes must contain at least one axis.');
end

requiredAxisFields = {'joint_name', 'master_index', 'device_id', 'sample_time', ...
    'motor_encoder_bits', 'gear_ratio', 'motor_direction', ...
    'zero_offset_count', 'mode_command_pdo', 'target_position_pdo', ...
    'target_torque_pdo', 'position_actual_pdo', ...
    'velocity_actual_pdo', 'torque_actual_pdo'};
for axisIndex = 1:numel(axesConfig)
    requireFields(axesConfig(axisIndex), requiredAxisFields, ...
        sprintf('HardwareConfig.axes(%d)', axisIndex));
end

bits = double([axesConfig.motor_encoder_bits]).';
gear = double([axesConfig.gear_ratio]).';
direction = double([axesConfig.motor_direction]).';
zeroOffset = double([axesConfig.zero_offset_count]).';
countsPerRad = direction .* gear .* (2 .^ bits) ./ (2 * pi);
radPerCount = direction .* (2 * pi) ./ (gear .* (2 .^ bits));

InterfaceInfo = struct();
InterfaceInfo.schemaVersion = uint32(1);
InterfaceInfo.sourceURDF = RobotModel.sourceURDF;
InterfaceInfo.axisCount = uint32(numel(axesConfig));
InterfaceInfo.axisJointNames = {axesConfig.joint_name};
InterfaceInfo.masterCount = uint32(numel(masters));
InterfaceInfo.countsPerRad = countsPerRad;
InterfaceInfo.radPerCount = radPerCount;
InterfaceInfo.zeroOffsetCount = zeroOffset;
InterfaceInfo.axisSampleTime = double([axesConfig.sample_time]).';
InterfaceInfo.qCommandUnit = 'rad';
InterfaceInfo.qFeedbackUnit = 'rad';
InterfaceInfo.dqFeedbackUnit = 'rad/s';
InterfaceInfo.ddqFeedbackUnit = 'rad/s^2';
InterfaceInfo.torqueFeedbackUnit = 'drive raw unit';
if ProjectConfig.HardwareConfig.torque_conversion_ready
    InterfaceInfo.torqueFeedbackUnit = 'N*m';
end
InterfaceInfo.targetTorquePolicy = 'per-axis calibrated command; Controller authorizes CST';
InterfaceInfo.variantControl = 'RUN_MODE';
InterfaceInfo.variantValues = struct('Simulation', uint8(0), ...
    'Hardware', uint8(1));
InterfaceInfo.systemConfigSignature = ProjectConfig.signature;
end

function synchronizeInterface(modelName, InterfaceInfo, ProjectConfig)
if ~bdIsLoaded(modelName)
    error('InterfaceModule:ModelNotLoaded', ...
        'The Simulink model "%s" must be loaded.', modelName);
end

interfacePath = [modelName '/Interface'];
generatorVersion = uint32(1);
savedLayout = emptyBlockLayout();
if getSimulinkBlockHandle(interfacePath) == -1
    add_block('built-in/Subsystem', interfacePath, ...
        'Position', [1485 365 1845 675]);
else
    metadata = get_param(interfacePath, 'UserData');
    if isGeneratedInterface(metadata)
        if isfield(metadata,'AxisJointNames') && ...
                isequal(metadata.AxisJointNames,InterfaceInfo.axisJointNames) && ...
                isfield(metadata,'SourceURDF') && ...
                strcmp(metadata.SourceURDF,InterfaceInfo.sourceURDF)
            metadata.InterfaceInfo = InterfaceInfo;
            metadata.SystemConfigSignature = ProjectConfig.signature;
            set_param(interfacePath,'UserData',metadata,'UserDataPersistent','on');
            return; % Existing axis topology is retained; CST is upgraded below.
        end
        if interfaceIsCurrent(metadata, InterfaceInfo, ...
                ProjectConfig, generatorVersion)
            fprintf('Interface already matches SystemConfig; contents unchanged.\n');
            return;
        end
        savedLayout = captureBlockLayout(interfacePath);
        clearSubsystem(interfacePath);
    elseif subsystemHasContent(interfacePath)
        error('InterfaceModule:ExistingInterface', ...
            ['A non-generated, non-empty Interface subsystem exists. ' ...
             'It was not modified.']);
    end
end

axisCount = double(InterfaceInfo.axisCount);
axesConfig = ProjectConfig.HardwareConfig.axes;
set_param(interfacePath, ...
    'BackgroundColor', 'lightBlue', ...
    'FontWeight', 'bold', ...
    'Description', sprintf([ ...
        'R2018a EtherCAT Interface. q command/feedback uses rad. ' ...
        'Axis count: %d.'], axisCount));

add_block('simulink/Sources/In1', [interfacePath '/q_cmd'], ...
    'Port', '1', 'PortDimensions', num2str(axisCount), ...
    'Position', [30 55 60 75]);
add_block('simulink/Sources/In1', [interfacePath '/tau_cmd'], ...
    'Port', '2', 'PortDimensions', num2str(axisCount), ...
    'Position', [30 115 60 135]);
add_block('simulink/Sources/In1', [interfacePath '/operation_mode'], ...
    'Port', '3', 'PortDimensions', '1', ...
    'Position', [30 175 60 195]);

add_block('simulink/Signal Routing/Demux', ...
    [interfacePath '/q_cmd Demux'], ...
    'Outputs', num2str(axisCount), ...
    'Position', [105 35 110 35 + 45 * axisCount]);
add_block('simulink/Sinks/Terminator', ...
    [interfacePath '/Reserved tau_cmd'], ...
    'Position', [105 110 125 130]);
add_line(interfacePath, 'q_cmd/1', 'q_cmd Demux/1', 'autorouting', 'on');
add_line(interfacePath, 'tau_cmd/1', ...
    'Reserved tau_cmd/1', 'autorouting', 'on');

qSources = cell(1, axisCount);
dqSources = cell(1, axisCount);
ddqSources = cell(1, axisCount);
tauSources = cell(1, axisCount);
for axisIndex = 1:axisCount
    axis = axesConfig(axisIndex);
    label = safeBlockText(axis.joint_name);
    y = 40 + (axisIndex - 1) * 95;

    qGainName = sprintf('Cmd Gain %02d %s', axisIndex, label);
    zeroName = sprintf('Zero Offset %02d %s', axisIndex, label);
    qSumName = sprintf('Cmd Offset %02d %s', axisIndex, label);
    qCastName = sprintf('Cmd Cast %02d %s', axisIndex, label);
    posTxName = sprintf('Target Position %02d %s', axisIndex, label);
    modeTxName = sprintf('Mode Command %02d %s', axisIndex, label);
    torqueZeroName = sprintf('Target Torque Zero %02d %s', axisIndex, label);
    torqueTxName = sprintf('Target Torque %02d %s', axisIndex, label);

    add_block('simulink/Math Operations/Gain', ...
        [interfacePath '/' qGainName], ...
        'Gain', sprintf('HardwareConfig.axes(%d).counts_per_rad', axisIndex), ...
        'Position', [170 y 265 y+25]);
    add_block('simulink/Sources/Constant', ...
        [interfacePath '/' zeroName], ...
        'Value', sprintf('double(HardwareConfig.axes(%d).zero_offset_count)', axisIndex), ...
        'OutDataTypeStr', 'double', ...
        'Position', [285 y+30 390 y+55]);
    add_block('simulink/Math Operations/Sum', ...
        [interfacePath '/' qSumName], ...
        'Inputs', '++', 'Position', [420 y 440 y+45]);
    add_block('simulink/Signal Attributes/Data Type Conversion', ...
        [interfacePath '/' qCastName], ...
        'OutDataTypeStr', 'int32', ...
        'RndMeth', 'Round', 'SaturateOnIntegerOverflow', 'on', ...
        'Position', [480 y 565 y+30]);
    add_block('xpcethercatlib/EtherCAT PDO Transmit ', ...
        [interfacePath '/' posTxName], ...
        'Position', [610 y 855 y+25]);
    configurePdo([interfacePath '/' posTxName], ...
        axis.target_position_pdo, axis.device_id, ...
        sprintf('HardwareConfig.axes(%d).sample_time', axisIndex));

    add_block('xpcethercatlib/EtherCAT PDO Transmit ', ...
        [interfacePath '/' modeTxName], ...
        'Position', [610 y+32 855 y+57]);
    configurePdo([interfacePath '/' modeTxName], ...
        axis.mode_command_pdo, axis.device_id, ...
        sprintf('HardwareConfig.axes(%d).sample_time', axisIndex));
    add_block('simulink/Sources/Constant', ...
        [interfacePath '/' torqueZeroName], ...
        'Value', 'int16(0)', 'OutDataTypeStr', 'int16', ...
        'Position', [480 y+62 565 y+87]);
    add_block('xpcethercatlib/EtherCAT PDO Transmit ', ...
        [interfacePath '/' torqueTxName], ...
        'Position', [610 y+64 855 y+89]);
    configurePdo([interfacePath '/' torqueTxName], ...
        axis.target_torque_pdo, axis.device_id, ...
        sprintf('HardwareConfig.axes(%d).sample_time', axisIndex));

    add_line(interfacePath, sprintf('q_cmd Demux/%d', axisIndex), ...
        [qGainName '/1'], 'autorouting', 'on');
    add_line(interfacePath, [qGainName '/1'], ...
        [qSumName '/1'], 'autorouting', 'on');
    add_line(interfacePath, [zeroName '/1'], ...
        [qSumName '/2'], 'autorouting', 'on');
    add_line(interfacePath, [qSumName '/1'], ...
        [qCastName '/1'], 'autorouting', 'on');
    add_line(interfacePath, [qCastName '/1'], ...
        [posTxName '/1'], 'autorouting', 'on');
    add_line(interfacePath, 'operation_mode/1', ...
        [modeTxName '/1'], 'autorouting', 'on');
    add_line(interfacePath, [torqueZeroName '/1'], ...
        [torqueTxName '/1'], 'autorouting', 'on');

    posRxName = sprintf('Position Actual %02d %s', axisIndex, label);
    velRxName = sprintf('Velocity Actual %02d %s', axisIndex, label);
    torqueRxName = sprintf('Torque Actual %02d %s', axisIndex, label);
    posDoubleName = sprintf('Position Double %02d %s', axisIndex, label);
    posOffsetName = sprintf('Position Offset %02d %s', axisIndex, label);
    posGainName = sprintf('Position Rad %02d %s', axisIndex, label);
    velDoubleName = sprintf('Velocity Double %02d %s', axisIndex, label);
    velGainName = sprintf('Velocity Rad %02d %s', axisIndex, label);
    delayName = sprintf('Velocity Delay %02d %s', axisIndex, label);
    accelSumName = sprintf('Acceleration Delta %02d %s', axisIndex, label);
    accelGainName = sprintf('Acceleration %02d %s', axisIndex, label);
    torqueDoubleName = sprintf('Torque Raw %02d %s', axisIndex, label);

    add_block('xpcethercatlib/EtherCAT PDO Receive', ...
        [interfacePath '/' posRxName], ...
        'Position', [900 y 1145 y+25]);
    configurePdo([interfacePath '/' posRxName], ...
        axis.position_actual_pdo, axis.device_id, ...
        sprintf('HardwareConfig.axes(%d).sample_time', axisIndex));
    add_block('xpcethercatlib/EtherCAT PDO Receive', ...
        [interfacePath '/' velRxName], ...
        'Position', [900 y+32 1145 y+57]);
    configurePdo([interfacePath '/' velRxName], ...
        axis.velocity_actual_pdo, axis.device_id, ...
        sprintf('HardwareConfig.axes(%d).sample_time', axisIndex));
    add_block('xpcethercatlib/EtherCAT PDO Receive', ...
        [interfacePath '/' torqueRxName], ...
        'Position', [900 y+64 1145 y+89]);
    configurePdo([interfacePath '/' torqueRxName], ...
        axis.torque_actual_pdo, axis.device_id, ...
        sprintf('HardwareConfig.axes(%d).sample_time', axisIndex));

    add_block('simulink/Signal Attributes/Data Type Conversion', ...
        [interfacePath '/' posDoubleName], ...
        'OutDataTypeStr', 'double', ...
        'Position', [1180 y 1265 y+25]);
    add_block('simulink/Math Operations/Sum', ...
        [interfacePath '/' posOffsetName], ...
        'Inputs', '+-', 'Position', [1300 y 1320 y+45]);
    add_block('simulink/Math Operations/Gain', ...
        [interfacePath '/' posGainName], ...
        'Gain', sprintf('HardwareConfig.axes(%d).rad_per_count', axisIndex), ...
        'Position', [1360 y 1455 y+25]);
    add_block('simulink/Signal Attributes/Data Type Conversion', ...
        [interfacePath '/' velDoubleName], ...
        'OutDataTypeStr', 'double', ...
        'Position', [1180 y+32 1265 y+57]);
    add_block('simulink/Math Operations/Gain', ...
        [interfacePath '/' velGainName], ...
        'Gain', sprintf('HardwareConfig.axes(%d).rad_per_count', axisIndex), ...
        'Position', [1360 y+40 1455 y+65]);
    add_block('simulink/Discrete/Unit Delay', ...
        [interfacePath '/' delayName], ...
        'InitialCondition', '0', 'SampleTime', '-1', ...
        'Position', [1495 y+45 1550 y+70]);
    add_block('simulink/Math Operations/Sum', ...
        [interfacePath '/' accelSumName], ...
        'Inputs', '+-', 'Position', [1590 y+35 1610 y+75]);
    add_block('simulink/Math Operations/Gain', ...
        [interfacePath '/' accelGainName], ...
        'Gain', sprintf('1/HardwareConfig.axes(%d).sample_time', axisIndex), ...
        'Position', [1650 y+42 1745 y+67]);
    add_block('simulink/Signal Attributes/Data Type Conversion', ...
        [interfacePath '/' torqueDoubleName], ...
        'OutDataTypeStr', 'double', ...
        'Position', [1180 y+64 1265 y+89]);

    add_line(interfacePath, [posRxName '/1'], ...
        [posDoubleName '/1'], 'autorouting', 'on');
    add_line(interfacePath, [posDoubleName '/1'], ...
        [posOffsetName '/1'], 'autorouting', 'on');
    add_line(interfacePath, [zeroName '/1'], ...
        [posOffsetName '/2'], 'autorouting', 'on');
    add_line(interfacePath, [posOffsetName '/1'], ...
        [posGainName '/1'], 'autorouting', 'on');
    add_line(interfacePath, [velRxName '/1'], ...
        [velDoubleName '/1'], 'autorouting', 'on');
    add_line(interfacePath, [velDoubleName '/1'], ...
        [velGainName '/1'], 'autorouting', 'on');
    add_line(interfacePath, [velGainName '/1'], ...
        [delayName '/1'], 'autorouting', 'on');
    add_line(interfacePath, [velGainName '/1'], ...
        [accelSumName '/1'], 'autorouting', 'on');
    add_line(interfacePath, [delayName '/1'], ...
        [accelSumName '/2'], 'autorouting', 'on');
    add_line(interfacePath, [accelSumName '/1'], ...
        [accelGainName '/1'], 'autorouting', 'on');
    add_line(interfacePath, [torqueRxName '/1'], ...
        [torqueDoubleName '/1'], 'autorouting', 'on');

    qSources{axisIndex} = [posGainName '/1'];
    dqSources{axisIndex} = [velGainName '/1'];
    ddqSources{axisIndex} = [accelGainName '/1'];
    tauSources{axisIndex} = [torqueDoubleName '/1'];
end

outputNames = {'q_real', 'dq_real', 'ddq_real', 'tau_real'};
sourceSets = {qSources, dqSources, ddqSources, tauSources};
for outputIndex = 1:numel(outputNames)
    muxName = [outputNames{outputIndex} ' Mux'];
    muxY = 60 + (outputIndex - 1) * 120;
    add_block('simulink/Signal Routing/Mux', ...
        [interfacePath '/' muxName], ...
        'Inputs', num2str(axisCount), ...
        'Position', [1800 muxY 1805 muxY + 45 * axisCount]);
    add_block('simulink/Sinks/Out1', ...
        [interfacePath '/' outputNames{outputIndex}], ...
        'Port', num2str(outputIndex), ...
        'Position', [1900 muxY+10 1930 muxY+30]);
    for axisIndex = 1:axisCount
        add_line(interfacePath, sourceSets{outputIndex}{axisIndex}, ...
            sprintf('%s/%d', muxName, axisIndex), 'autorouting', 'on');
    end
    add_line(interfacePath, [muxName '/1'], ...
        [outputNames{outputIndex} '/1'], 'autorouting', 'on');
end

restoreBlockLayout(interfacePath, savedLayout);
metadata = struct();
metadata.GeneratedBy = 'InterfaceModule';
metadata.GeneratorVersion = generatorVersion;
metadata.SourceURDF = InterfaceInfo.sourceURDF;
metadata.AxisJointNames = InterfaceInfo.axisJointNames;
metadata.SystemConfigSignature = ProjectConfig.signature;
metadata.InterfaceInfo = InterfaceInfo;
set_param(interfacePath, 'UserData', metadata, ...
    'UserDataPersistent', 'on');
fprintf(['Interface synchronized: %d position/mode/torque command set(s), ' ...
    '%d position/velocity/torque feedback set(s).\n'], axisCount, axisCount);
end

function upgradeCstInterface(modelName,info,config)
path = [modelName '/Interface'];
count = double(info.axisCount);
axesConfig = config.HardwareConfig.axes;
set_param([path '/operation_mode'],'PortDimensions',num2str(count));
names = {'CST Torque Demux','CST Mode Demux'};
inputs = {'tau_cmd','operation_mode'};
for j=1:2
    block = [path '/' names{j}];
    if getSimulinkBlockHandle(block) == -1
        add_block('simulink/Signal Routing/Demux',block,'Outputs',num2str(count), ...
            'Position',[2050+80*j 150 2055+80*j 150+35*count]);
    end
    src = get_param([path '/' inputs{j}],'PortHandles'); dst=get_param(block,'PortHandles');
    connectExact(path,src.Outport(1),dst.Inport(1));
end
reserved = [path '/Reserved tau_cmd'];
if getSimulinkBlockHandle(reserved) ~= -1
    delete_line(path,'tau_cmd/1','Reserved tau_cmd/1'); delete_block(reserved);
end
mux = [path '/Actual Mode Mux'];
if getSimulinkBlockHandle(mux) == -1
    add_block('simulink/Signal Routing/Mux',mux,'Inputs',num2str(count), ...
        'Position',[2500 150 2505 150+35*count]);
    add_block('simulink/Sinks/Out1',[path '/mode_real'],'Port','5', ...
        'Position',[2570 170 2600 190]);
    add_line(path,'Actual Mode Mux/1','mode_real/1');
end
for k=1:count
    axis = axesConfig(k); label = safeBlockText(axis.joint_name);
    suffix = sprintf('%02d %s',k,label); y=180+55*(k-1);
    gainName = ['CST Torque Gain ' suffix]; castName=['CST Torque Cast ' suffix];
    feedbackName=['Torque Nm ' suffix]; modeName=['Mode Actual ' suffix];
    if getSimulinkBlockHandle([path '/' gainName]) == -1
        add_block('simulink/Math Operations/Gain',[path '/' gainName], ...
            'Gain',sprintf('HardwareConfig.torque_units_per_nm(%d)',k), ...
            'Position',[2250 y 2325 y+25]);
        add_block('simulink/Signal Attributes/Data Type Conversion',[path '/' castName], ...
            'OutDataTypeStr','int16','RndMeth','Round','SaturateOnIntegerOverflow','on', ...
            'Position',[2345 y 2415 y+25]);
        add_line(path,sprintf('CST Torque Demux/%d',k),[gainName '/1']);
        add_line(path,[gainName '/1'],[castName '/1']);
        tx = ['Target Torque ' suffix]; zero=['Target Torque Zero ' suffix];
        if getSimulinkBlockHandle([path '/' zero]) ~= -1
            delete_line(path,[zero '/1'],[tx '/1']); delete_block([path '/' zero]);
        end
        src=get_param([path '/' castName],'PortHandles'); dst=get_param([path '/' tx],'PortHandles');
        connectExact(path,src.Outport(1),dst.Inport(1));
        modeTx=['Mode Command ' suffix];
        delete_line(path,'operation_mode/1',[modeTx '/1']);
        add_line(path,sprintf('CST Mode Demux/%d',k),[modeTx '/1']);
        add_block('simulink/Math Operations/Gain',[path '/' feedbackName], ...
            'Gain',sprintf('HardwareConfig.nm_per_torque_unit(%d)',k), ...
            'Position',[2250 1100+y 2350 1125+y]);
        raw=['Torque Raw ' suffix];
        delete_line(path,[raw '/1'],sprintf('tau_real Mux/%d',k));
        add_line(path,[raw '/1'],[feedbackName '/1']);
        add_line(path,[feedbackName '/1'],sprintf('tau_real Mux/%d',k));
        add_block('xpcethercatlib/EtherCAT PDO Receive',[path '/' modeName], ...
            'Position',[2250 2200+y 2460 2225+y]);
        add_line(path,[modeName '/1'],sprintf('Actual Mode Mux/%d',k));
    end
    configurePdo([path '/' modeName],axis.mode_display_pdo,axis.device_id, ...
        sprintf('HardwareConfig.axes(%d).sample_time',k));
    txNames={['Target Position ' suffix],['Mode Command ' suffix],['Target Torque ' suffix]};
    fields={'target_position_pdo','mode_command_pdo','target_torque_pdo'};
    txNames=[txNames {['Position Actual ' suffix],['Velocity Actual ' suffix],['Torque Actual ' suffix]}];
    fields=[fields {'position_actual_pdo','velocity_actual_pdo','torque_actual_pdo'}];
    for j=1:numel(fields)
        configurePdo([path '/' txNames{j}],axis.(fields{j}),axis.device_id, ...
            sprintf('HardwareConfig.axes(%d).sample_time',k));
    end
end
ensureConstant(modelName,'Simulation mode feedback', ...
    sprintf('int8(8*ones(%d,1))',count),'int8',[2350 700 2450 730]);
ensureVariantSource(modelName,'Variant mode_real',[2500 700 2540 740]);
a=get_param([modelName '/Simulation mode feedback'],'PortHandles');
b=get_param([modelName '/Variant mode_real'],'PortHandles');
c=get_param(path,'PortHandles'); d=get_param([modelName '/Controller'],'PortHandles');
connectExact(modelName,a.Outport(1),b.Inport(1));
connectExact(modelName,c.Outport(5),b.Inport(2));
connectExact(modelName,b.Outport(1),d.Inport(14));
metadata=get_param(path,'UserData'); metadata.CstInterfaceVersion=uint32(1);
metadata.InterfaceInfo=info;
set_param(path,'UserData',metadata,'UserDataPersistent','on');
end

function synchronizeInitializationVariants(modelName, InterfaceInfo)
initializationPath = [modelName '/Initialization'];
hardwarePath = [initializationPath '/Hardware Init'];
if getSimulinkBlockHandle(hardwarePath) == -1
    error('InterfaceModule:HardwareInitMissing', ...
        'Initialization/Hardware Init must exist before variant routing.');
end

outputNames = {'ethercat_status', 'drive_status_word', ...
    'drive_error_code', 'drive_control_word', 'drive_enable_state', ...
    'drive_operation_enabled', 'all_operational'};
widths = [6 * double(InterfaceInfo.masterCount), ...
    repmat(double(InterfaceInfo.axisCount), 1, 5), 1];
types = {'uint32', 'uint16', 'uint16', 'uint16', ...
    'uint32', 'boolean', 'boolean'};
for outputIndex = 1:numel(outputNames)
    outPath = [initializationPath '/' outputNames{outputIndex}];
    if getSimulinkBlockHandle(outPath) == -1
        error('InterfaceModule:InitializationOutputMissing', ...
            'Initialization output does not exist: %s', outputNames{outputIndex});
    end
    zeroName = ['Simulation Zero ' outputNames{outputIndex}];
    variantName = ['Variant ' outputNames{outputIndex}];
    y = 80 + (outputIndex - 1) * 55;
    ensureConstant(initializationPath, zeroName, ...
        zeroExpression(types{outputIndex}, widths(outputIndex)), ...
        types{outputIndex}, [875 y 1035 y+25]);
    ensureVariantSource(initializationPath, variantName, ...
        [1080 y 1120 y+35]);

    variantPorts = get_param([initializationPath '/' variantName], ...
        'PortHandles');
    hardwarePorts = get_param(hardwarePath, 'PortHandles');
    zeroPorts = get_param([initializationPath '/' zeroName], 'PortHandles');
    outPorts = get_param(outPath, 'PortHandles');
    connectExact(initializationPath, zeroPorts.Outport(1), ...
        variantPorts.Inport(1));
    connectExact(initializationPath, hardwarePorts.Outport(outputIndex), ...
        variantPorts.Inport(2));
    connectExact(initializationPath, variantPorts.Outport(1), ...
        outPorts.Inport(1));
end
end

function synchronizeRootVariants(modelName)
required = {'Application', 'Controller', 'Simulation', 'Interface'};
for blockIndex = 1:numel(required)
    if getSimulinkBlockHandle([modelName '/' required{blockIndex}]) == -1
        error('InterfaceModule:RootBlockMissing', ...
            'Required root block does not exist: %s', required{blockIndex});
    end
end

ensureVariantSink(modelName, 'Variant q_cmd', [1415 35 1455 75]);
ensureVariantSink(modelName, 'Variant tau_cmd', [1415 110 1455 150]);
ensureVariantSink(modelName, 'Variant operation_mode', [1415 185 1455 225]);
feedbackNames = {'q_real', 'dq_real', 'ddq_real', 'tau_real'};
for signalIndex = 1:numel(feedbackNames)
    y = 35 + (signalIndex - 1) * 70;
    ensureVariantSource(modelName, ...
        ['Variant ' feedbackNames{signalIndex}], [1885 y 1925 y+40]);
end
ensureTerminator(modelName, 'Simulation operation_mode', ...
    [1490 330 1510 350]);

controllerPorts = get_param([modelName '/Controller'], 'PortHandles');
simulationPorts = get_param([modelName '/Simulation'], 'PortHandles');
interfacePorts = get_param([modelName '/Interface'], 'PortHandles');
qSink = get_param([modelName '/Variant q_cmd'], 'PortHandles');
tauSink = get_param([modelName '/Variant tau_cmd'], 'PortHandles');
modeSink = get_param([modelName '/Variant operation_mode'], 'PortHandles');
modeTerminator = get_param([modelName '/Simulation operation_mode'], ...
    'PortHandles');

connectExact(modelName, controllerPorts.Outport(1), qSink.Inport(1));
connectExact(modelName, qSink.Outport(1), simulationPorts.Inport(1));
connectExact(modelName, qSink.Outport(2), interfacePorts.Inport(1));
connectExact(modelName, controllerPorts.Outport(2), tauSink.Inport(1));
connectExact(modelName, tauSink.Outport(1), simulationPorts.Inport(2));
connectExact(modelName, tauSink.Outport(2), interfacePorts.Inport(2));
connectExact(modelName, controllerPorts.Outport(3), modeSink.Inport(1));
connectExact(modelName, modeSink.Outport(1), modeTerminator.Inport(1));
connectExact(modelName, modeSink.Outport(2), interfacePorts.Inport(3));

for signalIndex = 1:numel(feedbackNames)
    variantPorts = get_param( ...
        [modelName '/Variant ' feedbackNames{signalIndex}], 'PortHandles');
    connectExact(modelName, simulationPorts.Outport(signalIndex), ...
        variantPorts.Inport(1));
    connectExact(modelName, interfacePorts.Outport(signalIndex), ...
        variantPorts.Inport(2));
    connectExact(modelName, variantPorts.Outport(1), ...
        controllerPorts.Inport(signalIndex + 2));
end
end

function ensureRunModeVariable()
hasValidValue = false;
if evalin('base', 'exist(''RUN_MODE'', ''var'') == 1')
    candidate = double(evalin('base', 'RUN_MODE'));
    hasValidValue = isscalar(candidate) && any(candidate == [0 1]);
end
if ~hasValidValue
    assignin('base', 'RUN_MODE', uint8(0));
end
end

function ensureVariantSource(parentPath, name, position)
blockPath = [parentPath '/' name];
if getSimulinkBlockHandle(blockPath) == -1
    add_block('simulink/Signal Routing/Variant Source', blockPath, ...
        'Position', position);
end
set_param(blockPath, 'VariantControls', ...
    {'RUN_MODE == 0', 'RUN_MODE == 1'}, ...
    'ShowConditionOnBlock', 'on');
end

function ensureVariantSink(parentPath, name, position)
blockPath = [parentPath '/' name];
if getSimulinkBlockHandle(blockPath) == -1
    add_block('simulink/Signal Routing/Variant Sink', blockPath, ...
        'Position', position);
end
set_param(blockPath, 'VariantControls', ...
    {'RUN_MODE == 0', 'RUN_MODE == 1'}, ...
    'ShowConditionOnBlock', 'on');
end

function ensureConstant(parentPath, name, value, dataType, position)
blockPath = [parentPath '/' name];
if getSimulinkBlockHandle(blockPath) == -1
    add_block('simulink/Sources/Constant', blockPath, ...
        'Position', position);
end
set_param(blockPath, 'Value', value, 'OutDataTypeStr', dataType);
end

function ensureTerminator(parentPath, name, position)
blockPath = [parentPath '/' name];
if getSimulinkBlockHandle(blockPath) == -1
    add_block('simulink/Sinks/Terminator', blockPath, ...
        'Position', position);
end
end

function connectExact(parentPath, sourcePort, destinationPort)
incomingLine = get_param(destinationPort, 'Line');
if incomingLine ~= -1
    existingSource = get_param(incomingLine, 'SrcPortHandle');
    if existingSource == sourcePort
        return;
    end
    delete_line(incomingLine);
end
try
    add_line(parentPath, sourcePort, destinationPort, 'autorouting', 'on');
catch connectionError
    incomingLine = get_param(destinationPort, 'Line');
    if incomingLine == -1 || ...
            get_param(incomingLine, 'SrcPortHandle') ~= sourcePort
        rethrow(connectionError);
    end
end
end

function text = zeroExpression(dataType, width)
if width == 1
    text = sprintf('%s(0)', dataType);
else
    text = sprintf('%s(zeros(%d,1))', dataType, width);
end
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

function tf = interfaceIsCurrent(metadata, InterfaceInfo, ...
        ProjectConfig, generatorVersion)
tf = isGeneratedInterface(metadata) && ...
    isfield(metadata, 'GeneratorVersion') && ...
    isequal(metadata.GeneratorVersion, generatorVersion) && ...
    isfield(metadata, 'SourceURDF') && ...
    strcmp(char(metadata.SourceURDF), char(InterfaceInfo.sourceURDF)) && ...
    isfield(metadata, 'AxisJointNames') && ...
    isequal(metadata.AxisJointNames, InterfaceInfo.axisJointNames) && ...
    isfield(metadata, 'SystemConfigSignature') && ...
    strcmp(metadata.SystemConfigSignature, ProjectConfig.signature);
end

function tf = isGeneratedInterface(metadata)
tf = isstruct(metadata) && isfield(metadata, 'GeneratedBy') && ...
    strcmp(metadata.GeneratedBy, 'InterfaceModule');
end

function tf = subsystemHasContent(subsystemPath)
blocks = find_system(subsystemPath, 'SearchDepth', 1, 'Type', 'Block');
tf = numel(blocks) > 1;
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

function name = safeBlockText(name)
name = regexprep(char(name), '[\n\r/]', '_');
end

function text = numberText(value)
text = sprintf('%.17g', double(value));
end

function requireFields(value, fieldNames, context)
if ~isstruct(value)
    error('InterfaceModule:ExpectedStruct', '%s must be a struct.', context);
end
missing = fieldNames(~isfield(value, fieldNames));
if ~isempty(missing)
    error('InterfaceModule:MissingField', ...
        '%s is missing field(s): %s.', context, strjoin(missing, ', '));
end
end
