function RobotModel = ModelInit(urdfFile, outputMatFile)
%MODELINIT Build a robot-independent model description from a URDF file.
%
%   RobotModel = ModelInit()
%   RobotModel = ModelInit(urdfFile)
%   RobotModel = ModelInit(urdfFile, outputMatFile)
%
% The parser does not assume a joint count, arm count, joint naming scheme,
% or a fixed topology.  If urdfFile is omitted, exactly one URDF must exist
% below RobotDescription.  When several URDF files are present, the caller
% must select one explicitly; ModelInit never guesses which robot is active.

moduleFolder = fileparts(mfilename('fullpath'));

if nargin < 1 || isempty(urdfFile)
    urdfFile = findRobotUrdf(fullfile(moduleFolder, 'RobotDescription'));
end
urdfFile = char(urdfFile);
if ~isfile(urdfFile)
    error('ModelInit:UrdfNotFound', 'URDF file does not exist: %s', urdfFile);
end
urdfFile = char(java.io.File(urdfFile).getCanonicalPath());

if nargin < 2 || isempty(outputMatFile)
    urdfFolder = fileparts(urdfFile);
    if strcmpi(getLastFolderName(urdfFolder), 'urdf')
        outputFolder = fileparts(urdfFolder);
    else
        outputFolder = urdfFolder;
    end
    outputMatFile = fullfile(outputFolder, 'model.mat');
end
outputMatFile = char(outputMatFile);

[RobotModel, parseWarnings] = parseUrdfModel(urdfFile);
RobotModel.schemaVersion = uint32(1);
RobotModel.sourceURDF = urdfFile;
RobotModel.outputMAT = outputMatFile;

try
    [importUrdfFile, importCleanup] = prepareUrdfForImport(urdfFile); %#ok<ASGLU>
    rigidBodyModel = importrobot(importUrdfFile);
    if isprop(rigidBodyModel, 'DataFormat')
        rigidBodyModel.DataFormat = 'column';
    end
    RobotModel.rigidBodyTree = rigidBodyModel;
catch importError
    error('ModelInit:ImportRobotFailed', ...
        ['URDF metadata was parsed, but Robotics System Toolbox could not ' ...
         'construct a rigidBodyTree. File: %s\nReason: %s'], ...
        urdfFile, importError.message);
end

RobotModel.validation = validateRobotModel(RobotModel, parseWarnings);

outputFolder = fileparts(outputMatFile);
if ~isempty(outputFolder) && ~isfolder(outputFolder)
    mkdir(outputFolder);
end
save(outputMatFile, 'RobotModel');

DisplayModelInfo(RobotModel);
fprintf('ModelInit saved: %s\n', outputMatFile);
end

function folderName = getLastFolderName(folderPath)
[~, folderName] = fileparts(folderPath);
end

function urdfFile = findRobotUrdf(descriptionRoot)
% Select the only available URDF without guessing.

files = dir(fullfile(descriptionRoot, '**', '*.urdf'));
files = files(~[files.isdir]);

if isempty(files)
    error('ModelInit:NoUrdf', ...
        'No URDF file was found below: %s', descriptionRoot);
end

fullPaths = arrayfun(@(entry) fullfile(entry.folder, entry.name), ...
    files, 'UniformOutput', false);
fullPaths = sort(fullPaths);

if numel(fullPaths) > 1
    formattedPaths = sprintf('\n  %s', fullPaths{:});
    error('ModelInit:MultipleUrdfFiles', ...
        ['More than one URDF file was found. Select the active robot by ' ...
         'passing its URDF path to ModelInit. Candidates:%s'], ...
        formattedPaths);
end

urdfFile = fullPaths{1};
end

function [importUrdfFile, cleanupObject] = prepareUrdfForImport(urdfFile)
% Adapt mesh file URIs for the R2018a importrobot implementation.

document = xmlread(urdfFile);
meshNodes = document.getElementsByTagName('mesh');
wasChanged = false;

for index = 0:double(meshNodes.getLength()) - 1
    meshNode = meshNodes.item(index);
    if ~meshNode.hasAttribute('filename')
        continue;
    end

    uri = char(meshNode.getAttribute('filename'));
    if ~startsWith(uri, 'file://')
        continue;
    end

    pathText = char(extractAfter(uri, strlength('file://')));
    if ~isempty(regexp(pathText, '^/[A-Za-z]:[\\/]', 'once'))
        pathText = pathText(2:end);
    end
    meshNode.setAttribute('filename', pathText);
    wasChanged = true;
end

if ~wasChanged
    importUrdfFile = urdfFile;
    cleanupObject = [];
    return;
end

importUrdfFile = [tempname(fileparts(urdfFile)) '.urdf'];
xmlwrite(importUrdfFile, document);
cleanupObject = onCleanup(@() deleteTemporaryUrdf(importUrdfFile));
end

function deleteTemporaryUrdf(filePath)
if isfile(filePath)
    delete(filePath);
end
end

function validation = validateRobotModel(RobotModel, existingWarnings)
% Validate that the parsed URDF is a connected tree.

if nargin < 2
    existingWarnings = {};
end

links = RobotModel.LinkInfo;
joints = RobotModel.JointInfo;
linkNames = {links.Name};
jointNames = {joints.Name};

if numel(unique(linkNames)) ~= numel(linkNames)
    error('ModelInit:DuplicateLinkName', ...
        'Every URDF link name must be unique.');
end
if numel(unique(jointNames)) ~= numel(jointNames)
    error('ModelInit:DuplicateJointName', ...
        'Every URDF joint name must be unique.');
end

linkMap = containers.Map(linkNames, num2cell(1:numel(linkNames)));
for index = 1:numel(joints)
    joint = joints(index);
    if ~isKey(linkMap, joint.ParentLink)
        error('ModelInit:MissingParentLink', ...
            'Joint "%s" references missing parent link "%s".', ...
            joint.Name, joint.ParentLink);
    end
    if ~isKey(linkMap, joint.ChildLink)
        error('ModelInit:MissingChildLink', ...
            'Joint "%s" references missing child link "%s".', ...
            joint.Name, joint.ChildLink);
    end
end

childNames = {joints.ChildLink};
if numel(unique(childNames)) ~= numel(childNames)
    error('ModelInit:MultipleParents', ...
        'A link is connected as the child of more than one joint.');
end

visited = false(1, numel(links));
rootId = linkMap(RobotModel.baseFrame);
queue = rootId;
while ~isempty(queue)
    current = queue(1);
    queue(1) = [];
    if visited(current)
        error('ModelInit:TopologyCycle', ...
            'A cycle was detected in the URDF topology.');
    end
    visited(current) = true;
    currentName = linkNames{current};
    childMask = strcmp({joints.ParentLink}, currentName);
    childLinkNames = {joints(childMask).ChildLink};
    childIds = cellfun(@(name) linkMap(name), childLinkNames);
    if any(visited(childIds))
        error('ModelInit:TopologyCycle', ...
            'A cycle was detected in the URDF topology.');
    end
    queue = [queue childIds]; %#ok<AGROW>
end

if ~all(visited)
    disconnected = strjoin(linkNames(~visited), ', ');
    error('ModelInit:DisconnectedTopology', ...
        'The following links are disconnected from the base: %s', ...
        disconnected);
end

expectedDof = sum(double([joints.DoF]));
if double(RobotModel.nDoF) ~= expectedDof
    error('ModelInit:DofMismatch', ...
        'The stored DoF count does not match the joint inventory.');
end

for index = 1:numel(joints)
    joint = joints(index);
    if ~isnan(joint.LowerLimit) && ~isnan(joint.UpperLimit) && ...
            joint.LowerLimit > joint.UpperLimit
        error('ModelInit:InvalidJointLimits', ...
            'Joint "%s" has lower limit greater than upper limit.', ...
            joint.Name);
    end
end

validation = struct();
validation.isValid = true;
validation.warnings = existingWarnings(:).';
validation.checkedLinkCount = uint32(numel(links));
validation.checkedJointCount = uint32(numel(joints));
end

function [JointTable, LinkTable] = DisplayModelInfo(RobotModel)
% Display complete joint and link inventories.

joints = RobotModel.JointInfo;
links = RobotModel.LinkInfo;
lowerLimitDeg = double([joints.LowerLimit]).' * 180 / pi;
upperLimitDeg = double([joints.UpperLimit]).' * 180 / pi;

JointTable = table( ...
    double([joints.ID]).' - 1, ...
    string({joints.Type}).', ...
    string({joints.Name}).', ...
    string({joints.ChildLink}).', ...
    lowerLimitDeg, ...
    upperLimitDeg, ...
    'VariableNames', {'ID', 'Type', 'JointName', 'ChildLink', ...
    'LowerLimitDeg', 'UpperLimitDeg'});

LinkTable = table( ...
    double([links.ID]).', ...
    string({links.Name}).', ...
    string({links.ParentJoint}).', ...
    double([links.Mass]).', ...
    'VariableNames', {'ID', 'LinkName', 'ParentJoint', 'Mass'});

fprintf('\nRobot: %s\n', RobotModel.name);
fprintf('Links: %d | Joints: %d | Actuated joints: %d | DoF: %d\n', ...
    RobotModel.nLink, RobotModel.nJoint, ...
    RobotModel.nActuatedJoint, RobotModel.nDoF);
fprintf('Base frame: %s\n', RobotModel.baseFrame);
if isempty(RobotModel.eeFrame)
    fprintf('End-effector frames: not configured (set by SystemConfig)\n');
else
    fprintf('End-effector frames: %s\n', strjoin(RobotModel.eeFrame, ', '));
end
fprintf('Detected leaf-frame candidates: %s\n\n', ...
    strjoin(RobotModel.leafFrameCandidates, ', '));

disp('Joint inventory (all URDF joints, including fixed):');
disp(JointTable);
disp('Link inventory (including the base link):');
disp(LinkTable);

if ~isempty(RobotModel.validation.warnings)
    fprintf('ModelInit warnings:\n');
    for index = 1:numel(RobotModel.validation.warnings)
        fprintf('  - %s\n', RobotModel.validation.warnings{index});
    end
end
end

function [RobotModel, warnings] = parseUrdfModel(urdfFile)
% Parse topology and physical metadata directly from URDF.

document = xmlread(urdfFile);
robotNode = document.getDocumentElement();
if ~strcmp(char(robotNode.getNodeName()), 'robot')
    error('ModelInit:InvalidUrdfRoot', ...
        'The root XML element must be <robot>.');
end

RobotModel = struct();
RobotModel.name = getAttributeText(robotNode, 'name', 'unnamed_robot');

linkNodes = robotNode.getElementsByTagName('link');
jointNodes = robotNode.getElementsByTagName('joint');
nLink = double(linkNodes.getLength());
nJoint = double(jointNodes.getLength());

emptyLink = struct( ...
    'ID', uint32(0), ...
    'Name', '', ...
    'ParentJoint', '', ...
    'ChildJoints', {{}}, ...
    'Mass', NaN, ...
    'CenterOfMass', [NaN NaN NaN], ...
    'Inertia', nan(3, 3), ...
    'InertialOriginXYZ', [0 0 0], ...
    'InertialOriginRPY', [0 0 0], ...
    'VisualMeshFiles', {{}}, ...
    'VisualMeshResolved', {{}}, ...
    'CollisionMeshFiles', {{}}, ...
    'CollisionMeshResolved', {{}});

emptyJoint = struct( ...
    'ID', uint32(0), ...
    'Name', '', ...
    'Type', '', ...
    'DoF', uint8(0), ...
    'ParentLink', '', ...
    'ChildLink', '', ...
    'Axis', [0 0 0], ...
    'OriginXYZ', [0 0 0], ...
    'OriginRPY', [0 0 0], ...
    'LowerLimit', NaN, ...
    'UpperLimit', NaN, ...
    'EffortLimit', NaN, ...
    'VelocityLimit', NaN, ...
    'Damping', NaN, ...
    'Friction', NaN);

LinkInfo = repmat(emptyLink, nLink, 1);
JointInfo = repmat(emptyJoint, nJoint, 1);

for index = 1:nLink
    node = linkNodes.item(index - 1);
    link = emptyLink;
    link.ID = uint32(index);
    link.Name = getAttributeText(node, 'name', '');

    inertial = getDirectChild(node, 'inertial');
    if ~isempty(inertial)
        origin = getDirectChild(inertial, 'origin');
        link.InertialOriginXYZ = getVectorAttribute(origin, 'xyz', [0 0 0]);
        link.InertialOriginRPY = getVectorAttribute(origin, 'rpy', [0 0 0]);

        massNode = getDirectChild(inertial, 'mass');
        link.Mass = getNumericAttribute(massNode, 'value', NaN);

        inertiaNode = getDirectChild(inertial, 'inertia');
        if ~isempty(inertiaNode)
            ixx = getNumericAttribute(inertiaNode, 'ixx', NaN);
            ixy = getNumericAttribute(inertiaNode, 'ixy', NaN);
            ixz = getNumericAttribute(inertiaNode, 'ixz', NaN);
            iyy = getNumericAttribute(inertiaNode, 'iyy', NaN);
            iyz = getNumericAttribute(inertiaNode, 'iyz', NaN);
            izz = getNumericAttribute(inertiaNode, 'izz', NaN);
            link.Inertia = [ixx ixy ixz; ixy iyy iyz; ixz iyz izz];
        end
    end
    link.CenterOfMass = link.InertialOriginXYZ;

    [link.VisualMeshFiles, link.VisualMeshResolved] = ...
        getMeshFiles(node, 'visual', urdfFile);
    [link.CollisionMeshFiles, link.CollisionMeshResolved] = ...
        getMeshFiles(node, 'collision', urdfFile);
    LinkInfo(index) = link;
end

for index = 1:nJoint
    node = jointNodes.item(index - 1);
    joint = emptyJoint;
    joint.ID = uint32(index);
    joint.Name = getAttributeText(node, 'name', '');
    joint.Type = lower(getAttributeText(node, 'type', ''));
    joint.DoF = uint8(getJointDof(joint.Type));

    parentNode = getDirectChild(node, 'parent');
    childNode = getDirectChild(node, 'child');
    joint.ParentLink = getAttributeText(parentNode, 'link', '');
    joint.ChildLink = getAttributeText(childNode, 'link', '');

    origin = getDirectChild(node, 'origin');
    joint.OriginXYZ = getVectorAttribute(origin, 'xyz', [0 0 0]);
    joint.OriginRPY = getVectorAttribute(origin, 'rpy', [0 0 0]);

    axisNode = getDirectChild(node, 'axis');
    if strcmp(joint.Type, 'fixed')
        defaultAxis = [0 0 0];
    else
        defaultAxis = [1 0 0];
    end
    joint.Axis = getVectorAttribute(axisNode, 'xyz', defaultAxis);

    limitNode = getDirectChild(node, 'limit');
    joint.LowerLimit = getNumericAttribute(limitNode, 'lower', NaN);
    joint.UpperLimit = getNumericAttribute(limitNode, 'upper', NaN);
    joint.EffortLimit = getNumericAttribute(limitNode, 'effort', NaN);
    joint.VelocityLimit = getNumericAttribute(limitNode, 'velocity', NaN);

    dynamicsNode = getDirectChild(node, 'dynamics');
    joint.Damping = getNumericAttribute(dynamicsNode, 'damping', NaN);
    joint.Friction = getNumericAttribute(dynamicsNode, 'friction', NaN);
    JointInfo(index) = joint;
end

linkNames = {LinkInfo.Name};
jointNames = {JointInfo.Name};
linkNameToId = containers.Map(linkNames, num2cell(1:nLink));

parentLinkId = zeros(nLink, 1, 'uint32');
parentJointId = zeros(nLink, 1, 'uint32');
for index = 1:nJoint
    joint = JointInfo(index);
    if isKey(linkNameToId, joint.ChildLink)
        childId = linkNameToId(joint.ChildLink);
        LinkInfo(childId).ParentJoint = joint.Name;
        parentJointId(childId) = uint32(index);
    end
    if isKey(linkNameToId, joint.ParentLink)
        parentId = linkNameToId(joint.ParentLink);
        LinkInfo(parentId).ChildJoints{end + 1} = joint.Name;
        parentLinkIdOfChild = uint32(parentId);
        if isKey(linkNameToId, joint.ChildLink)
            parentLinkId(linkNameToId(joint.ChildLink)) = parentLinkIdOfChild;
        end
    end
end

childLinks = {JointInfo.ChildLink};
parentLinks = {JointInfo.ParentLink};
baseFrames = setdiff(linkNames, childLinks, 'stable');
leafFrames = setdiff(linkNames, parentLinks, 'stable');

actuatedMask = [JointInfo.DoF] > 0;
ActuatedJointInfo = JointInfo(actuatedMask);

qMin = zeros(0, 1);
qMax = zeros(0, 1);
velocityLimit = zeros(0, 1);
effortLimit = zeros(0, 1);
damping = zeros(0, 1);
friction = zeros(0, 1);
dofJointName = cell(0, 1);
for index = 1:numel(ActuatedJointInfo)
    joint = ActuatedJointInfo(index);
    [lowerLimit, upperLimit, velocity, effort, jointDamping, jointFriction] = ...
        getExpandedLimits(joint);
    qMin = [qMin; lowerLimit]; %#ok<AGROW>
    qMax = [qMax; upperLimit]; %#ok<AGROW>
    velocityLimit = [velocityLimit; velocity]; %#ok<AGROW>
    effortLimit = [effortLimit; effort]; %#ok<AGROW>
    damping = [damping; jointDamping]; %#ok<AGROW>
    friction = [friction; jointFriction]; %#ok<AGROW>
    dofJointName = [dofJointName; ...
        repmat({joint.Name}, double(joint.DoF), 1)]; %#ok<AGROW>
end

RobotModel.nDoF = uint32(sum(double([JointInfo.DoF])));
RobotModel.nJoint = uint32(nJoint);
RobotModel.nActuatedJoint = uint32(sum(actuatedMask));
RobotModel.nLink = uint32(nLink);
RobotModel.JointInfo = JointInfo;
RobotModel.LinkInfo = LinkInfo;
RobotModel.ActuatedJointInfo = ActuatedJointInfo;
RobotModel.JointName = {ActuatedJointInfo.Name}.';
RobotModel.JointType = {ActuatedJointInfo.Type}.';
RobotModel.DoFJointName = dofJointName;
if isempty(ActuatedJointInfo)
    RobotModel.JointAxis = zeros(0, 3);
else
    RobotModel.JointAxis = vertcat(ActuatedJointInfo.Axis);
end
RobotModel.qMin = qMin;
RobotModel.qMax = qMax;
RobotModel.velocityLimit = velocityLimit;
RobotModel.effortLimit = effortLimit;
RobotModel.damping = damping;
RobotModel.friction = friction;
RobotModel.parent = parentLinkId;
RobotModel.L_parent_joint = parentJointId;
RobotModel.mass = reshape([LinkInfo.Mass], [], 1);
RobotModel.com = vertcat(LinkInfo.CenterOfMass);
RobotModel.Inertia = cat(3, LinkInfo.Inertia);
RobotModel.baseFrame = getSingleBaseFrame(baseFrames);
RobotModel.leafFrameCandidates = leafFrames(:).';
RobotModel.eeFrame = cell(1, 0);

warnings = collectParseWarnings(LinkInfo, JointInfo);

if isempty(jointNames) && nLink > 1
    warnings{end + 1} = ...
        'The URDF contains multiple links but no joints.';
end
end

function dof = getJointDof(jointType)
switch jointType
    case 'fixed'
        dof = 0;
    case {'revolute', 'continuous', 'prismatic'}
        dof = 1;
    case 'planar'
        dof = 3;
    case 'floating'
        dof = 6;
    otherwise
        error('ModelInit:UnsupportedUrdfJointType', ...
            'Unknown URDF joint type: %s', jointType);
end
end

function [lowerLimit, upperLimit, velocity, effort, damping, friction] = ...
        getExpandedLimits(joint)
dof = double(joint.DoF);
if strcmp(joint.Type, 'continuous') || any(strcmp(joint.Type, {'planar', 'floating'}))
    lowerLimit = -inf(dof, 1);
    upperLimit = inf(dof, 1);
else
    lowerLimit = repmat(joint.LowerLimit, dof, 1);
    upperLimit = repmat(joint.UpperLimit, dof, 1);
end
velocity = repmat(joint.VelocityLimit, dof, 1);
effort = repmat(joint.EffortLimit, dof, 1);
damping = repmat(joint.Damping, dof, 1);
friction = repmat(joint.Friction, dof, 1);
end

function baseFrame = getSingleBaseFrame(baseFrames)
if numel(baseFrames) ~= 1
    error('ModelInit:InvalidRootCount', ...
        'A URDF tree must have exactly one root link; found %d.', ...
        numel(baseFrames));
end
baseFrame = baseFrames{1};
end

function warnings = collectParseWarnings(LinkInfo, JointInfo)
warnings = {};
for index = 1:numel(LinkInfo)
    link = LinkInfo(index);
    if isnan(link.Mass) || any(isnan(link.Inertia(:)))
        warnings{end + 1} = sprintf( ...
            'Link "%s" has incomplete inertial data.', link.Name); %#ok<AGROW>
    end
    localMeshes = [link.VisualMeshResolved, link.CollisionMeshResolved];
    for meshIndex = 1:numel(localMeshes)
        meshFile = localMeshes{meshIndex};
        if ~isempty(meshFile) && ~startsWith(meshFile, 'package://') && ...
                ~isfile(meshFile)
            warnings{end + 1} = sprintf( ...
                'Mesh file was not found: %s', meshFile); %#ok<AGROW>
        end
    end
end

for index = 1:numel(JointInfo)
    joint = JointInfo(index);
    if any(strcmp(joint.Type, {'revolute', 'prismatic'})) && ...
            (isnan(joint.LowerLimit) || isnan(joint.UpperLimit))
        warnings{end + 1} = sprintf( ...
            'Joint "%s" has incomplete position limits.', joint.Name); %#ok<AGROW>
    end
end
warnings = unique(warnings, 'stable');
end

function child = getDirectChild(parent, tagName)
child = [];
if isempty(parent)
    return;
end
children = parent.getChildNodes();
for index = 0:double(children.getLength()) - 1
    candidate = children.item(index);
    if candidate.getNodeType() == 1 && ...
            strcmp(char(candidate.getNodeName()), tagName)
        child = candidate;
        return;
    end
end
end

function childrenFound = getDirectChildren(parent, tagName)
childrenFound = {};
children = parent.getChildNodes();
for index = 0:double(children.getLength()) - 1
    candidate = children.item(index);
    if candidate.getNodeType() == 1 && ...
            strcmp(char(candidate.getNodeName()), tagName)
        childrenFound{end + 1} = candidate; %#ok<AGROW>
    end
end
end

function text = getAttributeText(node, attributeName, defaultValue)
if isempty(node) || ~node.hasAttribute(attributeName)
    text = defaultValue;
else
    text = char(node.getAttribute(attributeName));
end
end

function value = getNumericAttribute(node, attributeName, defaultValue)
text = getAttributeText(node, attributeName, '');
if isempty(text)
    value = defaultValue;
else
    value = str2double(text);
    if isnan(value)
        error('ModelInit:InvalidNumericAttribute', ...
            'Attribute "%s" must be numeric; received "%s".', ...
            attributeName, text);
    end
end
end

function vector = getVectorAttribute(node, attributeName, defaultValue)
text = getAttributeText(node, attributeName, '');
if isempty(text)
    vector = defaultValue;
    return;
end
vector = sscanf(text, '%f').';
if numel(vector) ~= 3
    error('ModelInit:InvalidVectorAttribute', ...
        'Attribute "%s" must contain three numbers; received "%s".', ...
        attributeName, text);
end
end

function [meshUris, resolvedFiles] = getMeshFiles(linkNode, elementName, urdfFile)
meshUris = {};
resolvedFiles = {};
elements = getDirectChildren(linkNode, elementName);
for index = 1:numel(elements)
    geometry = getDirectChild(elements{index}, 'geometry');
    meshNode = getDirectChild(geometry, 'mesh');
    if isempty(meshNode)
        continue;
    end
    uri = getAttributeText(meshNode, 'filename', '');
    meshUris{end + 1} = uri; %#ok<AGROW>
    resolvedFiles{end + 1} = resolveMeshPath(uri, urdfFile); %#ok<AGROW>
end
end

function resolved = resolveMeshPath(uri, urdfFile)
if isempty(uri) || startsWith(uri, 'package://')
    resolved = uri;
    return;
end

pathText = uri;
if startsWith(pathText, 'file://')
    pathText = extractAfter(pathText, strlength('file://'));
end
pathText = char(pathText);
pathText = strrep(pathText, '/', filesep);
if isAbsolutePath(pathText)
    candidate = pathText;
else
    candidate = fullfile(fileparts(urdfFile), pathText);
end
resolved = char(java.io.File(candidate).getCanonicalPath());
end

function tf = isAbsolutePath(pathText)
tf = ~isempty(regexp(pathText, '^[A-Za-z]:[\\/]', 'once')) || ...
    startsWith(pathText, filesep);
end
