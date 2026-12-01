# ModelInit

`ModelInit` is an offline/build-time module. It reads a selected URDF and
its referenced mesh files, validates the topology, creates a
`rigidBodyTree`, saves `model.mat`, and exposes a `RobotModel` structure.
All runtime logic for this module is contained in `ModelInit.m`; its helper
operations are local functions in that same file.

The implementation does not assume a fixed robot:

- joint count, DoF, joint names and joint types come from the URDF;
- fixed joints remain in `JointInfo`, while movable joints are also listed
  in `ActuatedJointInfo`;
- all links, including the root link, remain in `LinkInfo`;
- `baseFrame` is detected from the topology;
- `leafFrameCandidates` lists topology leaves, but it does not decide which
  links participate in inverse kinematics;
- `eeFrame` is intentionally empty after ModelInit and is filled later by
  SystemConfig;
- if more than one URDF exists, the active URDF must be passed explicitly.
- the original URDF is never rewritten; for R2018a, `file://` mesh URIs are
  normalized only in a temporary import copy that is deleted automatically.

Typical use:

```matlab
RobotModel = ModelInit();
```

or:

```matlab
RobotModel = ModelInit('D:\robots\robot_b\urdf\robot_b.urdf');
```

The compatibility fields shown in the architecture diagram are retained:
`nDoF`, `JointName`, `parent`, `L_parent_joint`, `JointAxis`, `qMin`,
`qMax`, `mass`, `com`, `Inertia`, `baseFrame`, and `eeFrame`. `JointInfo`
contains every URDF joint, including fixed joints outside the controllable
arm. `DisplayModelInfo` prints the complete joint list as zero-based
`ID / Type / JointName / ChildLink`, while axis, origin, limit, damping and
friction details remain available in `RobotModel.JointInfo`. Per-DoF
`velocityLimit`, `effortLimit`, `damping`, and `friction` arrays are also
exported for Controller and Safety.
