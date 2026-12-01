# MATLAB/Simulink Six-Axis Robot Control and Simulation

**中文文档：[README.zh-CN.md](README.zh-CN.md)**

A MATLAB/Simulink project for a six-axis robot arm. The source includes a Simulink control model, URDF-based robot model initialization, serial-chain inverse kinematics, synchronized joint-space trajectory planning, gravity compensation, velocity/torque safety logic, data recording, and a kinematic visualization/simulation path. The repository also contains a Tianji Marvin M6 CCS URDF and mesh assets.

## Repository contents

- `robot_control.slx` — main Simulink model.
- `Initialization/` — project initialization, robot description, and system configuration.
- `Controller/` — inverse kinematics, joint trajectory planner, gravity compensation, and controller integration.
- `Safety/` — velocity and safety supervisor logic.
- `Simulation/` — kinematic feedback and robot visualization.
- `Application/`, `Interface/`, `DataRecorder/` — application UI, hardware interface integration, and recording modules.

## Requirements

The supplied usage notes target MATLAB/Simulink R2018a. The code and model use MATLAB Robotics System Toolbox functionality (including `rigidBodyTree`/URDF import) and Simulink. EtherCAT real-time integration may require MathWorks and target-specific products/configuration; those hardware files are not included in this cleaned package. Exact installed toolbox versions and target hardware were not independently verified.

## Getting started

1. Extract the repository and open MATLAB R2018a or a compatible installation with the required toolboxes.
2. In MATLAB, set the project folder and initialize the model:

   ```matlab
   projectRoot = fullfile(pwd, 'Robot_Design');
   addpath(fullfile(projectRoot, 'Initialization'));
   [RobotModel, ProjectConfig] = initializeProject();
   load_system(fullfile(projectRoot, 'robot_control.slx'));
   open_system('robot_control');
   ```

3. Review `Initialization/SystemConfig/system_config.json` before simulation. Starting a model that targets real hardware requires the appropriate EtherCAT environment and matching hardware configuration.

Some modules support explicit `validate`/`apply` actions that modify a loaded Simulink model. Review their source and project configuration before invoking them. This package was not executed or validated as part of its preparation.

## Scope and limitations

The code provides a project implementation, not evidence of verified real-world performance. The simulation path is kinematic and idealized; its source documents delayed position feedback and zero simulated torque feedback. Cartesian velocity fields are present in configuration but are not consumed by the current joint-space planner. Hardware operation depends on external target setup and calibration.

## Assets, attribution, and license

The archive contained no clear top-level license or complete attribution statement. The bundled robot URDF and mesh assets appear vendor/model-specific. Their redistribution terms could not be established from the archive. Before making this repository public, confirm that you own or have permission to publish all source, model, and mesh assets, and add the applicable license and attribution. No license is declared by this package.
