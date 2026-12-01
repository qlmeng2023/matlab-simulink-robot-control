# Configurable Robotic Arm Control and Simulation in MATLAB/Simulink

**English | [简体中文](README.zh-CN.md)**

## Overview

This project presents a configurable MATLAB/Simulink framework for multi-DOF robotic manipulator control and simulation. The current configuration features two seven-axis robotic arms, while the configuration-driven architecture is designed to accommodate different manipulator structures and degrees of freedom.

The framework integrates URDF-based robot modeling, inverse kinematics, joint-space trajectory planning, gravity compensation, safety supervision, data recording, and kinematic simulation within a modular control architecture.

## Key Features

- Configuration-driven multi-DOF robotic arm architecture
- Dual-arm configuration with seven degrees of freedom per arm
- URDF-based robot modeling and initialization
- Serial-chain inverse kinematics
- Synchronized joint-space trajectory planning
- Gravity compensation and joint-level control
- Velocity and torque safety supervision
- Kinematic simulation and visualization
- Data recording and hardware interface integration
- EtherCAT real-time hardware integration support

## Configurable Architecture

The framework uses a centralized JSON configuration file:

`Initialization/SystemConfig/system_config.json`

The configuration defines:

- Robot description and URDF model
- Kinematic chains and joint names
- Base and end-effector links
- Initial joint positions
- Joint velocity and safety limits
- Controller parameters and torque limits
- Hardware interfaces and actuator parameters
- Sampling time and data recording settings

The current configuration consists of two 7-DOF robotic arms with 14 joints in total.

To accommodate different manipulator structures or degrees of freedom, the corresponding URDF model, kinematic chains, joint definitions, motion constraints, and controller parameters can be updated.

New robot configurations require appropriate model, parameter, and interface validation.

## Repository Structure

- `robot_control.slx` — Main Simulink control model.
- `Initialization/` — Project initialization, robot description, and system configuration.
- `Controller/` — Inverse kinematics, joint trajectory planning, gravity compensation, and controller integration.
- `Safety/` — Velocity limits and safety supervision.
- `Simulation/` — Kinematic feedback and robot visualization.
- `Application/` — Application-level interface and interaction.
- `Interface/` — Hardware interface integration.
- `DataRecorder/` — System data recording.

## Requirements

- MATLAB R2018a or a compatible version
- Simulink
- Robotics System Toolbox
- Additional target-specific products and configurations for EtherCAT real-time hardware integration

The repository focuses on the control framework and simulation environment. Some hardware-specific configuration files are not included. Compatibility with other MATLAB versions has not been verified.

## Getting Started

1. Clone or download the repository.
2. Open MATLAB with the required toolboxes installed.
3. Set the MATLAB working directory to the repository root and initialize the project:

   ```matlab
   projectRoot = fullfile(pwd, 'Robot_Design');
   addpath(fullfile(projectRoot, 'Initialization'));

   [RobotModel, ProjectConfig] = initializeProject();

   load_system(fullfile(projectRoot, 'robot_control.slx'));
   open_system('robot_control');
   ```

4. Review `Initialization/SystemConfig/system_config.json` before simulation.
5. Inspect the Simulink model and select the appropriate simulation or control configuration.

Some modules provide explicit `validate` and `apply` operations that may modify the loaded Simulink model. Review the corresponding source code and configuration before executing these operations.

Real hardware operation requires a compatible EtherCAT environment, matching hardware configuration, and appropriate calibration.

## Scope and Limitations

- The simulation path is based on an idealized kinematic model.
- Simulated position feedback includes a delay, while simulated torque feedback is zero.
- Cartesian velocity parameters are defined in the configuration but are not currently consumed by the joint-space trajectory planner.
- Compatibility with alternative robot configurations requires further validation.
- Real hardware operation depends on external target setup, actuator configuration, and calibration.

The repository provides a control and simulation implementation rather than independently verified real-world performance results.

## Assets, Attribution, and License

The repository includes Tianji Marvin M6 CCS URDF models and mesh assets.

Third-party assets remain subject to their respective ownership and licensing terms. Redistribution permissions for the bundled vendor-specific assets have not been established.

No explicit license is currently declared for this repository.
