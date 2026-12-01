# 基于 MATLAB/Simulink 的可配置多自由度机械臂控制与仿真框架

**[English](README.md) | 简体中文**

## 项目概述

本项目是一个基于 MATLAB/Simulink 的可配置多自由度机械臂控制与仿真框架。当前采用双七轴机械臂配置，通过配置驱动的系统架构，可针对不同机械臂构型及自由度进行适配。

框架采用模块化控制架构，集成了基于 URDF 的机器人建模、逆运动学、关节空间轨迹规划、重力补偿、安全监督、数据记录及运动学仿真等功能。

## 核心功能

- 配置驱动的多自由度机械臂架构
- 双七自由度机械臂配置
- 基于 URDF 的机器人建模与初始化
- 串联运动链逆运动学求解
- 同步关节空间轨迹规划
- 重力补偿与关节级控制
- 速度与力矩安全监督
- 运动学仿真与可视化
- 系统数据记录与硬件接口集成
- EtherCAT 实时硬件集成支持

## 可配置系统架构

框架采用集中式 JSON 配置文件：

`Initialization/SystemConfig/system_config.json`

配置文件主要定义以下内容：

- 机器人描述及 URDF 模型
- 运动学链及关节名称
- 基座及末端执行器连杆
- 关节初始位置
- 关节速度及安全限制
- 控制器参数及力矩限制
- 硬件接口及执行器参数
- 系统采样周期及数据记录设置

当前配置包含左右两个七自由度机械臂，共计14个关节。

针对不同机械臂构型或自由度，可通过更新对应的 URDF 模型、运动学链、关节定义、运动约束及控制器参数进行适配。

新的机器人配置需要进行相应的模型、参数及接口验证。

## 项目结构

- `robot_control.slx`：主 Simulink 控制模型。
- `Initialization/`：工程初始化、机器人描述及系统配置。
- `Controller/`：逆运动学、关节轨迹规划、重力补偿及控制器集成。
- `Safety/`：速度限制与安全监督。
- `Simulation/`：运动学反馈与机器人可视化。
- `Application/`：应用层接口及交互。
- `Interface/`：硬件接口集成。
- `DataRecorder/`：系统数据记录。

## 运行环境

- MATLAB R2018a 或兼容版本
- Simulink
- Robotics System Toolbox
- EtherCAT 实时硬件集成所需的额外产品及目标设备配置

本仓库主要提供机械臂控制框架与仿真环境，部分硬件专用配置文件未包含在仓库中。其他 MATLAB 版本的兼容性尚未验证。

## 快速开始

1. 克隆或下载本仓库。
2. 打开 MATLAB，并确保已安装所需工具箱。
3. 将 MATLAB 工作目录设置为仓库根目录，初始化工程：

   ```matlab
   projectRoot = fullfile(pwd, 'Robot_Design');
   addpath(fullfile(projectRoot, 'Initialization'));

   [RobotModel, ProjectConfig] = initializeProject();

   load_system(fullfile(projectRoot, 'robot_control.slx'));
   open_system('robot_control');
   ```

4. 仿真前检查 `Initialization/SystemConfig/system_config.json` 配置文件。
5. 检查 Simulink 模型，并选择合适的仿真或控制配置。

部分模块提供显式的 `validate` 和 `apply` 操作，可能会修改已加载的 Simulink 模型。执行相关操作前，请先阅读对应源代码及配置文件。

真实硬件运行需要兼容的 EtherCAT 环境、匹配的硬件配置以及相应的标定。

## 适用范围与局限

- 仿真模块采用理想化运动学模型。
- 仿真位置反馈存在延迟，仿真力矩反馈为零。
- 配置文件中定义了笛卡尔速度参数，但当前关节空间轨迹规划器尚未使用这些参数。
- 不同机械臂构型的兼容性需要进一步验证。
- 真实硬件运行依赖外部目标环境、执行器配置及标定。

本仓库提供机械臂控制与仿真的工程实现，不代表实际机器人性能已经过独立验证。

## 资源、署名与许可证

仓库包含天机 Marvin M6 CCS 机器人的 URDF 模型及网格资源。

第三方资源遵循其各自的所有权及许可条款，仓库中厂商专用资源的再分发授权尚未确认。

本仓库目前未声明明确的开源许可证。
