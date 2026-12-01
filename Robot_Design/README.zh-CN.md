# MATLAB/Simulink 六轴机器人控制与仿真

**English documentation: [README.md](README.md)**

这是一个面向六轴机械臂的 MATLAB/Simulink 工程。源码包含 Simulink 控制模型、基于 URDF 的机器人模型初始化、串联运动链逆运动学、同步关节空间轨迹规划、重力补偿、速度/力矩安全逻辑、数据记录，以及运动学仿真和可视化路径。仓库还包含天机 Marvin M6 CCS 的 URDF 与网格资源。

## 仓库内容

- `robot_control.slx`：主 Simulink 模型。
- `Initialization/`：工程初始化、机器人描述和系统配置。
- `Controller/`：逆运动学、关节轨迹规划、重力补偿与控制器集成。
- `Safety/`：速度限制和安全监督逻辑。
- `Simulation/`：运动学反馈和机器人可视化。
- `Application/`、`Interface/`、`DataRecorder/`：应用界面、硬件接口集成和数据记录模块。

## 依赖

原使用说明以 MATLAB/Simulink R2018a 为目标版本。代码和模型使用 MATLAB Robotics System Toolbox（包括 `rigidBodyTree`/URDF 导入）及 Simulink。EtherCAT 实时集成可能需要 MathWorks 产品和特定目标设备配置；本整理包未包含硬件配置文件。未独立核验所需工具箱的精确版本或目标硬件。

## 开始使用

1. 解压仓库，并使用 MATLAB R2018a 或兼容版本及所需工具箱。
2. 在 MATLAB 中设置工程路径并初始化模型：

   ```matlab
   projectRoot = fullfile(pwd, 'Robot_Design');
   addpath(fullfile(projectRoot, 'Initialization'));
   [RobotModel, ProjectConfig] = initializeProject();
   load_system(fullfile(projectRoot, 'robot_control.slx'));
   open_system('robot_control');
   ```

3. 仿真前检查 `Initialization/SystemConfig/system_config.json`。连接真实硬件运行模型还需配置匹配的 EtherCAT 环境和硬件。

部分模块支持显式 `validate`/`apply` 操作，可能会修改已加载的 Simulink 模型。执行前请先阅读相应源码及工程配置。本次整理没有运行或验证工程。

## 范围与局限

源码代表工程实现，不构成实际机器人性能已验证的证据。仿真路径为理想运动学模型；源码说明其位置反馈存在延迟，仿真力矩反馈为零。配置中包含笛卡尔速度字段，但当前关节空间规划器尚未使用这些字段。真实硬件运行依赖外部目标环境与标定。

## 资源、署名与许可证

压缩包中未发现明确的顶层许可证或完整署名声明。附带的机器人 URDF 和网格资源具有特定厂商/型号属性，其再分发条款无法从压缩包中确认。公开仓库前，请确认你拥有或已获准发布全部源码、模型和网格资源，并补充适用许可证及署名。此整理包未声明许可证。
