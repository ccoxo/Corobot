# Proposal

## Why

目前已具备 C++ `Robot`、`Teleoperator` 和 `Camera` 基类，但没有可在无硬件条件下验证主从动作映射与控制循环的运行后端。需要让同一套 C++ 控制代码通过 Fast DDS 驱动独立的 Python MuJoCo 仿真进程，验证目标下发、实际状态反馈和异常退出行为。

## What Changes

- 在 C++ 中实现动作映射和主从控制流程，组合现有 `Teleoperator` 与 `Robot` 接口。
- 新增 C++ `MujocoRobot : Robot` 适配器，通过 Fast DDS 与 Python 仿真通信，不在控制程序中嵌入 Python。
- 通过共享 IDL 定义应用层请求和结果，包含连接协商、动作确认、状态读取、同步步进、重置与停止语义。
- 在 Python 中实现 MuJoCo 场景管理和 DDS 服务，只负责执行器输入、物理步进及状态输出。
- 首版采用单控制客户端、单场景、单从端机器人的同步步进模式，支持单自由度关节的位置控制。
- 提供确定性轨迹主端和最小模型，完成无需真实硬件的双进程闭环与故障验证。
- 将 MuJoCo、Fast DDS 及 Python 依赖限定在可选仿真模块，保留原有 HAL 独立构建方式。

## Capabilities

### New Capabilities

- `cpp-teleoperation-control`: C++ 动作映射、主从流程编排、周期推进注入和故障清理。
- `simulation-dds-protocol`: 跨语言 IDL、会话隔离、请求结果关联、同步步进与通信失败语义。
- `mujoco-robot-adapter`: 通过 Fast DDS 实现既有 Robot 契约的 C++ 仿真适配器。
- `python-mujoco-backend`: Python 场景生命周期、受控物理步进、模型映射和完整状态快照。

### Modified Capabilities

无。沿用现有 Robot 与 Teleoperator 契约，仿真步进和 DDS 协议不进入通用基类。

## Impact

- 建议新增 `hal/control/`、`hal/mujoco/`、`interfaces/simulation/`、`python/simulation/mujoco/` 和 `examples/mujoco_teleoperation/`。
- 后续实现需要增加可选 CMake 目标、IDL 类型生成流程和 Python 仿真环境说明。
- 仿真链路引入 Fast DDS、Fast DDS-Gen、Fast CDR、Fast DDS Python bindings 与官方 `mujoco` Python 包；实际兼容版本须在实施第一阶段验证并锁定。
- 不引入 HAL 的 Python 继承绑定，不实现相机传输、实时自由运行、多控制端、IK、力反馈、前端或硬件驱动。
- 本变更当前仅记录规划；接口与实现尚未创建，实施任务保持未完成状态。
