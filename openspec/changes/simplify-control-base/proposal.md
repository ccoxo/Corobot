# Proposal

## Why

现有 `hal/control` 将动作映射、设备连接、控制周期、轨迹主端和仿真步数计算集中在一起，无法清晰表达用户要求的“接受输入、进行处理、返回输出”。需要重写其公共接口，使不同遥操作系统通过继承一个简洁的 `Control` 基类提供自己的处理算法。

## What Changes

- **BREAKING**：删除 `ActionMapper` 与 `map()` 接口，以抽象基类 `Control` 和非 const 的 `process(const TeleoperatorAction& action_in) -> RobotAction` 替代，不保留兼容包装；输入参数统一命名为 `action_in`，处理结果变量统一命名为 `action_out`。
- `Control` 仅接收动作值、执行子类算法并返回动作值；不持有设备、不调用设备接口，不负责控制循环、连接、定时或仿真推进。
- 将 `ChannelMapper` 改为 `Control` 的具体子类，保留现有显式通道、比例、偏置及浮点转换能力，简化实现而不弱化输入和输出契约。
- **BREAKING**：从 `hal/control` 移除 `TeleoperationSession`、`CycleResult`、`TrajectoryTeleoperator` 和 `control_steps`；现有示例所需功能迁至示例支持代码，循环由外部调用方组织。
- 更新两个仿真示例、构建接线、相关测试和使用文档，继续验证转换、周期顺序、失败清理及确定性重放。

## Capabilities

### New Capabilities

无。

### Modified Capabilities

- `cpp-teleoperation-control`：增加纯数据处理的 `Control` 继承契约，明确映射子类与外部会话的职责边界，并将既有周期、清理和轨迹要求限定到调用方及示例支持层。

## Impact

- 重写 `hal/control/include/control.hpp`，将具体通道实现整理到 `channel_mapper.hpp` 与 `channel_mapper.cpp`，移除旧 `control.cpp`，更新相关测试和 CMake 配置；保留 `corobot_control` 目标及 `control.hpp` 入口。
- 迁移 `examples/mujoco_teleoperation`、`examples/so101_teleoperation`；将两者共用的现有会话与步数辅助逻辑放入 `examples/common`，轨迹输入放入使用它的 MuJoCo 示例。
- 同步 `README.md`、`docs/simulation-contract.md`、`docs/so101-simulation.md`；不改写历史验证结果。
- 不新增第三方依赖，不改变 Robot、Teleoperator 或 DDS 协议；源码调用方须迁移到 `process()` 并显式引用示例支持接口。
