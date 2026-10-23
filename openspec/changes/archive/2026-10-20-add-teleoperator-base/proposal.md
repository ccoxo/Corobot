# Proposal

## Why

当前仓库已通过 `Robot` 统一从端设备接口，但主手、遥控器和键盘等主端尚无统一契约。增加与现有 C++ 类型和生命周期约定一致的 `Teleoperator`，让控制调用方通过统一入口获取动作并发送反向反馈。

## What Changes

- 新增独立的 `Teleoperator` 抽象基类，所有主端适配器继承该类；提供用户指定的十个虚接口，将 Property 映射为 C++ `const` 查询方法。
- 复用 `FeatureMap`、`Scalar` 和 `RobotAction` 的类型表达，定义动作输出及反馈输入的完整键集、浮点类型和物理单位契约。
- 沿用 `Robot` 的可选标定默认实现、独占资源、幂等断开、失败清理与串行访问约定；明确连接、标定、配置的执行顺序。
- 明确无反馈设备的空 Schema 行为、无标定设备的默认行为，以及未连接、采样失败和反馈失败的错误语义。
- 增加不依赖真实硬件的契约测试和简体中文适配文档。
- 增加基础配置、类型与实例身份、标定路径和可选标定持久化；加载与保存仅在子类显式调用时执行，构造、连接和标定不强制读写文件。

本次覆盖上述接口和可选公共支持；不增加具体设备驱动、自动主从映射、控制循环或通用设备父类。

## Capabilities

### New Capabilities

- `teleoperator-contract`：主端抽象接口、连接与配置、可选标定、资源所有权和安全清理。
- `teleoperator-data-feedback`：离线特征描述、完整动作采样、反向反馈校验与无反馈设备行为。
- `teleoperator-calibration`：可选内存标定表、显式加载校验与安全文件替换保存。

### Modified Capabilities

无。现有 `robot-contract`、`robot-data-control` 和 `robot-calibration` 的行为保持兼容。

## Impact

- 新增 `src/teleoperator/` 下的公开头文件、必要实现、CMake 接入和测试，以及 `docs/teleoperator-contract.md`。
- 沿用 `corobot::corobot` 构建目标和现有 `src/robot/include/corobot/robot_types.hpp`，按需复用 `validate_action`，不移动现有公共类型或改变 Robot API。
- 无新增第三方依赖；使用 C++17、RAII 和现有 CTest 约定。
- 将 Robot 已有标定序列化与文件替换代码提取为内部共享函数，保留 Robot 的公共接口、默认路径及 JSON 格式。
- 验收包括新增主端契约测试，以及 `cmake --build build-release`、`ctest --test-dir build-release --output-on-failure` 的完整回归。
