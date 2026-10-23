# Proposal

## Why

现有 DDS 初始化、资源管理和端点配置集中在 `MujocoRobot::Impl` 中，真实机器人或主端接入时难以直接复用。提取通信基类及类型明确的配置，让设备适配器组合使用 DDS，并为后续公共遥操作入口提供统一的配置入口。

## What Changes

- 新增独立、可选的 DDS 模块，提供 `DdsBase` 和 `DdsConfig`；具体协议通信类继承 DDS 基类，Robot、Teleoperator 保持现有设备契约并组合通信对象。
- 基类统一本地资源生命周期、失败清理和端点创建支持；配置覆盖 Domain、Participant 名称、发现公告周期、UDPv4/共享内存传输选择、逻辑端点到 Topic 的绑定及有限的端点 QoS。
- 消息类型及端点发布/订阅方向由具体协议确定；握手、请求关联、业务超时和设备就绪不进入 DDS 基类。
- **BREAKING**：将 `MujocoRobotConfig::domain` 迁为 `dds.domain_id`，由仿真协议提供保持现有行为的默认配置；不保留两套 Domain 字段。
- MuJoCo 客户端接入基类，Python 服务同步支持匹配的 Topic 与传输配置；默认配置继续兼容现有协议及示例。配置不兼容仿真协议时，在创建资源前明确拒绝。
- DDS 可以在不启用 MuJoCo 仿真的情况下构建和测试；关闭 DDS 与仿真时，基础 HAL 不依赖 Fast DDS。
- 本次仅提供 C++ 类型化配置及现有仿真服务必要的配置接入。公共遥操作入口、统一 JSON 加载器、设备工厂、实际厂商设备适配和自动重连留待后续规划。

## Capabilities

### New Capabilities

- `dds-base`：定义独立通信基类、配置快照、传输与端点配置、资源所有权、失败清理及通信状态边界。

### Modified Capabilities

- `mujoco-robot-adapter`：以嵌套 DDS 配置构造仿真适配器，并区分可单独启用的 DDS 依赖和仿真依赖。
- `simulation-dds-protocol`：增加可配置的通信部署参数与协议配置约束，保留既有 IDL、业务确认及有界等待语义。

## Impact

- 新增 `interfaces/dds/`、相关 CMake 目标、无机器人依赖的通信测试及 `docs/dds-contract.md`。
- 调整根目录构建、`hal/mujoco/`、现有仿真示例配置与调用方、`python/simulation/mujoco/server.py` 及其配置接入、相关测试和使用文档。
- 复用现有 Fast DDS/Fast CDR 依赖，不新增第三方库；DDS 独立构建不要求 Python、MuJoCo、SWIG、Java 或仿真 IDL 生成。
- 基于当前工作区的 Control 拆分结果接入现有示例；不修改 `simplify-control-base` 的任务或扩大到其既有 SO101 90 秒超时问题。
