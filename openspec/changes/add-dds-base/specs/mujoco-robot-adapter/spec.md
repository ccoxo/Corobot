# Spec Delta

## MODIFIED Requirements

### Requirement: Existing Robot interface compatibility

仿真适配器 SHALL 继承现有 Robot 基类，以专用配置构造，保存实例身份并提供稳定离线 Schema。首版动作 SHALL 为关节位置 float64 标量，观测 SHALL 包含配置关节的位置和速度 float64 标量，单位明确。构造 SHALL 不连接 DDS、不加载场景、不读写标定文件；无需标定时 SHALL 沿用基类默认标定行为。

专用配置 SHALL 通过嵌套的 `dds` 配置承载通信部署参数，Domain SHALL 仅由 `dds.domain_id` 指定，移除原顶层 `domain` 字段。默认配置 SHALL 保留 Domain 77 及现有请求与回复 Topic。通信配置 SHALL 离线校验；通用 Robot、Teleoperator 和 Control 契约 SHALL 不增加 DDS 配置或生命周期要求。

#### Scenario: Offline construction
- **WHEN** Python 仿真服务未运行时构造适配器
- **THEN** 能读取身份和动作、观测 Schema，且未尝试远端连接或标定文件读写

#### Scenario: Nested deployment configuration
- **WHEN** 调用方通过 `dds.domain_id` 和端点配置指定不同的 Domain 与 Topic
- **THEN** 适配器保存该配置并在连接时使用它，且没有另一顶层 Domain 字段产生优先级歧义

#### Scenario: Invalid simulation communication configuration
- **WHEN** 配置缺少 request 或 reply role、包含额外 role、两侧 Topic 相同或 QoS 不符合仿真协议
- **THEN** 构造以参数异常拒绝配置，不创建参与者或尝试远端连接

### Requirement: Optional simulation dependency

仿真通信实现 SHALL 位于独立可选模块。DDS 与仿真模块均关闭时，已有 HAL SHALL 可以不依赖 Fast DDS、Python 或 MuJoCo 构建及测试。单独启用 DDS SHALL 不引入 Python、MuJoCo 或仿真 IDL 生成依赖；启用仿真 SHALL 自动包含所需 DDS 模块，不要求用户额外启用 DDS 开关。C++ 控制进程 SHALL 不嵌入 Python 解释器。

#### Scenario: HAL-only build
- **WHEN** 构建同时关闭 DDS 和仿真模块的工程配置
- **THEN** 无需安装通信或仿真依赖即可构建既有 HAL 并执行原有测试

#### Scenario: Simulation includes DDS dependency
- **WHEN** 用户启用仿真但没有显式启用 DDS 开关
- **THEN** 构建自动包含所需 DDS 目标，仿真适配器可以完成构建及测试
