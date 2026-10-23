# mujoco-robot-adapter Specification

## Purpose

提供遵循现有 Robot 生命周期与数据契约的 C++ 仿真设备，使上层控制流程无需了解 Python 和 DDS 消息细节即可发送安全目标、读取完整观测，并正确识别远端仿真失败或结果不确定的情况。

## Requirements

### Requirement: Existing Robot interface compatibility

仿真适配器 SHALL 继承现有 Robot 基类，以专用配置构造，保存实例身份并提供稳定离线 Schema。首版动作 SHALL 为关节位置 float64 标量，观测 SHALL 包含配置关节的位置和速度 float64 标量，单位明确。构造 SHALL 不连接 DDS、不加载场景、不读写标定文件；无需标定时 SHALL 沿用基类默认标定行为。

#### Scenario: Offline construction
- **WHEN** Python 仿真服务未运行时构造适配器
- **THEN** 能读取身份和动作、观测 Schema，且未尝试远端连接或标定文件读写

### Requirement: Connection success requires remote configuration

连接 SHALL 在本地通信资源、远端会话协商、配置确认和初始状态全部有效后才成功。连接失败 SHALL 释放本次获取资源并保持未连接。已连接时重复连接 SHALL 无副作用。状态查询 SHALL 不阻塞等待网络；已观察到的会话失效或操作超时 SHALL 使其报告未连接。

#### Scenario: Invalid remote configuration
- **WHEN** 远端模型不能满足配置的关节或执行器要求
- **THEN** 连接失败并清理本地资源，不能因 DDS 匹配成功而报告就绪

#### Scenario: Repeated connect
- **WHEN** 有效连接再次收到连接请求
- **THEN** 不重置场景、不创建第二会话、不修改目标

### Requirement: Safe target dispatch preserves Robot semantics

动作发送 SHALL 先检查连接，再完整校验键、类型和有限性。合法动作 SHALL 使用当前有效测量位置，结合应用限制与模型可接受范围执行限幅；约束无可行交集时 SHALL 拒绝。只有远端实际目标确认成功后 SHALL 返回对应目标；未连接或远端失败 SHALL 抛出 `std::runtime_error`，非法动作 SHALL 抛出 `std::invalid_argument`。

#### Scenario: Invalid multi-joint action
- **WHEN** 动作中任一通道缺失、类型错误或包含 NaN
- **THEN** 不发送目标请求，所有远端执行器目标保持原值

#### Scenario: Clipped target acknowledged
- **WHEN** 当前位置为 1.0 rad、允许增量为 0.1 rad、请求为 1.5 rad，且绝对范围允许
- **THEN** 发送不超过 1.1 rad 的安全目标，成功返回值等于远端确认值

#### Scenario: Target outcome is unknown
- **WHEN** 等待远端目标确认超时
- **THEN** 抛出运行时异常、使会话失效，不返回成功动作

### Requirement: Current complete observation without time advance

观测 SHALL 返回从远端当前状态采样得到的完整快照，键、类型和单位符合离线 Schema。读取 SHALL 不隐式推进物理时间；获取失败、通道缺失或非有限状态 SHALL 报错，不用旧缓存或局部数据代替。已返回观测 SHALL 不被后续接收、重置或断开修改。

#### Scenario: Repeated observation in paused world
- **WHEN** 在没有步进的场景中连续读取观测
- **THEN** 返回有效当前状态，读取次数不增加仿真时间

#### Scenario: Incomplete remote state
- **WHEN** 当前状态响应缺少一个配置关节
- **THEN** 观测调用失败，不返回完整或局部成功结果

### Requirement: Deterministic local disconnect

断开 SHALL 有限等待地尝试远端停止并释放本地资源，允许重复调用且不抛异常。派生实例销毁 SHALL 完成等效清理。未收到停止确认时 SHALL 不声称远端已经停止；断开后动作和观测 SHALL 被拒绝。

#### Scenario: Remote process disappears during disconnect
- **WHEN** 远端无法响应停止
- **THEN** 本地在有限等待后完成清理并报告未连接，无异常逸出

### Requirement: Optional simulation dependency

仿真通信实现 SHALL 位于独立可选模块，关闭该模块时已有 HAL SHALL 可以不依赖 Fast DDS、Python 或 MuJoCo 构建及测试。C++ 控制进程 SHALL 不嵌入 Python 解释器。

#### Scenario: HAL-only build
- **WHEN** 构建关闭仿真模块的工程配置
- **THEN** 无需安装仿真依赖即可构建既有 HAL 并执行原有测试
