# teleoperator-data-feedback Specification

## Purpose

统一遥操作主端输出动作和接收反馈的数据契约，使调用方可以在设备离线时获知通道、数据类型和物理单位，并在运行时明确区分完整有效输入、非法反馈请求与硬件通信失败。

## Requirements

### Requirement: Offline typed feature descriptions

`action_features()` 和 `feedback_features()` SHALL 返回 `FeatureMap`，使用稳定的扁平字符串键及 `FeatureSpec` 描述 dtype、shape 和 unit。本次动作与反馈 SHALL 使用 float32 或 float64 标量，shape 为空；有物理意义的值 SHALL 声明单位。两类特征 SHALL 在构造后、连接前、连接中及断开后均可访问，不访问硬件，且同一实例存活期间保持稳定。无反馈能力 SHALL 由空 `feedback_features()` 表达。

#### Scenario: Offline feature discovery
- **WHEN** 在未连接或已断开的主端上查询动作和反馈特征
- **THEN** 得到与连接时相同的通道、类型及单位描述，硬件访问计数不增加

#### Scenario: Input-only device
- **WHEN** 查询仅提供输入的键盘式设备
- **THEN** 动作描述声明其输出通道，反馈描述为空

### Requirement: Value-based action and feedback types

`TeleoperatorAction` SHALL 与 `RobotAction` 为同一类型，`TeleoperatorFeedback` SHALL 为相同浮点标量字典的语义别名。返回动作 SHALL 按值拥有数据。只有在键、类型、单位及控制含义均兼容时，调用方才能将动作直接传给 `Robot::send_action()`；通用接口 SHALL 不自动进行主从映射、单位换算或复制机器人观测为反馈。

#### Scenario: Compatible robot input
- **WHEN** 主端与从端声明完全兼容的动作通道和物理语义
- **THEN** `get_action()` 的结果可以直接作为 `Robot::send_action()` 参数，编译期无需字典转换

#### Scenario: Retained sample
- **WHEN** 调用方保留动作结果，随后再次采样并断开主端
- **THEN** 先前动作内容保持有效且不被后续操作修改

### Requirement: Complete current action sampling

`get_action()` SHALL 在连接就绪时轮询当前设备状态并返回完整动作，其键集 SHALL 精确匹配 `action_features()`，浮点类型 SHALL 与声明一致，值 SHALL 有限且采用声明单位。必要通道缺失、类型不符、值非有限或无法取得当前有效状态 SHALL 抛出 `std::runtime_error`，不得用零值、旧动作或局部数据伪装为成功采样。具体设备 SHALL 决定采样同步和超时策略，基类不承诺统一采样频率。

#### Scenario: Valid action sample
- **WHEN** 设备成功读取所有声明通道的当前有效状态
- **THEN** 返回完整且类型、单位一致的动作，例如 `shoulder_pan.pos` 的双精度弧度值

#### Scenario: Invalid sampled data
- **WHEN** 一个必要通道不可用、包含 NaN 或无穷值，或返回了错误类型或额外通道
- **THEN** 抛出 `std::runtime_error`，不返回完整或局部成功结果

### Requirement: Feedback validation before writes

`send_feedback(feedback)` SHALL 先检查连接就绪，再校验完整输入。输入键集 SHALL 精确匹配 `feedback_features()`，类型 SHALL 精确匹配所声明的 float32/float64，值 SHALL 有限，单位 SHALL 由调用方按 Schema 提供。缺失键、未知键、类型不符、NaN 或无穷值 SHALL 在任何硬件写入前抛出 `std::invalid_argument`；非法输入 SHALL 不修改原输入或现有连接状态。成功调用 SHALL 返回 void，且不表示主端已到达目标状态。

#### Scenario: Valid reverse feedback
- **WHEN** 已连接设备收到符合完整 Schema 的力、振动或对齐位置指令
- **THEN** 适配器执行对应反馈写入并正常返回，不修改输入字典

#### Scenario: Invalid multi-channel feedback
- **WHEN** 反馈中任一通道缺失、多余、类型不符或数值非有限
- **THEN** 整次请求被拒绝并抛出 `std::invalid_argument`，写入计数不增加且原连接仍有效

### Requirement: Empty feedback capability

反馈 Schema 为空的适配器 SHALL 仍实现 `send_feedback()`，在连接就绪且参数为空时无操作地成功返回；非空参数 SHALL 抛出 `std::invalid_argument`，不得静默忽略。不为空的反馈 Schema SHALL 拒绝空反馈。未连接时的连接检查 SHALL 优先于上述规则。

#### Scenario: No feedback support
- **WHEN** 已连接的无反馈设备先收到空反馈，随后收到非空反馈
- **THEN** 第一次调用成功且无硬件写入，第二次调用抛出 `std::invalid_argument`

#### Scenario: Empty feedback with required channels
- **WHEN** 已连接设备声明非空反馈 Schema 却收到空反馈
- **THEN** 在任何硬件写入之前抛出 `std::invalid_argument`

### Requirement: Feedback safety and failed dispatch

具体适配器 SHALL 在反馈写入前应用适用的硬件安全约束，无法确定安全输出时 SHALL 抛出 `std::runtime_error` 而不执行写入。反馈写入失败或结果不确定 SHALL 抛出 `std::runtime_error`、使连接失效并执行安全清理。接口 SHALL 不承诺多通道物理写入原子性，不得声称已撤销部分成功的写入。

#### Scenario: Unsafe feedback reference
- **WHEN** 对齐位置或力反馈所需的安全参考不可用
- **THEN** 适配器抛出 `std::runtime_error`，不发送无法确认安全的反馈

#### Scenario: Partial feedback write failure
- **WHEN** 首个反馈通道写入成功但后续通道写入失败
- **THEN** 调用抛出 `std::runtime_error`，连接失效并执行安全清理，不报告整次成功或已撤销首个写入
