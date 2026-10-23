# simulation-dds-protocol Specification

## Purpose

定义独立 C++ 控制进程与 Python 仿真进程之间的通信契约，使目标确认、状态快照、物理步进及会话恢复具有可观察且可测试的语义，避免将消息发送成功、执行器目标写入和物理运动完成混为一谈。

## Requirements

### Requirement: Shared cross-language message contract

双方 SHALL 使用同一份版本化 IDL 生成的类型支持，通过 Fast DDS 交换请求与结果。消息 SHALL 明确设备身份、客户端身份、请求序号和操作种类；会话内操作还 SHALL 携带会话标识。首版关节数据 SHALL 使用按协商顺序排列的 float64 数组，单位与数组长度 SHALL 在连接时约定并校验。

#### Scenario: C++ and Python exchange joint data
- **WHEN** 双方采用相同协议版本和通道描述交换动作与状态
- **THEN** 每个值关联相同关节、顺序与单位，序列化往返不改变这些含义

#### Scenario: Mismatched joint description
- **WHEN** 通道顺序、单位、类型、设备身份或协议版本不匹配
- **THEN** 连接被拒绝，不接受动作和步进

### Requirement: Application readiness handshake

连接 SHALL 在远端模型验证、通道协商、目标初始化和有效初始状态获得后才报告就绪。DDS 发现或端点匹配 SHALL 不单独构成应用就绪。首版 SHALL 仅允许一个活动控制客户端；重复的同一连接请求不得创建多个会话，其他客户端不得覆盖活动会话。

#### Scenario: Discovery before model readiness
- **WHEN** DDS 已发现 Python 进程，但模型尚未就绪
- **THEN** C++ 保持未连接或在截止时间内报告失败

#### Scenario: Competing controller
- **WHEN** 另一个客户端请求控制已经建立活动会话的场景
- **THEN** 请求被拒绝，既有客户端的状态和目标不被修改

### Requirement: Target acceptance acknowledgement

动作成功结果 SHALL 在服务端完整验证并写入执行器目标后生成，携带对应请求序号及实际接受的目标。DDS 写入成功或传输确认 SHALL 不替代该结果；成功结果 SHALL 不声称关节已到达目标。

#### Scenario: Accepted target without stepping
- **WHEN** 服务端成功写入目标但尚未物理步进
- **THEN** 返回目标确认，关节位置仍可不同于目标值

### Requirement: Correlated synchronous stepping

步进请求 SHALL 指定正整数步数和必须已应用的动作请求序号。服务端 SHALL 仅在依赖满足后推进指定步数，结果 SHALL 包含完成标识、对应请求序号和步进后的完整状态。客户端 SHALL 等待匹配结果后再开始下一周期。首版 SHALL 限制每个会话最多一个未完成请求。

#### Scenario: Step depends on an unapplied action
- **WHEN** 步进引用尚未应用或不属于当前会话的动作
- **THEN** 请求被拒绝，仿真时间不增加

#### Scenario: Successful step
- **WHEN** 服务端完成 N 个物理步
- **THEN** 返回当前会话对应请求的状态，其仿真时间按模型步长增加 N 步，客户端才能继续

### Requirement: Duplicate and stale request handling

服务端 SHALL 抑制相同会话内重复请求的副作用。最后完成请求以相同序号和载荷再次到达时 SHALL 返回原结果；更旧请求或同序号不同载荷 SHALL 被拒绝。迟到结果 SHALL 不满足另一请求的等待条件，旧会话消息 SHALL 不改变当前场景。

#### Scenario: Duplicate step request
- **WHEN** 已完成的最后一个步进请求再次到达
- **THEN** 返回原完成结果，物理时间不再次增加

#### Scenario: Old action after reset
- **WHEN** 重置完成后收到旧会话的动作
- **THEN** 请求不被执行，新初始状态和目标不变

### Requirement: Bounded wait and uncertain execution

本地等待 SHALL 使用单调时钟的固定截止时间，通信写入和结果等待 SHALL 纳入该操作的超时预算。动作或步进超时 SHALL 报告执行结果不确定并使客户端会话失效，不能以成功目标或旧状态代替。首版 SHALL 不自动重试有副作用的请求，也不宣称撤销可能已发生的步进。

#### Scenario: Lost completion reply
- **WHEN** Python 已完成步进但 C++ 未在截止时间内收到结果
- **THEN** C++ 报错并停止后续周期，不以新请求序号重新执行相同步进

#### Scenario: Wall clock differs from simulation time
- **WHEN** 仿真暂停或运行速度不同于墙钟时间
- **THEN** 通信超时仍由本地单调时钟决定，不等待仿真时间自行增长

### Requirement: Stop reset and reconnect isolation

停止 SHALL 幂等并阻止该会话接受后续动作和步进；已在执行的有限步进不承诺回滚。重置 SHALL 仅在循环停止且没有未完成请求时执行，并终止旧会话。重置或服务重启后，客户端 SHALL 重新握手建立新会话再运行。正常停止后重新连接 SHALL 获得新的会话标识。

#### Scenario: Delayed command after stop
- **WHEN** 停止已确认后到达该会话的旧动作或步进
- **THEN** 不再写入目标或推进物理

#### Scenario: Reconnect after server restart
- **WHEN** 服务端重启而客户端仍持有旧会话
- **THEN** 旧会话操作失败，只有重新握手后才可恢复控制
