# Spec Delta

## ADDED Requirements

### Requirement: Configurable DDS deployment

C++ 客户端和 Python 服务 SHALL 支持配置 Domain、参与者名称、请求与回复 Topic、传输模式及发现公告周期。默认部署 SHALL 保持 Domain 77、`corobot/simulation/request` 和 `corobot/simulation/reply`，使用 UDPv4 与 250 ms 发现公告周期。既有 Python 服务调用及未提供新增字段的场景配置 SHALL 保持可用；现有启动入口 SHALL 能将可选部署参数传给对应通信端。

客户端配置 SHALL 恰好包含 request 与 reply 两个逻辑端点，使用不同 Topic；方向 SHALL 分别为请求发布与回复订阅，服务端方向相反，消息类型 SHALL 保持现有版本化请求与回复类型。双方 SHALL 保持 Reliable、Volatile、KEEP_LAST 深度 8 的协议 QoS；客户端 Writer 阻塞预算 SHALL 为 0，服务端 SHALL 保持 100 ms。违反协议约束的配置 SHALL 在创建参与者前明确拒绝。

自定义部署 SHALL 不改变消息格式、业务握手、请求关联、有界等待和停止语义。传输选择 SHALL 显式生效，优先于环境变量；无效或不支持的选择 SHALL 明确失败，不静默回退。

#### Scenario: Default deployment compatibility
- **WHEN** 客户端使用默认仿真 DDS 配置，服务端使用既有默认部署参数
- **THEN** 可以完成握手、动作确认、状态读取与同步步进，且无需修改消息格式

#### Scenario: Matching custom deployment
- **WHEN** 两端使用相同自定义 Domain、请求与回复 Topic 及兼容传输，参与者名称分别配置
- **THEN** 可以完成跨语言握手和请求往返，参与者名称不代替协议中的设备或会话身份

#### Scenario: Mismatched topics
- **WHEN** 客户端和服务端的 Topic 配置不能匹配
- **THEN** 客户端在既有连接期限内失败并释放本地资源，不因本地 DDS 已打开而报告设备连接成功

#### Scenario: Protocol-incompatible QoS
- **WHEN** 客户端配置 BestEffort、TransientLocal、不同队列深度或非零请求 Writer 阻塞预算
- **THEN** 配置在创建资源前被拒绝，不改变既有业务操作超时预算

#### Scenario: Explicit transport on both peers
- **WHEN** 两端的显式传输配置与各自进程的内建传输环境变量冲突
- **THEN** 两端均采用显式配置，支持的匹配传输可以往返通信，不支持的设置在初始化前失败
