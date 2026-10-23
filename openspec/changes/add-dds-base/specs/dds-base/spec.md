# Spec Delta

## Purpose

为使用 DDS 的机器人和遥操作主端提供独立、可复用的通信生命周期与配置契约，让设备协议可以共享本地资源管理能力，同时保留各自的消息类型、握手、业务超时和就绪判定。

## ADDED Requirements

### Requirement: Independent communication abstraction

系统 SHALL 提供可供协议通信类继承的 DDS 基类和类型明确的配置，且不要求协议类继承 Robot 或 Teleoperator。设备 SHALL 能通过组合使用通信对象。DDS 基类 SHALL 只承担本地通信资源及端点配置，不承担动作映射、设备握手、业务请求关联、控制循环、自动重试或自动重连。

#### Scenario: Non-robot protocol implementation
- **WHEN** 一个没有 Robot 或 Teleoperator 依赖的协议类使用 DDS 基类创建收发端点
- **THEN** 可以完成本地初始化及消息交换，无需构造设备或控制循环

### Requirement: Immutable validated configuration

DDS 配置 SHALL 包含 Domain、参与者名称、传输模式、发现公告周期及逻辑端点列表，并在构造通信对象时保存快照。Domain SHALL 在本项目支持的 0 至 232 范围内；名称和端点列表 SHALL 非空；端点 role SHALL 非空且唯一，Topic 名称 SHALL 非空。发现公告周期 SHALL 为可表示的正毫秒时长。非法枚举、非法时长及无效端点配置 SHALL 在创建通信资源前以明确的参数异常拒绝。对象 SHALL 仅提供只读配置访问，不支持运行时变更。

#### Scenario: Caller changes original configuration
- **WHEN** 调用方在构造对象后修改原配置的 Domain 或 Topic
- **THEN** 对象的配置及随后打开时使用的部署参数保持构造时的值

#### Scenario: Invalid configuration before open
- **WHEN** 配置包含越界 Domain、空参与者名称、空端点表、重复 role 或非法时长
- **THEN** 构造失败并指出配置错误，且未创建 DDS 资源

### Requirement: Protocol-owned endpoint types and bounded QoS

配置 SHALL 通过逻辑 role 绑定 Topic 和有限 QoS；消息类型及发布或订阅方向 SHALL 由协议实现确定。端点 SHALL 支持 Reliable 或 BestEffort、Volatile 或 TransientLocal，以及正 int32 深度的 KEEP_LAST 有界单实例队列。Writer 最大阻塞时长 SHALL 为可表示的非负毫秒时长，Reader SHALL 不使用该字段。通用默认值 SHALL 为 Reliable、Volatile、深度 8 和 Writer 零阻塞。协议 SHALL 在创建资源前拒绝不符合自身 role 集合或 QoS 约束的配置。

同一配置中的每个 role SHALL 在打开过程中恰好绑定一个端点。不同端点复用同一 Topic 时 SHALL 使用相同的已注册消息类型；重复绑定、未绑定 role 或同名 Topic 的类型冲突 SHALL 使打开失败。

#### Scenario: Customized topic binding
- **WHEN** 协议将同一 role 的 Topic 从默认名称改为自定义名称
- **THEN** 消息通过新 Topic 交换，端点方向和消息类型保持协议定义

#### Scenario: Conflicting endpoint bindings
- **WHEN** 打开期间发生重复 role 绑定、未绑定 role 或同一 Topic 绑定不同消息类型
- **THEN** 打开失败并释放本次资源，不留下部分可用对象

#### Scenario: Invalid queue or blocking time
- **WHEN** 配置队列深度不为正、可靠性或持久性枚举无效，或阻塞时长为负或不可表示
- **THEN** 构造以参数异常拒绝配置，不创建通信资源

### Requirement: Explicit selectable transports

通信 SHALL 支持 UDPv4、仅共享内存及 UDPv4 与共享内存组合三种传输配置，通用默认 SHALL 为 UDPv4、Domain 0 和 250 ms 发现公告周期。显式传输配置 SHALL 决定实际生效的传输，并优先于进程环境中的内建传输选择。未知或不支持的传输 SHALL 明确失败，不能静默改用其他模式。共享内存模式 SHALL 仅承诺同机通信；data sharing SHALL 保持关闭，与共享内存传输分别处理。

#### Scenario: Environment conflicts with transport configuration
- **WHEN** 环境指定的内建传输与显式配置不同
- **THEN** 实际参与者使用配置选定的传输，读回的设置与配置一致

#### Scenario: Same-host transport selection
- **WHEN** 同机两个兼容端点分别采用相同的仅共享内存或组合传输配置
- **THEN** 可以交换消息，且实际参与者配置启用了所选传输，组合模式的 UDP 成功不替代共享内存配置检查

### Requirement: Local lifecycle and readiness boundary

通信对象 SHALL 提供显式打开、关闭和本地打开状态查询。构造 SHALL 不建立通信；打开 SHALL 仅在本地资源和全部端点创建成功后报告打开，且不等待远端发现或业务握手。已打开时重复打开 SHALL 无副作用。本地打开 SHALL 不表示设备已连接或就绪；基类 SHALL 不代替协议发送握手、动作或停止消息。

#### Scenario: Open without a peer
- **WHEN** 没有远端进程时打开合法通信对象
- **THEN** 本地资源创建成功即可报告打开，不等待远端就绪

#### Scenario: Repeated local open
- **WHEN** 对已打开对象再次调用打开
- **THEN** 既有资源保持有效，不创建第二组参与者或端点

### Requirement: Resource ownership and failure cleanup

通信基类 SHALL 独立拥有自身创建的资源，并保留已注册消息类型的所有权直到相关参与者释放。打开任一阶段失败 SHALL 释放本次资源、报告关闭并传播异常，允许之后显式重新打开。关闭及析构 SHALL 按依赖顺序释放本实例资源，允许重复关闭且无异常逸出，不调用派生类业务清理或宣称远端已经停止。

协议对端点的访问 SHALL 为借用，仅在资源有效期间使用，不得跨关闭与重新打开保留引用；关闭前 SHALL 归还借出的样本。关闭状态下通过基类访问端点 SHALL 报告明确错误。同一实例的应用调用 SHALL 由调用方串行化；不同实例 SHALL 不因其中一个关闭而失去自身资源。

#### Scenario: Partial initialization failure and recovery
- **WHEN** 部分端点创建后打开失败，随后故障解除并显式再次打开
- **THEN** 首次失败不残留资源或打开状态，第二次可以正常创建并使用端点

#### Scenario: Independent instance teardown
- **WHEN** 多个通信实例同时工作且其中一个关闭或析构
- **THEN** 其他实例仍可正常收发，重复关闭已关闭实例无副作用

#### Scenario: Derived type support lifetime
- **WHEN** 派生协议对象析构且其成员中原有的消息类型支持先被销毁
- **THEN** 基类仍持有有效类型支持直至相关通信资源释放，不发生悬空访问

### Requirement: Optional standalone DDS build

DDS 模块 SHALL 可以独立于仿真模块启用和测试，不依赖 Robot、Teleoperator、Python、MuJoCo 或仿真 IDL 生成工具链。DDS 和仿真均关闭时，已有 HAL SHALL 可以不依赖 DDS 中间件构建及测试。

#### Scenario: DDS enabled without simulation
- **WHEN** 只启用 DDS 模块并构建通信测试
- **THEN** 可以运行非设备协议的收发及生命周期测试，无需 Python、MuJoCo、SWIG、Java 或仿真生成类型
