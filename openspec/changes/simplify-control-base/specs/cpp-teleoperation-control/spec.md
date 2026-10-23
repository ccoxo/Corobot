# Spec Delta

## ADDED Requirements

### Requirement: Input processing output control contract

控制模块 SHALL 提供可继承的抽象公共基类 `Control`，公开虚析构函数和非 const 的 `process(const TeleoperatorAction& action_in) -> RobotAction` 纯虚接口。具体遥操作处理算法 SHALL 通过继承该基类实现输入到输出的转换。处理调用 SHALL 不修改输入，并按值返回独立拥有数据的输出。输入参数及调用方输入变量 SHALL 命名为 `action_in`，处理实现的结果变量及调用方接收变量 SHALL 命名为 `action_out`，不增加输出参数。具体算法可以维护自身历史状态，同一实例 SHALL 由调用方串行访问。

Control 基类 SHALL 只承担输入处理与输出契约，不持有或调用 Teleoperator、Robot，不包含连接、采样、下发、观测、反馈、循环、定时、线程或仿真推进接口。调用方 SHALL 显式将输入传入，并负责将输出交给机器人。控制模块 SHALL 不继续公开旧 `ActionMapper` / `map()` 接口及会话、轨迹主端或周期步数辅助接口。

#### Scenario: Process without devices
- **WHEN** 调用方构造一个具体 Control 子类并将符合其契约的 `action_in` 传给 process
- **THEN** 无需构造或连接设备即可通过返回值获得 `action_out`，`action_in` 内容保持不变

#### Scenario: Stateful processing through base reference
- **WHEN** 调用方通过 Control 引用，向保存累计状态的测试子类连续传入增量 1.0 和 2.0
- **THEN** 子类能够更新自身状态并依次返回累计值 1.0 和 3.0，前一次返回值仍保持 1.0

#### Scenario: Public interface separation
- **WHEN** 调用方仅包含公共基类头文件并定义具体处理子类
- **THEN** 不需要提供设备对象、推进回调或连接配置，控制模块不提供旧映射接口及设备会话接口

## MODIFIED Requirements

### Requirement: Explicit scalar action mapping

动作映射 SHALL 在 C++ 中由 Control 的具体通道映射实现执行，并在构造时离线验证传入的主端与从端 Schema。该实现 SHALL 支持显式的一对一通道映射、比例与偏置变换，以及 float32/float64 转换。配置 SHALL 完整覆盖目标通道，声明源和目标单位；未知源键、重复源或目标、缺失目标及非法转换参数 SHALL 被拒绝。映射 SHALL 不根据名称猜测单位或控制含义，也不通过访问设备获取 Schema。

#### Scenario: Different names and scalar types
- **WHEN** 主端提供 float32 的角度通道，而映射明确配置对应 float64 弧度目标通道和换算比例
- **THEN** 输出采用目标键、目标类型与目标单位，且可通过从端动作 Schema 校验

#### Scenario: Incomplete mapping
- **WHEN** 映射缺少一个从端动作通道或两个映射项写入同一目标
- **THEN** 构造抛出 std::invalid_argument，不执行处理，也不发生设备访问

### Requirement: Validate mapped action before dispatch

具体通道处理实现 SHALL 在 process 入口验证输入符合主端 Schema，并产生完整且有限的目标动作。非法输入、数值转换导致非有限结果或超出目标浮点类型可表示范围时 SHALL 抛出 std::invalid_argument，不返回局部结果。设备位置限制 SHALL 由从端适配器执行，处理实现 SHALL 不以丢弃通道、填零或返回旧值掩盖错误。调用方 SHALL 仅在处理成功后发送返回的动作。

#### Scenario: Conversion overflow
- **WHEN** 有限输入经比例变换后无法以目标类型有限表示
- **THEN** 处理抛出 std::invalid_argument，调用方不执行本周期从端动作发送

#### Scenario: Invalid input
- **WHEN** 输入存在缺失键、未知键、类型不匹配或非有限数值
- **THEN** 处理拒绝整次输入，原输入保持不变，不返回成功动作

### Requirement: Ordered control cycle

Control 外部的 C++ 调用方 SHALL 组织控制循环，按读取主端、调用 process、发送从端目标、执行注入的周期推进操作、读取从端观测的顺序执行。一次周期的任一步骤失败 SHALL 阻止后续步骤和下一周期执行，直到调用方显式重新启动会话。周期推进方式 SHALL 显式提供；Control 和通用机器人基类 SHALL 不因仿真接入而增加物理步进接口。外部周期结果 SHALL 区分请求目标、实际确认目标与实测观测，不将处理结果视为已发送或已达到的目标。

#### Scenario: One synchronous simulation cycle
- **WHEN** 动作确认成功且同步步进返回完成
- **THEN** 外部调用方才读取本周期观测并允许下一次主端采样

#### Scenario: Failed action acknowledgement
- **WHEN** 从端目标下发失败或结果不确定
- **THEN** 不发出该周期步进请求，不开始下一周期

#### Scenario: Different requested accepted and observed values
- **WHEN** 处理输出 1.5 rad、机器人限幅后确认 1.1 rad、观测为 1.0 rad
- **THEN** 外部周期结果分别保留这三个数值，Control 的输出仍表示请求目标

### Requirement: Session startup and cleanup

Control 外部的控制会话 SHALL 管理本次启动建立的主从连接，任一连接或初始化步骤失败时 SHALL 清理本次获得的连接。运行异常和正常停止 SHALL 停止周期调度并尝试断开本次建立的双方连接，单项清理失败不得阻止另一设备清理。调用方预先建立的连接 SHALL 保留其原有所有权，不由会话擅自断开。运行异常 SHALL 被明确报告，不能转为成功结束；重复停止 SHALL 无副作用。上述生命周期责任 SHALL 不进入 Control。

#### Scenario: Follower connection fails
- **WHEN** 会话建立主端连接后从端连接失败
- **THEN** 本次建立的主端连接被断开，控制循环未启动，调用方收到初始化失败

#### Scenario: Runtime observation failure
- **WHEN** 动作和步进完成后无法取得完整观测
- **THEN** 本次运行报告失败并清理会话建立的连接，不用旧观测继续运行

#### Scenario: Borrowed connection and repeated stop
- **WHEN** 主端在会话启动前已连接，而从端由会话连接，随后两次停止会话
- **THEN** 主端仍保持连接，从端只按会话所有权清理，重复停止无副作用

### Requirement: Hardware-free reproducible input

示例支持层 SHALL 提供按控制周期索引产生确定性动作的 C++ 主端实现，该能力 SHALL 不由控制模块公共接口提供。相同轨迹配置和周期序列 SHALL 产生相同输入，不依赖墙钟执行速度；示例 SHALL 通过现有 Teleoperator 接口接入，再将采样值传给 Control。示例的周期到物理步数换算 SHALL 显式拒绝非正、非有限、非整数比值或超出步数范围的参数，不静默舍入。

#### Scenario: Different host execution speeds
- **WHEN** 相同轨迹分别在快慢两次仿真运行中执行相同周期数
- **THEN** 主端输出序列一致，输入不因网络等待时间而跳过轨迹点

#### Scenario: Incompatible simulation period
- **WHEN** 控制周期为 0.0015 s 而物理步长为 0.001 s
- **THEN** 示例支持层拒绝换算并报告错误，不将其舍入为一个或两个物理步
