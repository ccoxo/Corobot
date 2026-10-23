# robot-data-control Specification

## Purpose

约束机器人观测、动作与离线数据描述的公共语义，使录制器、共享内存规划器和策略调用方能够准确解释扁平化数值与图像数据，并区分请求动作、实际下发目标及未成功执行的控制操作。

## Requirements

### Requirement: Typed flat schemas available offline
`FeatureMap` SHALL 以稳定的扁平字符串键描述值类型、形状及有物理意义的单位；标量支持 float32/float64 且形状为空，RGB 图像为 uint8 的 `(H,W,3)`，深度图为 uint16 或 float32 的 `(H,W,1)`。Schema SHALL 在构造后、未连接时可读取，不触发硬件访问，且同一实例存活期间保持稳定。`RobotObservation` SHALL 是标量或图像的扁平字典，`RobotAction` SHALL 是标量的扁平字典；具体子类 SHALL 保证运行时键、类型和形状与各自 Schema 一致。图像 SHALL 使用拥有数据的值结构体；通用基类不要求额外的观测校验器。

#### Scenario: Preallocate without hardware
- **WHEN** 未连接实例声明 `shoulder_pan.pos`、`laptop` 和 `wrist_depth` 观测键
- **THEN** 调用方能获取数值类型、图像尺寸与单位，且没有设备被打开

#### Scenario: Frame layout mismatch
- **WHEN** 设备返回与声明尺寸或元素类型不同的图像
- **THEN** 观测调用抛出运行时异常，不返回伪装成合法 Schema 的数据

### Requirement: Coherent observation snapshot
具体子类的 `get_observation` SHALL 返回同一采样周期的完整快照，包含本体状态和配置中所有相机的最新有效数据。采样同步、时间映射、超时与图像布局 SHALL 由设备实现负责；通用观测字典不强制附加时间戳协议。无法取得必要数据时 SHALL 抛出 `std::runtime_error`，不得返回伪装完整的局部观测。

#### Scenario: Coherent multi-source observation
- **WHEN** 子类成功获取本体状态和配置相机的有效数据
- **THEN** 返回与离线 Schema 一致的完整扁平字典

#### Scenario: Missing or stale camera data
- **WHEN** 一路必要相机没有可用于当前采样周期的有效数据
- **THEN** 子类在其采样截止时间内报告运行时错误，不返回局部快照

### Requirement: Observation buffer lifetime
已返回图像数据 SHALL 在其观测对象或共享所有者存活期间有效且不可被后续采样或断开操作覆盖；公共观测接口 SHALL 不返回无所有权的临时驱动缓冲区视图。

#### Scenario: Retain frame across disconnect
- **WHEN** 调用方保留观测后再次采样并断开机器人
- **THEN** 先前图像字节仍有效且未改变

### Requirement: Validate before hardware writes
`send_action` SHALL 先检查连接，再校验全部动作。动作键集 SHALL 精确匹配动作 Schema；缺失键、未知键、类型错误、NaN 或无穷值 SHALL 抛出 `std::invalid_argument`，且不写入任何执行器。空动作仅在动作 Schema 为空时合法。

#### Scenario: Invalid multi-channel command
- **WHEN** 一个通道有效但另一通道缺失或含 NaN
- **THEN** 整个动作在任何执行器写入之前被拒绝

### Requirement: Safe command and returned target consistency
动作下发前 SHALL 按硬件配置执行绝对位置范围、单步位置增量及适用的速度/扭矩限制；位置增量 SHALL 基于新鲜测量位置。安全参考不可用、过期、非有限或安全约束无可行交集时 SHALL 拒绝下发并抛出运行时异常。`send_action` 成功返回值 SHALL 是裁剪并完成驱动量化/单位转换后实际下发目标的公共单位表示，不修改输入，不返回未裁剪请求，也不冒充执行后的实测位置。没有新指令时 SHALL 不隐式重发上次动作。

#### Scenario: Position clipping
- **WHEN** 新鲜当前位置为 1.0 rad，最大单步增量为 0.1 rad，绝对范围允许该增量，请求目标为 1.5 rad
- **THEN** 发送不超过 1.1 rad 的可表示目标，并返回与实际驱动命令对应的最终目标

#### Scenario: Quantized target
- **WHEN** 安全目标无法由编码器或驱动命令精确表示
- **THEN** 采用仍满足安全边界的可表示值，并返回该值而非量化前的浮点值

#### Scenario: Unsafe reference
- **WHEN** 无法取得新鲜位置或安全边界无可行交集
- **THEN** 不下发动作并抛出运行时异常

### Requirement: Failed dispatch cannot appear successful
某执行器写入失败或投递结果不确定时，`send_action` SHALL 抛出 `std::runtime_error`，不返回成功动作，并启动适配器安全停机与连接失效流程。契约 SHALL 不承诺多执行器写入的物理原子性；调用方 SHALL 不将失败请求记录为成功执行。

#### Scenario: Partial bus write failure
- **WHEN** 第一电机写入成功而第二电机写入失败
- **THEN** 不返回完整成功动作，执行安全清理并标记连接失效，不声称撤销了第一电机已收到的命令

