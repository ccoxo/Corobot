# cpp-teleoperation-control Specification

## Purpose

在 C++ 中统一主从动作映射与控制流程，使仿真设备和未来的真实设备通过已有主端及机器人接口参与同一控制链路，并通过明确的周期顺序和失败清理规则验证无硬件条件下的控制行为。

## Requirements

### Requirement: Explicit scalar action mapping

动作映射 SHALL 在 C++ 中执行，并在控制启动前验证主端与从端 Schema。首版 SHALL 支持显式的一对一通道映射、比例与偏置变换，以及 float32/float64 转换。配置 SHALL 完整覆盖目标通道，声明源和目标单位；未知源键、重复目标、缺失目标及非法转换参数 SHALL 被拒绝。映射 SHALL 不根据名称猜测单位或控制含义。

#### Scenario: Different names and scalar types
- **WHEN** 主端提供 float32 的角度通道，而映射明确配置对应 float64 弧度目标通道和换算比例
- **THEN** 输出采用目标键、目标类型与目标单位，且可通过从端动作 Schema 校验

#### Scenario: Incomplete mapping
- **WHEN** 映射缺少一个从端动作通道或两个映射项写入同一目标
- **THEN** 启动失败，不进入控制周期、不发送动作

### Requirement: Validate mapped action before dispatch

每次映射 SHALL 验证输入符合主端 Schema，并产生完整且有限的目标动作。数值转换导致非有限结果或超出目标浮点类型可表示范围时 SHALL 报错。设备位置限制 SHALL 由从端适配器执行，映射 SHALL 不以丢弃通道或填零掩盖错误。

#### Scenario: Conversion overflow
- **WHEN** 有限输入经比例变换后无法以目标类型有限表示
- **THEN** 本周期报错，从端动作发送次数不增加

### Requirement: Ordered control cycle

C++ 控制循环 SHALL 按读取主端、动作映射、发送从端目标、执行注入的周期推进操作、读取从端观测的顺序执行。一次周期的任一步骤失败 SHALL 阻止后续步骤和下一周期执行。周期推进方式 SHALL 显式提供；通用机器人基类 SHALL 不因仿真接入而增加物理步进接口。

#### Scenario: One synchronous simulation cycle
- **WHEN** 动作确认成功且同步步进返回完成
- **THEN** 才读取本周期观测并允许下一次主端采样

#### Scenario: Failed action acknowledgement
- **WHEN** 从端目标下发失败或结果不确定
- **THEN** 不发出该周期步进请求，不开始下一周期

### Requirement: Session startup and cleanup

控制会话 SHALL 管理本次启动建立的主从连接，任一连接或初始化步骤失败时 SHALL 清理已获得的连接。运行异常和正常停止 SHALL 停止周期调度并尝试断开双方，单项清理失败不得阻止另一设备清理。运行异常 SHALL 被明确报告，不能转为成功结束。

#### Scenario: Follower connection fails
- **WHEN** 主端连接成功后从端连接失败
- **THEN** 主端被断开，控制循环未启动，调用方收到初始化失败

#### Scenario: Runtime observation failure
- **WHEN** 动作和步进完成后无法取得完整观测
- **THEN** 本次运行报告失败并清理双方，不用旧观测继续运行

### Requirement: Hardware-free reproducible input

示例 SHALL 提供按控制周期索引产生确定性动作的 C++ 主端实现。相同轨迹配置和周期序列 SHALL 产生相同输入，不依赖墙钟执行速度；示例 SHALL 通过现有 Teleoperator 接口接入。

#### Scenario: Different host execution speeds
- **WHEN** 相同轨迹分别在快慢两次仿真运行中执行相同周期数
- **THEN** 主端输出序列一致，输入不因网络等待时间而跳过轨迹点
