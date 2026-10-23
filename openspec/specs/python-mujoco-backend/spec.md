# python-mujoco-backend Specification

## Purpose

在独立 Python 进程中提供受 C++ 控制端驱动的 MuJoCo 仿真能力，统一模型生命周期、执行器目标、固定步长推进和完整状态输出，使无硬件测试能够区分命令接受、物理运动与读取结果。

## Requirements

### Requirement: Explicit model loading and supported control scope

后端 SHALL 显式加载配置的模型并验证关节与执行器映射。首版 SHALL 支持单场景、单从端机器人，以及直接传动、gear 为 1 的单自由度转动或移动关节位置执行器。不支持的关节、控制方式、重复执行器映射或缺失名称 SHALL 在就绪前报错。

#### Scenario: Unsupported actuator mapping
- **WHEN** 配置将位置动作映射到未支持的力矩执行器或不存在的关节
- **THEN** 后端不报告设备就绪，并返回明确配置错误

### Requirement: Configure without unexpected motion

配置 SHALL 将受控执行器目标对齐当前关节位置，不推进物理时间。正常接收目标 SHALL 只更新执行器控制输入；直接写入关节位置 SHALL 仅用于初始化或重置。

#### Scenario: Nonzero initial posture
- **WHEN** 模型初始关节位置非零并完成配置
- **THEN** 初始目标与当前位置一致，配置不会将关节瞬移或命令其跳向零位

#### Scenario: Set a distant target
- **WHEN** 后端接受不同于当前位置的合法目标，但没有收到步进请求
- **THEN** 执行器目标改变，关节位置和仿真时间不变

### Requirement: Serialized explicit physics progression

后端 SHALL 仅在当前会话合法步进请求到达时执行指定数量的固定物理步。动作写入、状态读取、重置与步进 SHALL 串行访问同一场景状态；DDS 发现、接收回调、轮询或渲染 SHALL 不自行推进物理时间。控制周期与物理步长不满足约定的整数倍关系时 SHALL 拒绝运行，不静默取整。

#### Scenario: Idle backend
- **WHEN** 服务保持运行但没有合法步进请求
- **THEN** 仿真时间保持不变，即使持续收到状态读取请求

#### Scenario: Non-integral control period
- **WHEN** 配置的控制周期无法表示为正整数个物理步
- **THEN** 初始化或运行配置失败，提示步长不兼容

### Requirement: Complete owned state snapshot

状态输出 SHALL 包含协商关节的完整位置与速度、仿真时间、状态序号及最近应用的动作序号，数值 SHALL 有限。一个状态快照 SHALL 对应同一仿真时刻并拥有独立数据；重复读取未变化状态不得伪造物理推进。状态序号 SHALL 标识物理状态更新，而不是网络读取次数。

#### Scenario: Snapshot retained across stepping
- **WHEN** 调用方保存一次状态后继续步进
- **THEN** 原状态数据保持不变，新结果反映更新后的场景

#### Scenario: Repeated read
- **WHEN** 未步进也未重置时多次请求状态
- **THEN** 仿真时间和状态序号不变，响应仍与各自读取请求正确关联

### Requirement: Faults cannot appear as successful simulation

模型运行异常、非有限状态或异常自动恢复 SHALL 产生失败结果并停止该会话继续执行。后端 SHALL 不以默认零值、旧快照或偷偷重置后的状态伪装为成功步进。故障恢复 SHALL 通过显式重置或服务重启及新会话完成。

#### Scenario: Invalid simulation state
- **WHEN** 物理步进产生非法数值或触发异常恢复
- **THEN** 该请求报告失败，后续动作与步进被阻止，直到完成明确恢复流程

### Requirement: Reset and reproducible headless validation

重置 SHALL 恢复明确的初始模型状态、初始目标和仿真时间，清理上一会话的运行状态。后端 SHALL 支持无窗口运行。在固定模型、依赖版本、初始状态和输入序列下，测试 SHALL 能以约定数值容差比较重复运行的结果，不要求跨平台逐位一致。

#### Scenario: Repeat after reset
- **WHEN** 两次运行均从同一初始状态执行相同目标和步数序列
- **THEN** 时间推进一致，关节状态在指定容差内一致，旧会话消息不会影响第二次运行
