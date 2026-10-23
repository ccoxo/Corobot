# Robot 适配指南

机器人接口与测试位于 `hal/robot/`，内部标定读写与 Teleoperator 共用 `hal/common/calibration.cpp`。从 [robot.hpp](../hal/robot/include/robot.hpp) 阅读基类；方法旁的注释说明各自职责。

## 基类只负责公共部分

- 保存配置、机器人类型、实例 id 和位置保持能力。
- 构造时只初始化元数据和默认标定路径，不创建目录、读取文件或连接硬件。
- 提供受保护的 `calibration_`、`load_calibration()`、`save_calibration()` 和 `require_connected()`。
- 声明连接、配置、观测、动作等核心纯虚方法；标定是可选能力，`is_calibrated()` 默认返回 true，`calibrate()` 默认无操作。

具体子类用 `using config_class = SpecificRobotConfig` 绑定配置，在构造时把固定类型名传给 Robot。
基类保存公共配置字段，子类自行保存端口、波特率等完整配置。默认路径仍为
`<calibration_dir>/<robot_type>/<id>.json`；空根目录使用 `calibration`，路径在构造时固定。

## 子类负责硬件行为

`connect` 获取资源，按参数判断是否校准，然后配置硬件。任何初始化失败都清理已获取资源。
无需标定的子类直接继承默认标定方法即可连接和读写。`connect(false)` 跳过自动校准；仅对确实依赖标定才能安全运行的硬件，由子类拒绝缺少必要标定的连接。

观测与动作入口先调用 `require_connected()`。`disconnect()` 安全停机并释放资源，允许重复调用，不抛异常。
具体子类析构时调用自己的 disconnect；C++ 基类析构函数不调用派生类纯虚方法。句柄使用 RAII 成员兜底。
同一实例由调用方串行访问。通信丢失、校准/配置失败和动作下发失败均须清理并使连接失效。

[FakeRobot](../hal/robot/tests/fake_robot.hpp) 和 [实现](../hal/robot/tests/fake_robot.cpp) 是可编译的小型示例，展示上述流程，不是设备驱动或通用仿真框架。

## 数据与安全动作

`RobotObservation` 和 `RobotAction` 都是扁平 `std::map`。前者包含 float、double 或 ImageFrame，后者只包含 float/double。
`FeatureMap` 描述 dtype、shape、unit；标量 shape 为空，图像为 HWC。两个 Schema 接口无需连接设备即可调用。
`ImageFrame` 是普通结构体，直接拥有 `vector<byte>` 图像数据；后续采样或断开不会覆盖已返回帧。副本也拥有独立数据。
RGB 使用 uint8 三通道，深度使用 uint16 或 float32 单通道。适配器负责缓冲区布局、长度和单位与 Schema 一致。

采样同步、相机时间戳和超时属于具体硬件实现。基类不强制统一时间戳协议，但子类必须返回同一采样周期的完整观测，缺失必要数据时报告错误。
需要 DDS 借用样本或额外采样元数据时，在对应子类扩展。

`validate_action` 检查完整键集、float/double 类型和有限值，在写入任何执行器前拒绝非法动作。
`ensure_safe_goal_position` 根据当前位置、绝对范围和单步增量裁剪；`clamp_command` 可用于速度/扭矩范围。
当前参考状态必须由驱动确认有效。驱动单位换算和量化也由子类负责，量化后仍需满足边界。
`send_action` 返回实际下发目标，不修改输入；部分写入失败不能返回成功动作，更不能假定已经撤销发送。

## 标定读写

需要标定的子类才重写 `calibrate()` 和 `is_calibrated()`，并按需调用受保护的加载/保存方法。基类不自动加载，即使默认路径存在损坏文件，也不影响无需标定的设备。
示例 FakeRobot 仅在 `needs_calibration` 为 true 时于构造中加载已有文件；缺失文件保留空表，损坏文件直接报错。目录由保存操作按需创建。
子类在 calibrate 中收集并检查数据，完成后整体更新 `calibration_`；物理校准不隐式保存。
`is_calibrated()` 负责判断电机集合、模式和设备对应关系，基类不增加校验 hook。

持久化仍使用现有版本 1 格式，见 [示例 JSON](calibration.example.json)。空路径参数选默认路径，显式参数只影响本次调用。
加载会检查文件格式、实例身份、重复字段/id、有限参数和有效范围；失败不改变原表。加载数据不等于已在物理设备上应用。
保存使用标准文件流写入同一文件系统的临时文件，关闭成功后替换目标，保留失败时的旧文件。
临时目录为 `<目标路径>.tmp`，已存在时报告占用错误，不覆盖其中内容；进程异常退出留下的临时目录需在确认无写入者后清理。
不提供文件操作框架、故障注入 hook 或断电恢复协议。

`supports_position_hold` 默认 false；子类启用时须覆盖关节和夹爪，并采用自己的故障停机策略。
电机向导、IK、底盘控制、DDS、急停锁存和心跳等专有功能不进入通用基类。
