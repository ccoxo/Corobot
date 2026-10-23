# Design

## Context

动机见 [proposal.md](proposal.md)。现有 `src/robot/include/corobot/robot.hpp` 使用公共纯虚接口、默认标定行为、受保护的连接检查，以及禁止复制和移动的资源所有权约定。`robot_types.hpp` 已提供 `FeatureMap`、`Scalar` 和 `RobotAction`，`safety.cpp` 中的 `validate_action` 可检查完整键集、精确浮点类型、标量 shape 和有限值。

根 CMake 当前只引入 `src/robot`，该目录创建 `corobot` 静态库及 `corobot::corobot` 别名。测试采用普通 C++ 可执行文件和 CTest 分组，无额外测试框架。现有工作区包含 Robot 变更归档与主规格文件，作为本次参考，不在本次变更中调整。

## Goals / Non-Goals

**Goals:**
- 将用户给出的 Python 风格 Property/dict 契约映射到现有 C++17 API 风格，保证动作可与 Robot 类型直接互通。
- 用独立主端接口与最小测试适配器明确资源、采样、反馈和失败行为。
- 将硬件校验放在适配器公开入口，沿用现有工具，避免内部重复防御。

**Non-Goals:**
- 不让 `Teleoperator` 继承 `Robot`，不创建共享设备父类或生命周期模板框架。
- 基础配置与标定持久化作为可选公共支持；具体适配器持有扩展配置并决定是否加载、何时保存，不引入 Robot 的位置保持能力。
- 不引入主从配对、单位转换、控制循环、网络协议、后台线程或统一反馈限幅算法。

## Decisions

### 1. 十个虚方法与可选标定默认值

在 `src/teleoperator/include/corobot/teleoperator.hpp` 定义 `Teleoperator`，声明如下接口；完整契约在规格与头文件中文注释中表达。

| 接口 | C++ 签名 | 实现方式 |
| --- | --- | --- |
| action_features | `FeatureMap action_features() const` | 纯虚 |
| feedback_features | `FeatureMap feedback_features() const` | 纯虚 |
| is_connected | `bool is_connected() const noexcept` | 纯虚 |
| is_calibrated | `bool is_calibrated() const noexcept` | 默认 true，可覆盖 |
| connect | `void connect(bool calibrate = true)` | 纯虚 |
| disconnect | `void disconnect() noexcept` | 纯虚 |
| calibrate | `void calibrate()` | 默认无操作，可覆盖 |
| configure | `void configure()` | 纯虚 |
| get_action | `TeleoperatorAction get_action()` | 纯虚 |
| send_feedback | `void send_feedback(const TeleoperatorFeedback& feedback)` | 纯虚 |

增加受保护的配置构造函数和 `require_connected() const`，以及公共虚析构函数；删除复制和移动操作。构造保存 `TeleoperatorConfig` 基础字段和固定的 `teleoperator_type`，提供只读查询；子类以 `config_class` 别名绑定完整配置。连接检查在 `teleoperator.cpp` 实现，保持头文件以契约为主。无反馈设备仍实现反馈接口，通过空 Schema 明确能力。派生类如需支持直接调用 `connect()`，在重写声明中也提供相同默认参数，避免 C++ 默认参数不随虚分派的问题。

选择与 Robot 一致的两个标定默认方法，而不是强制键盘实现空标定。其余方法保持纯虚，使每种主端显式承担硬件行为。没有采用非虚公共包装器加内部 hook，因为用户明确要求虚接口，现有 Robot 也是同一风格。

### 2. 直接复用数据类型，不迁移 Robot 头文件

新增 `teleoperator_types.hpp`，包含现有 `corobot/robot_types.hpp`，定义 `TeleoperatorAction = RobotAction` 和 `TeleoperatorFeedback = RobotAction` 两个语义别名。描述使用现有 `FeatureMap`；当前只允许 float32/float64 标量，单位放在 `FeatureSpec::unit` 中。例如动作位置为 rad、力为 N、扭矩为 N·m；振动的单位或无量纲范围由适配器声明。

直接复用避免重新定义不兼容字典。另一个方案是抽出公共 `device_types.hpp`，但这会扩大到 Robot 头文件迁移，当前不需要。别名不提供强类型隔离，调用方须依赖各自 Schema 区分动作与反馈。键盘输出可表示为浮点动作通道，本次不扩大 `Scalar` 的 bool/int 类型集合。

### 3. 派生类负责硬件生命周期，区分通信打开和就绪

采用 Robot 的流程：获取 RAII 通信资源 → 必要时标定 → 配置 → 就绪。`is_connected()` 表示整体在线就绪；`configure()` 和需要通信的 `calibrate()` 检查自身底层资源，不调用仅用于数据入口的 `require_connected()`，避免连接尚未完成时错误拒绝初始化。

`connect(false)` 只跳过自动标定，不绕过硬件安全条件。无标定概念继承默认实现；需要标定的适配器自己判断有效性，并决定未标定时能否安全配置。基类不自动读写文件，持久化辅助方法只在子类显式调用时访问文件系统。

初始化失败、已观察到的通信失效或反馈写入失败由适配器清理资源并抛出运行时异常。派生析构函数在成员销毁前调用自己的幂等 `disconnect()`；基类析构函数不调用纯虚方法。断开中单项安全命令失败不得阻断其他资源释放，也不能宣称安全命令已经生效。无需引入状态机类、锁或后台探活。

### 4. 复用完整字典校验，区分输入错误与采样错误

反馈公开入口先调用 `require_connected()`，再复用 `validate_action(feedback, feedback_features())` 检查全部输入，最后应用设备安全规则并写入。复用已有函数虽保留了 action 命名，但避免新增同逻辑校验器或修改现有 Robot API。

对于 `get_action()`，适配器采集完整快照，复用校验函数时仅将其针对采样结果抛出的 `std::invalid_argument` 转为 `std::runtime_error`，因为该错误来自设备数据而非调用参数；不宽泛捕获所有异常进行静默兜底。返回值按值持有，不建立缓存回退策略。

反馈空 Schema 加空参数自然通过现有校验；空 Schema 加非空参数或非空 Schema 加空参数均失败。非法反馈不影响连接。安全参考缺失拒绝写入；写入失败或结果不确定则清理并使连接失效。`void` 返回避免虚构“实际反馈目标”的统一含义，正常返回只代表本次提交成功。

### 5. 延用现有构建目标和测试模式

根 CMake 在 `src/robot` 之后增加 `src/teleoperator`。新目录通过 `target_sources(corobot PRIVATE ...)` 和 `target_include_directories(corobot PUBLIC ...)` 接入既有目标，复用 C++17、编译告警和 include 路径；不创建第二套库层次。

新增独立的主端测试可执行文件与 `corobot.teleoperator.*` CTest 分组。最小有反馈主手替身记录资源、调用顺序、读写次数和故障；另一个无标定、无反馈替身直接继承默认标定方法。覆盖编译期契约和三个规格文件中的运行期场景，不构建通用模拟器。类型互通通过编译期断言验证，必要的调用示例说明 Schema 匹配条件，不实现完整主从控制器。

所有新增代码与 API 文档使用简体中文；注释遵循仓库 `/* ... */` 风格，头文件描述契约，源文件仅补充内部决策。新增文件为 UTF-8 无 BOM。

### 6. 可选身份配置与标定持久化

`TeleoperatorConfig` 保存 `id` 和 `calibration_dir`，具体配置可继承扩展。基类构造验证非空类型与实例标识、固定规范化绝对路径，不创建目录、不加载文件、不访问硬件。默认根目录为 `calibration/teleoperators`，避免与 Robot 的默认根目录混用；默认文件为 `<calibration_dir>/<teleoperator_type>/<id>.json`。显式根目录由调用方负责隔离。`config()` 只暴露保存的基础字段。

基类提供受保护的 `MotorCalibrationMap calibration_`、`load_calibration(fpath = {})` 和 `save_calibration(fpath = {}) const`。空路径选默认文件，显式路径只影响本次调用。加载只更新内存表，不配置硬件或自动判定设备已标定；子类决定文件加载策略与硬件适用性。无标定设备即使存在损坏文件也不受影响。

JSON 使用版本 1，根字段为 `schema_version`、`teleoperator_type`、`id`、`motors`。电机格式复用 Robot 的 id、方向模式、零位、范围及单位。严格检查身份、重复字段和电机 id、数值类型与有效范围；失败保留原内存表。保存校验后写入同目录临时文件，成功关闭后替换目标，失败保留旧文件，不隐式保存物理标定结果。

将现有 Robot 的文件逻辑提取到 `src/common/calibration.hpp/.cpp` 的内部函数，由两种基类调用；身份字段名区分 `robot_type` 与 `teleoperator_type`。不引入公共持久化类或通用设备父类，不复制整套 JSON 校验与平台替换代码。Robot 的文件格式和默认路径保持兼容。

## Risks / Trade-offs

- [纯虚接口不能强制子类遵守运行流程] → 用头文件契约、最小适配示例和故障测试约束后续设备实现，保持与 Robot 一致。
- [复用类型仍依赖 robot_types.hpp 文件名，反馈与动作可相互赋值] → 当前避免迁移成本，入口精确校验 Schema，文档强调类型相同不等于物理含义兼容。
- [`disconnect() noexcept` 无法向调用方抛出停机失败] → 保证所有资源清理，明确 false 不代表物理停机确认；专有诊断留给具体驱动。
- [键盘事件、振动范围和主手安全限值不同] → 适配器负责映射为声明动作、表达单位并执行对应安全策略，不在基类硬编码关节或力反馈算法。

## Migration Plan

此次为尚未发布的主端 API 增量；本变更内的测试适配器改为向基类传入配置和类型，其他 Robot 适配器不需迁移。实现可选持久化时先提取内部共享函数，再接入主端并补充契约测试与指南。运行完整 Release 构建与 CTest，尤其保留 Robot 标定回归；Robot API、默认路径和标定格式保持原样。回退需一并恢复 Robot 对原内部文件实现的调用。
