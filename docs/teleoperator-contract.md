# Teleoperator 适配指南

主手、遥控器和键盘等主端适配器继承 [Teleoperator](../hal/teleoperator/include/teleoperator.hpp)。
链接 `corobot::corobot`，包含 `teleoperator.hpp` 即可使用。接口遵循 C++17；同一实例的所有调用，包括状态查询，必须由调用方串行化。

## 十个虚接口

| 接口 | 约定 |
| --- | --- |
| `action_features() const` | 返回输出动作的 `FeatureMap`，离线可访问 |
| `feedback_features() const` | 返回可接受反馈的 `FeatureMap`，无反馈能力返回空表 |
| `is_connected() const noexcept` | 返回已知的在线就绪状态 |
| `is_calibrated() const noexcept` | 默认 true，需要标定的主端重写 |
| `connect(bool calibrate = true)` | 打开通信，按需标定，配置，最后报告就绪 |
| `disconnect() noexcept` | 尝试安全停机并释放资源，幂等 |
| `calibrate()` | 默认无操作，需要标定的主端执行零位或行程标定 |
| `configure()` | 设置设备模式和参数，无额外配置时可为空操作 |
| `get_action()` | 返回当前完整动作快照 |
| `send_feedback(const TeleoperatorFeedback&)` | 校验完整反馈后执行硬件专属安全约束并下发，返回 void |

两个标定接口提供默认实现，其余八个接口为纯虚方法。基类保存基础配置、身份与内存标定表；具体设备持有扩展配置和通信句柄，并判断标定是否适用硬件。
实例不可复制或移动。派生类如希望直接调用无参数 `connect()`，应在重写声明中也写 `bool calibrate = true`；默认参数由调用处静态类型决定。

## 连接、标定与清理

构造仅保存软件状态，不能打开通信或执行物理标定。`connect()` 的顺序是打开底层资源、必要时标定、配置、报告就绪。
标定和配置检查底层通信资源，不能要求 `is_connected()` 已经为 true，否则会阻断首次连接。数据入口则先调用受保护的 `require_connected()`。

`connect(false)` 跳过自动标定；需要有效标定才能安全配置的设备仍须拒绝连接。已有有效标定时不重复标定。
键盘等无需标定的设备直接继承默认实现即可，离线调用默认 `calibrate()` 不改变状态。
已连接时重复连接没有副作用；就绪后可以显式调用标定和配置，失败影响设备就绪性时执行安全清理。

资源用 RAII 管理。获取资源、标定或配置失败时，释放已取得资源并传播 `std::runtime_error`。
`disconnect()` 先尝试设备适用的安全状态切换，再释放全部资源；单项安全命令失败也不能阻断后续清理。
派生类析构时，在硬件成员销毁前调用自己的 `disconnect()`；基类析构函数不调用纯虚方法。
未连接仅表示接口不可用，不能解释为物理急停已确认。状态查询不主动承诺发现尚未观察到的断链。

[FakeTeleoperator 声明](../hal/teleoperator/tests/fake_teleoperator.hpp)与[实现](../hal/teleoperator/tests/fake_teleoperator.cpp)
提供可编译的主手示例，包含连接顺序、关闭力矩、标定失败、部分反馈写入失败和清理。
同文件中的 `InputOnlyTeleoperator` 展示默认标定与空反馈能力。这些都是测试替身，不是真实硬件驱动。

## 配置、身份与可选标定文件

子类构造时向基类传入 `TeleoperatorConfig` 和固定类型名，并用 `config_class` 别名绑定自身配置类型。
基础配置包含 `id` 和 `calibration_dir`，基类保存其副本；修改传入的原配置不会改变实例身份或路径。
`teleoperator_type()`、`id()`、`config()`、`calibration_dir()` 和 `calibration_fpath()` 均可离线读取。
类型与 id 必须为非空安全文件名组件，不接受路径分隔符、`.`、`..` 等非法值。

默认根目录为 `calibration/teleoperators`，空根目录也使用此值，与 Robot 的默认路径隔离。
构造固定规范化后的绝对路径，默认文件为 `<calibration_dir>/<teleoperator_type>/<id>.json`。
自定义根目录由调用方负责隔离。构造只计算路径，不创建目录、不读取标定文件或访问硬件。

需要持久化的子类可显式使用以下受保护成员：

| 成员 | 用途 |
| --- | --- |
| `calibration_` | `MotorCalibrationMap` 内存表，保存电机 id、方向模式、零位、范围与单位 |
| `load_calibration(fpath = {})` | 校验并整体加载标定，空路径使用默认文件 |
| `save_calibration(fpath = {}) const` | 校验并安全保存标定，空路径使用默认文件 |

非空路径只覆盖当次操作，不修改实例默认路径。加载和保存不访问硬件，也不自动改变连接状态。
子类可选择在构造、连接或独立的操作中显式调用；基类不强制这些时机，也不因默认路径存在文件就读取它。
因此，不选择加载的主手或键盘不会因该路径的损坏文件而启动失败。显式加载缺失文件则直接报错；若希望缺失时继续未标定运行，应由子类先判断文件是否存在。

物理标定完成后整体更新 `calibration_`，是否保存另行显式决定。加载成功只表示格式、身份与通用参数合法，
子类的 `is_calibrated()` 仍须检查电机集合、方向模式和单位是否适用于当前设备。不会通过持久化辅助方法自动标定或配置硬件。
测试主手在构造和连接中均不读写文件；测试使用显式加载和保存展示恢复流程。

文件格式见 [主端标定 JSON 示例](teleoperator-calibration.example.json)。版本为 1，身份字段使用 `teleoperator_type` 和 `id`；
Robot 仍使用原来的 `robot_type`，两种文件不能直接混用。电机参数与 Robot 格式一致。
加载拒绝未知版本、错误身份、重复字段／电机 id、缺失字段、错误类型、非有限值、空单位及无效行程，失败保留原内存表。

保存时按需创建目录，在 `<目标文件>.tmp/calibration.json` 写入并成功关闭后替换目标；不先删除旧文件。
非法数据、暂存目录占用或文件操作失败会报告异常并保护旧文件，仅清理本次取得的暂存资源。
已有暂存目录不会被覆盖或清空。辅助方法不提供断电恢复协议；进程异常留下的暂存目录须确认无写入者后再处理。

Robot 与 Teleoperator 共用 `hal/common/calibration.cpp` 中的内部序列化和文件替换函数，公共 API 不暴露 JSON 依赖。

## 动作与反馈数据

`TeleoperatorAction` 与 `TeleoperatorFeedback` 是 `RobotAction` 的语义别名，均为 `std::map<std::string, Scalar>`；`Scalar` 只含 float/double。
`FeatureMap` 描述键、dtype、shape 和 unit；这里所有通道均为 float32/float64 标量，shape 为空。
两个 Schema 在实例生命周期内稳定，连接前、连接中及断开后查询均不访问硬件。

测试主手的通道如下：

| 方向 | 通道 | dtype | unit / 范围 |
| --- | --- | --- | --- |
| 动作 | `gripper.pos` | Float32 | rad |
| 动作 | `shoulder_pan.pos` | Float64 | rad |
| 反馈 | `gripper.force` | Float64 | N，示例限制为 [-5, 5] |
| 反馈 | `handle.vibration` | Float32 | 无量纲，示例限制为 [0, 1] |

`get_action()` 返回按值持有的当前完整快照，后续采样或断开不能改写旧结果。缺失通道、多余键、错误类型、NaN、无穷值或无法获取当前状态均抛出 `std::runtime_error`，不使用零值、旧动作或局部数据兜底。
采样同步、超时及频率由具体设备定义，基类不增加线程或硬实时保证。

只有键、精确浮点类型、单位及控制含义都兼容时，动作才能直接交给 `Robot::send_action()`。
类型相同不代表主从设备天然匹配；本接口不自动映射关节、转换单位，也不将机器人观测直接视为反馈。

反馈入口先检查就绪，再调用现有 `validate_action(feedback, feedback_features())` 校验完整字典，随后执行硬件安全策略与写入。
缺失或未知键、float/double 不匹配、非有限值在任何写入前抛出 `std::invalid_argument`，不修改输入和连接状态。
无反馈设备连接后接受空反馈并无操作地返回，拒绝任何非空反馈；非空 Schema 拒绝空反馈。未连接始终优先报 `std::runtime_error`。

安全参考不可用时拒绝不安全写入。观察到断链、写入失败或结果不确定时，抛出 `std::runtime_error` 并使连接失效、清理资源。
多通道反馈不保证物理原子性，不能宣称撤销已经成功的写入。void 正常返回仅说明此次提交成功，不表示设备已到达目标状态。
示例中的力和振动限制只属于测试设备，真实硬件必须提供自身安全约束。

## 验证

主端契约测试位于 [contract_tests.cpp](../hal/teleoperator/tests/contract_tests.cpp)，注册为五个 CTest 分组：

| 测试组 | 验证内容 |
| --- | --- |
| `corobot.teleoperator.types` | 编译期接口约束、离线特征、默认标定与无反馈设备 |
| `corobot.teleoperator.lifecycle` | 初始化顺序、自动或跳过标定、配置条件、重复连接、失败清理、断链和析构 |
| `corobot.teleoperator.action` | 完整采样、类型与有限性、缺失数据、值所有权 |
| `corobot.teleoperator.feedback` | 完整反馈校验、空反馈规则、安全约束、部分写入失败 |
| `corobot.teleoperator.calibration` | 配置快照与路径、可选文件读写、离线往返、身份和参数校验、内存及旧文件保护 |

沿用项目构建环境，在仓库根目录执行 `cmake --build build-release` 和 `ctest --test-dir build-release --output-on-failure`。
测试不连接真实设备；硬件模式、通信超时与物理安全状态仍由具体适配器验证。

2026-10-20 在 Windows x64 使用 MSVC 19.43.34808.0、CMake 3.30.5-msvc23、Ninja 和
nlohmann/json 3.12.0 完成 Release 构建，全部 10/10 个 CTest 分组通过，其中主端包含 22 个运行期用例。
编译期检查覆盖动作与 Robot 类型互通、抽象性、默认标定适配器、虚析构、noexcept 及禁止复制移动。
新模块继承库的 `/W4 /permissive- /utf-8`，主端测试使用相同选项；保留 GCC/Clang 的现有告警分支，本次未运行这些工具链。

本机验证使用 Visual Studio 的 x64 开发环境与 Ninja，在 CMake 配置时指定
`-DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH=F:/code/Corobot/.tools/json-install`。
依赖只安装到仓库忽略的 `.tools/` 缓存，项目配置过程没有新增联网下载行为。
