# Design

## Context

初版实现把抽象基类扩展成了通用校验与测试框架。用户提供了清晰的 Python Robot 参考，并明确要求减少防御性代码；本设计据此收缩，保留原始硬件接口契约。

## Goals / Non-Goals

**Goals:** 一个可直接阅读的 Robot 类，简单类型和少量必要辅助函数；方法旁说明责任，构造初始化公共状态。

**Non-Goals:** 不实现具体硬件、采样调度框架、统一时钟协议、驱动量化框架或文件故障注入设施。

## Decisions

### 1. 直接的类结构

`src/robot/include/corobot/robot.hpp` 包含公共纯虚方法、只读元数据、保护级标定表及加载/保存函数。
`robot.cpp` 集中实现构造、连接前置检查和 JSON 持久化；移除额外校验 hook 和 setter。
构造仅初始化 `<calibration_dir>/<robot_type>/<id>.json` 路径，不创建目录、读取文件或访问硬件。需要标定的子类按需加载已有文件，保存时才创建必要目录。
仅检查通用文件数据合法性；子类在 is_calibrated/connect 判断标定与硬件是否匹配，避免在基类构造中调用派生虚方法。

具体类以 RobotConfig 派生类型作为 config_class，保存完整配置；基类仅保存公共配置。
连接、配置、观测和动作等核心硬件方法仍为纯虚；标定可选，基类 is_calibrated 默认返回 true，calibrate 默认无操作。需要标定的子类重写这两个方法并自行检查标定有效性。
具体析构在其硬件成员存活时执行 disconnect；基类析构不调用纯虚方法。
复制和移动仍被禁用，防止硬件所有权被意外复制。

### 2. 普通值类型

`RobotObservation` 直接为 `map<string, variant<float,double,ImageFrame>>`，`RobotAction` 为 `map<string, variant<float,double>>`。
FeatureMap 保留 dtype、shape、unit 的离线描述。ImageFrame 仅有 dtype、HWC shape 和拥有数据的 vector<byte>。
不再提供通用观测校验器或强制时间字段；具体驱动负责完整采样、同步、数据布局、超时和时间元数据。
图像值复制可能比共享所有权昂贵，当前优先简单明确；有实测需要时再由专用硬件扩展零拷贝接口。

### 3. 必要安全边界

保留 require_connected、validate_action、ensure_safe_goal_position 和 clamp_command。
动作全量检查后再写入，使用有效测量参考限幅；具体驱动负责单位换算/量化并返回真正发送的目标。
硬件失败不能返回成功动作，校准/配置失败也不能留下可用的半初始化连接。
不把这些物理安全职责作为精简对象。

### 4. 普通文件流保存标定

保留版本 1 JSON 的类型/id 身份、电机表和单位，以兼容已有示例及文件。
加载先解析临时表，检查字段、重复键/id、有限值及范围后整体更新。
保存用 ofstream 写入目标旁独占创建的 `.tmp` 目录，成功关闭后以同一文件系统重命名替换。
Windows 使用 MoveFileExW 的替换标志，POSIX 使用 filesystem::rename；失败清理自己创建的临时内容并保留旧目标。
不再封装独立文件类，也不添加故障注入 callback。临时目录被占用时报告错误，进程异常退出后的恢复由调用方处理。

### 5. 小型具体示例和回归测试

模块保留两个实现源文件 robot.cpp/safety.cpp，公共头文件和测试均位于 src/robot 下。
测试用 FakeRobot 展示一个 RAII 连接、条件校准、读写和安全清理；使用布尔失败条件覆盖关键路径，不建立多传感器仿真器。
5 组 CTest 覆盖离线数据、生命周期、观测、动作和文件持久化；Debug/Release 均运行。

## Risks / Trade-offs

- 纯虚方法的正确性仍取决于子类；真实硬件需要对应的设备测试。
- 图像值复制有成本；当前无零拷贝或硬实时承诺。
- 显式加载标定只说明文件合法，不说明硬件已应用；需要标定的子类通过 is_calibrated 判断适用性。
- 不承诺断电持久性；异常退出遗留的 `.tmp` 目录不能自动判断是否可删除。

## Migration Plan

基类不再自动加载标定；需要标定的子类自行选择在构造或连接时加载，无需标定的子类不必实现标定方法。调用方把观测的 `.values` 访问改为直接访问 map，图像字节访问改为 `.data`。
移除的观测校验/时间协议和量化辅助函数没有外部调用者；需要这些功能的真实驱动自行定义。
JSON 格式和默认路径不变；更新现有文档与测试，不新增兼容层。
