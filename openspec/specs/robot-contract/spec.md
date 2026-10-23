# robot-contract Specification

## Purpose

为不同物理形态的机器人提供统一、可测试的 C++ 硬件接口，使控制与采集调用方能够依赖一致的生命周期、资源所有权、实例身份及扩展边界，而无需了解具体总线或驱动实现。

## Requirements

### Requirement: Abstract hardware interface
系统 SHALL 提供不可直接实例化的 `Robot` 基类，所有硬件适配器 SHALL 派生自该类并实现以下公共纯虚方法：`void connect(bool calibrate = true)`、`void disconnect() noexcept`、`bool is_connected() const noexcept`、`RobotObservation get_observation()`、`FeatureMap observation_features() const`、`RobotAction send_action(const RobotAction&)`、`FeatureMap action_features() const`、`void configure()`。基类 SHALL 提供可覆盖的默认标定方法：`void calibrate()` 无操作，`bool is_calibrated() const noexcept` 返回 true；无需标定的子类 SHALL 无须重写它们。基类 SHALL 提供公共虚析构函数且不抛异常。

#### Scenario: Incomplete adapter is abstract
- **WHEN** 子类未实现任一核心纯虚方法
- **THEN** 编译期禁止实例化该子类

#### Scenario: Polymorphic use
- **WHEN** 完整适配器由 `Robot` 指针持有
- **THEN** 核心接口调用分派至该适配器，并支持经基类指针安全销毁

### Requirement: Exclusive resource lifecycle
机器人 SHALL 独占其硬件句柄，不可复制或移动。基类构造过程 SHALL 仅初始化身份和标定路径，不创建标定目录、读取标定文件、调用派生类虚方法或打开硬件。标定文件加载 SHALL 由需要标定的子类按需执行。`connect` SHALL 在完成资源获取、所需校准和运行期配置后才报告连接成功；初始化任一步骤失败 SHALL 释放本次获得的全部资源、进入未连接状态并传播运行时异常。已连接时重复 `connect` SHALL 无副作用地返回。

#### Scenario: Partial connection fails
- **WHEN** 总线已打开但相机获取、校准或配置失败
- **THEN** 已获取资源全部释放，执行适用的安全停机，连接状态为 false，调用方收到 `std::runtime_error`

#### Scenario: Duplicate connect
- **WHEN** 已连接实例再次收到 `connect(true)`
- **THEN** 不重复获取资源、校准或配置，保持既有连接

### Requirement: Deterministic shutdown
`disconnect` SHALL 幂等且不抛异常，先尝试硬件专属安全停机（如安全卸载扭矩或机械抱闸），再释放所有句柄并将状态置为未连接。单项清理失败 SHALL 不阻止其余清理。销毁具体实例 SHALL 执行等效清理。连接状态为 false 仅表示接口不可用，SHALL 不被解释为物理急停已获确认。

#### Scenario: Cleanup failure and repeated shutdown
- **WHEN** 一项停机操作失败，随后再次断开或销毁实例
- **THEN** 其余资源仍被释放，无异常逸出，无重复释放，连接状态为 false

### Requirement: Disconnected operation rejection
`is_connected` SHALL 无异常返回当前已知的连接有效性。未连接时调用 `get_observation` 或 `send_action` SHALL 直接抛出 `std::runtime_error`，不读取传感器或下发动作。运行中发现通信失效 SHALL 使连接失效并进入清理流程；查询 SHALL 不宣称检测尚未观察到的物理故障。

#### Scenario: Access before connect or after disconnect
- **WHEN** 实例未连接且调用观测或动作接口
- **THEN** 收到 `std::runtime_error`，底层读写次数不增加

#### Scenario: Communication failure during operation
- **WHEN** 已连接实例的硬件读写发现连接丢失
- **THEN** 本次操作抛出运行时异常，实例转为未连接并执行安全清理

### Requirement: Instance metadata and typed configuration
每个适配器 SHALL 提供稳定的 `robot_type` 类型标识（`name` 如暴露则为同义值）、唯一实例 `id`、只读配置、`supports_position_hold`、`calibration_dir` 和 `calibration_fpath`。具体子类 SHALL 以 `RobotConfig` 派生类型作为 `config_class` 编译期别名并由该类型构造。默认标定路径 SHALL 为 `<calibration_dir>/<robot_type>/<id>.json`；自动路径中的类型和实例标识 SHALL 非空且不得包含路径分隔符或 `.`、`..` 路径组件。位置保持能力 SHALL 覆盖所有宣称支持的关节及夹爪，仅表达连接有效时无新动作的能力，不覆盖故障策略。

#### Scenario: Offline metadata and distinct instances
- **WHEN** 离线构造相同机器人类型的两个不同 id 实例
- **THEN** 可读取元数据，其类型标识相同、默认标定文件路径不同且都位于配置根目录下

#### Scenario: Wrong configuration type
- **WHEN** 调用方将其他机器人类型的配置传给具体适配器构造函数
- **THEN** 编译期拒绝该调用

### Requirement: Optional extensions remain outside core
电机 ID/波特率向导、IK、底盘映射、步态、DDS 借用样本、急停锁存和租约心跳 SHALL 由需要它们的子类扩展，通用 `Robot` 使用者 SHALL 不依赖这些接口或相关中间件。基类 SHALL 不承诺并发调用安全或硬实时性；调用方 SHALL 串行化同一实例的访问，包括状态查询。

#### Scenario: Minimal adapter integration
- **WHEN** 不具备底盘或 DDS 的机械臂适配器实现核心接口
- **THEN** 无须提供专有扩展即可接入通用控制与采集调用

