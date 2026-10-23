# teleoperator-contract Specification

## Purpose

为主手、遥控器和键盘等主端设备提供统一的 C++ 抽象接口，明确连接就绪、可选标定、运行期配置和安全断开的可观察行为，使调用方能在不依赖具体通信协议的情况下管理设备生命周期。

## Requirements

### Requirement: Instance metadata and typed configuration

基类 SHALL 保存 `TeleoperatorConfig` 的基础字段、固定的 `teleoperator_type` 和实例 `id`，并通过只读方法暴露配置、类型、身份、`calibration_dir` 和 `calibration_fpath`。子类 SHALL 以 `config_class` 绑定自己的配置类型。类型与 id SHALL 为非空安全文件名组件，非法输入 SHALL 抛出 `std::invalid_argument`。默认标定根目录 SHALL 为 `calibration/teleoperators`，空配置路径采用该默认值；构造 SHALL 固定规范化绝对路径，默认文件为 `<calibration_dir>/<teleoperator_type>/<id>.json`。构造 SHALL 不创建目录、不读取标定文件、不连接硬件；原配置对象后续修改 SHALL 不影响保存的基础字段。

#### Scenario: Offline identity and path isolation
- **WHEN** 构造同类型、不同 id 的两个主端实例
- **THEN** 可离线读取配置与身份，各自默认文件不同，目录未被创建且硬件未被打开

#### Scenario: Invalid identity
- **WHEN** 类型或 id 为空、为点路径组件、包含路径分隔符或其他非法文件名字符
- **THEN** 构造抛出 `std::invalid_argument`，不产生文件系统写入

#### Scenario: Configuration snapshot
- **WHEN** 构造完成后调用方修改原配置的 id 或标定根目录
- **THEN** 实例保留构造时的身份与绝对标定路径，其他配置类型不能传给要求专有配置的适配器

### Requirement: Abstract teleoperator interface

系统 SHALL 提供 `corobot::Teleoperator` 抽象基类，所有主端适配器 SHALL 继承该类。公共纯虚方法 SHALL 包含 `FeatureMap action_features() const`、`FeatureMap feedback_features() const`、`bool is_connected() const noexcept`、`void connect(bool calibrate = true)`、`void disconnect() noexcept`、`void configure()`、`TeleoperatorAction get_action()` 和 `void send_feedback(const TeleoperatorFeedback& feedback)`。基类 SHALL 提供可覆盖的 `bool is_calibrated() const noexcept` 和 `void calibrate()` 默认实现，以及不抛异常的公共虚析构函数。Property SHALL 通过上述 `const` 查询方法表达。

#### Scenario: Incomplete adapter remains abstract
- **WHEN** 主端子类遗漏任一核心纯虚方法
- **THEN** 编译期禁止实例化该子类

#### Scenario: Polymorphic interface
- **WHEN** 通过 `Teleoperator&` 或拥有实例的基类指针调用完整主端适配器
- **THEN** 虚接口分派到对应实现，且通过基类指针销毁时执行派生类清理

### Requirement: Exclusive resource lifecycle

`Teleoperator` 实例 SHALL 不可复制或移动，构造 SHALL 不打开硬件或执行标定。`connect` SHALL 依次获取底层通信资源、在参数为 true 且尚未标定时执行标定、调用 `configure`，并仅在全部完成后报告就绪。初始化任一步骤失败 SHALL 执行适用的安全清理、释放已获得资源、保持未连接并抛出 `std::runtime_error`。已连接时重复调用 `connect` SHALL 无副作用地返回。

#### Scenario: Successful connection order
- **WHEN** 未标定且需要标定的设备执行 `connect()`
- **THEN** 顺序为打开通信、标定、配置、报告连接就绪，前三个阶段中 `is_connected()` 为 false

#### Scenario: Initialization failure
- **WHEN** 资源获取部分成功后，后续获取、标定或配置失败
- **THEN** 已获得资源被释放，执行适用的安全停机，连接状态为 false，调用方收到 `std::runtime_error`

#### Scenario: Repeated connection
- **WHEN** 已连接设备再次执行 `connect(true)` 或 `connect(false)`
- **THEN** 不重复打开通信、标定或配置

### Requirement: Optional calibration

无需标定的设备 SHALL 能直接继承默认行为：`is_calibrated()` 返回 true，`calibrate()` 无操作。需要标定的适配器 SHALL 重写这两个接口以反映实际标定有效性；物理标定 SHALL 在必要通信资源可用时执行，失败或缺少所需连接 SHALL 抛出 `std::runtime_error`，不得报告标定成功。`connect(false)` SHALL 跳过自动标定；若设备无法在缺少有效标定时安全配置，SHALL 清理并报告连接失败。标定接口 SHALL 不隐式承诺文件读写。

#### Scenario: Device without calibration
- **WHEN** 键盘式适配器未重写标定方法，离线查询并调用 `calibrate()`，随后连接
- **THEN** 标定状态始终为 true，默认标定调用无副作用，连接无需额外标定步骤

#### Scenario: Existing calibration
- **WHEN** 已有有效标定的设备执行 `connect(true)`
- **THEN** 直接进入配置阶段，不重复物理标定

#### Scenario: Skip calibration
- **WHEN** 未标定设备执行 `connect(false)`
- **THEN** 不调用 `calibrate()`；允许未标定运行的设备完成配置，需要标定才能安全配置的设备抛出 `std::runtime_error` 并释放资源

#### Scenario: Physical calibration preconditions and failure
- **WHEN** 需要标定的主端在没有必要通信资源时调用 `calibrate()`，或标定过程失败
- **THEN** 调用抛出 `std::runtime_error`，不将失败结果标记为有效标定；若失败影响当前连接就绪性，则执行清理并使连接失效

### Requirement: Hardware-specific runtime configuration

`configure()` SHALL 由具体适配器设置运行模式、力矩及其他硬件参数，且仅在必要底层通信资源可用时执行；无额外配置的设备 SHALL 可以实现空操作。配置 SHALL 可在 `connect` 已获取资源但尚未报告就绪的阶段调用，也可在连接就绪后显式调用。缺少必要通信资源、标定条件不满足或配置写入失败 SHALL 抛出 `std::runtime_error`；已获得的连接资源 SHALL 被安全清理并使就绪状态失效。

#### Scenario: Leader free motion configuration
- **WHEN** 主手适配器已打开底层通信并执行配置
- **THEN** 适配器完成其声明的人工拖动模式配置，例如关闭相应电机力矩，成功后连接流程才能报告就绪

#### Scenario: Runtime reconfiguration failure
- **WHEN** 就绪设备显式调用 `configure()` 时写入失败
- **THEN** 调用抛出 `std::runtime_error`，设备清理资源并转为未连接

### Requirement: Connection visibility and disconnected rejection

`is_connected()` SHALL 无异常返回当前已知的在线就绪状态，不承诺检测尚未观察到的物理故障。未连接时 `get_action()` 和 `send_feedback()` SHALL 优先抛出 `std::runtime_error`，不进行采样或反馈写入。运行中观察到通信失效 SHALL 抛出运行时异常、使连接失效并启动安全清理。同一实例的调用 SHALL 由调用方串行化，包括状态查询；接口不承诺硬实时性。

#### Scenario: Calls while disconnected
- **WHEN** 在首次连接之前或断开之后调用 `get_action()` 或任意参数的 `send_feedback()`
- **THEN** 抛出 `std::runtime_error`，硬件采样和写入计数不增加

#### Scenario: Link loss during polling
- **WHEN** 已连接设备轮询时发现通信失效
- **THEN** 本次调用抛出 `std::runtime_error`，连接状态变为 false，资源被清理

### Requirement: Deterministic shutdown

`disconnect()` SHALL 幂等且不抛异常，先尝试硬件适用的安全停机，再释放所有通信资源并将状态置为未连接；单项停机失败 SHALL 不阻止其他资源释放。销毁具体实例 SHALL 执行等效清理。未连接状态 SHALL 仅表示接口不可用，不表示物理停机已确认成功。

#### Scenario: Disconnect and destruction
- **WHEN** 已连接设备被断开、重复断开或通过基类指针销毁
- **THEN** 适用的安全停机被执行，资源无泄漏或重复释放，无异常逸出

#### Scenario: Safety command failure
- **WHEN** 关闭力反馈或电机安全状态切换失败
- **THEN** 仍继续释放其余资源并报告未连接，不宣称物理停机已获确认
