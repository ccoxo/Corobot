# camera-contract Specification

## Purpose

为所有相机适配器定义统一的 C++ 配置注入、设备发现和资源生命周期契约，使机器人调用方无需依赖具体 SDK 即可管理相机，并明确初始化失败、离线访问和销毁时的可观察行为。

## Requirements

### Requirement: Abstract camera interface

系统 SHALL 提供 `corobot::Camera` 抽象基类，所有相机适配器 SHALL 继承它。公共纯虚方法 SHALL 为 `std::vector<CameraDeviceInfo> find_cameras() const`、`void connect(bool warmup = true)`、`bool is_connected() const noexcept`、`ImageFrame read()`、`ImageFrame async_read(std::chrono::milliseconds timeout = std::chrono::milliseconds{200})`、`ImageFrame read_latest(std::chrono::milliseconds max_age = std::chrono::milliseconds{500})` 和 `void disconnect() noexcept`。基类 SHALL 具有公共、不抛异常的虚析构函数，且禁止复制和移动。

#### Scenario: Incomplete camera implementation
- **WHEN** 子类缺少任一纯虚方法，包括 `read_latest()` 或 `find_cameras()`
- **THEN** 该子类不能被实例化

#### Scenario: Polymorphic ownership
- **WHEN** 调用方通过 `Camera&` 操作完整适配器，随后通过基类所有者销毁它
- **THEN** 方法分派到对应实现，执行派生类资源清理且析构无异常逸出

### Requirement: Configuration injection and offline properties

`CameraConfig` SHALL 提供可选的 `fps`、`width`、`height`，默认均未指定，以及默认 RGB 的 `ColorMode` 和默认不旋转的 `Rotation`。已指定帧率 SHALL 为有限正数，已指定宽高 SHALL 为正整数；颜色只接受 RGB/BGR，旋转只接受 0/90/180/270 度顺时针。无效值 SHALL 在构造时抛出 `std::invalid_argument`。基类 SHALL 保存公共配置快照和非空固定 `camera_type`，以 `config()`、`camera_type()`、`fps()`、`width()`、`height()`、`color_mode()`、`rotation()` 只读公开；这些属性 SHALL 表示请求配置，连接后不被协商结果改写。具体适配器 SHALL 通过自身配置类型构造，并以 `config_class` 别名表达该类型。构造 SHALL 不发现设备、不连接硬件、不启动采集、不读写文件。

#### Scenario: Offline configuration snapshot
- **WHEN** 用 30 fps、640×480、RGB 和不旋转构造相机，随后修改原配置
- **THEN** 相机仍能离线读取原始属性，设备访问及文件读写次数为零

#### Scenario: Optional and invalid values
- **WHEN** 配置未指定帧率与尺寸，或分别传入零/负尺寸、非有限/非正帧率、无效枚举或空类型
- **THEN** 未指定值被保留为未指定；各非法输入在构造时被拒绝且没有硬件副作用

#### Scenario: Typed adapter construction
- **WHEN** 调用方将无关适配器配置传给要求专用配置类型的相机
- **THEN** 编译期拒绝该构造调用

### Requirement: Backend device discovery

`find_cameras()` SHALL 枚举当前适配器后端可发现的设备，返回含 `camera_type`、`id` 和 `name` 字符串的 `CameraDeviceInfo` 列表。类型和后端内可用于选择设备的 id SHALL 非空；名称未知时 SHALL 为空。发现操作 SHALL 不要求实例已连接，不改变该实例的连接、配置、缓存或消费位置；临时探测资源 SHALL 在返回或失败前释放。成功发现零台设备 SHALL 返回空列表，枚举失败 SHALL 抛出 `std::runtime_error`。设备信息 SHALL 不承诺跨重启稳定或保证后续打开成功。

#### Scenario: Discovery without connection
- **WHEN** 未连接实例发现两台设备
- **THEN** 返回两个带后端标识和设备 id 的条目，实例仍未连接且没有遗留探测句柄

#### Scenario: Empty discovery and failure
- **WHEN** 枚举成功但无设备，或后端枚举发生错误
- **THEN** 前者返回空列表，后者抛出运行时异常而不伪装成无设备

#### Scenario: Discovery preserves capture
- **WHEN** 已连接实例执行设备发现
- **THEN** 该实例既有连接、缓存及消费位置保持不变；无法无干扰完成的探测报告运行时异常

### Requirement: Connection initialization and rollback

`connect()` SHALL 获取设备资源、应用配置、建立采集所需状态，并在 `warmup=true` 时取得至少一帧有效彩色图像后才报告就绪。预热 SHALL 使用适配器声明的有限等待期限，预热帧 SHALL 能作为首次异步读取的未消费缓存。`connect(false)` SHALL 跳过等待预热帧，允许就绪时缓存尚空。配置不能满足或任一步骤失败 SHALL 清理本次资源、清空缓存并保持未连接，抛出 `std::runtime_error` 或其派生异常。已连接时重复连接 SHALL 无副作用地返回。

#### Scenario: Warmup connection
- **WHEN** 未连接相机执行默认 `connect()`
- **THEN** 依次打开设备、配置并取得有效预热帧，全部成功后状态变为已连接，首次 `async_read()` 可以取得预热帧

#### Scenario: Connect without warmup
- **WHEN** 相机执行 `connect(false)` 且尚未采集到帧
- **THEN** 初始化完成后报告已连接，`read_latest()` 立即报告暂无帧

#### Scenario: Initialization failure
- **WHEN** 部分资源已获取但配置失败，或有限预热期限内未取得有效图像
- **THEN** 释放已获取资源、清空缓存、保持未连接并报告运行时异常

#### Scenario: Repeated connection
- **WHEN** 已连接相机再次执行任意 `warmup` 参数的 `connect()`
- **THEN** 不重新打开、配置或预热，不清空缓存或消费位置

### Requirement: Connection state and acquisition failures

`is_connected()` SHALL 无异常报告当前已知的在线就绪状态，不承诺发现尚未观察到的物理故障。未连接时所有图像读取 SHALL 优先抛出 `std::runtime_error`，不访问硬件或返回旧缓存。读取中发现设备或采集源失效 SHALL 报告运行时异常并使就绪状态失效，停止继续发布帧并启动资源清理。单次等待超时、缓存为空或帧过期 SHALL 不单独被当成断链。

#### Scenario: Read while disconnected
- **WHEN** 相机未连接，调用任一读取方法，即使同时传入非法等待参数
- **THEN** 优先报告未连接，既不采集也不返回此前缓存

#### Scenario: Capture source failure
- **WHEN** 采集时检测到驱动故障或数据源结束
- **THEN** 本次读取报告运行时异常，就绪状态变为 false，后续读取不能继续返回旧缓存

### Requirement: Resource shutdown and caller serialization

`disconnect()` SHALL 幂等且不抛异常，停止采集、结束本实例启动的后台工作、释放全部设备资源、清空缓存和消费位置并报告未连接。单项清理失败 SHALL 不阻止其他清理。派生类销毁 SHALL 完成等效清理；公共基类析构 SHALL 不依赖派生类虚方法执行清理。调用方 SHALL 串行化同一实例的公共方法，包括查询和断开；适配器 SHALL 自行同步后台生产者与公共调用。接口 SHALL 不承诺硬实时性。

#### Scenario: Shutdown and reconnect
- **WHEN** 相机采集过帧，随后断开、重复断开并以 `connect(false)` 重连
- **THEN** 旧后台工作和句柄均已释放，新连接无法返回旧帧，首次新帧可被正常消费

#### Scenario: Destruction and partial cleanup failure
- **WHEN** 已连接实例被销毁，或清理过程中的一项底层停止操作失败
- **THEN** 其余资源继续清理，没有重复释放、存活的后台工作或析构异常
