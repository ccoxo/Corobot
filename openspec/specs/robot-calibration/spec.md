# robot-calibration Specification

## Purpose

统一机器人校准状态、单机电机标定表和运行期配置的可见行为，使硬件适配器能可靠恢复零点与物理行程信息，并在文件损坏、校准失败或配置失败时保持可解释且可测试的安全状态。

## Requirements

### Requirement: Optional calibration capability
标定 SHALL 是可选能力。基类 `is_calibrated()` SHALL 默认返回 true，`calibrate()` SHALL 默认无操作；无需标定的适配器 SHALL 无须重写这两个方法，且可正常连接、观测和发送动作。基类构造 SHALL 不创建标定目录或加载标定文件；持久化辅助方法 SHALL 仅在子类显式调用时执行文件操作。

#### Scenario: Adapter inherits default calibration behavior
- **WHEN** 无需标定的子类仅实现核心硬件接口，未覆盖标定方法
- **THEN** 子类可以实例化，标定状态为 true，调用 calibrate 无副作用，连接和读写正常

#### Scenario: Unused calibration file is malformed
- **WHEN** 无需标定的实例默认路径存在损坏的 JSON 文件
- **THEN** 构造和连接不读取该文件，也不因文件内容而失败

### Requirement: Conditional calibration on connect
`connect(true)` SHALL 在通信资源就绪后检查 `is_calibrated()`，仅当校准无效时调用 `calibrate()`；校准成功后 SHALL 调用 `configure()` 完成连接。`connect(false)` SHALL 跳过自动校准但不跳过配置或安全检查；若缺少校准导致硬件不能安全配置，则 SHALL 连接失败并清理资源。天然不需校准的硬件 SHALL 始终返回 true，其 `calibrate()` SHALL 无副作用。

#### Scenario: Automatic calibration required
- **WHEN** 未连接且未校准的设备收到 `connect()`
- **THEN** 资源就绪后校准一次、配置一次，全部成功后连接状态才为 true

#### Scenario: Existing valid calibration
- **WHEN** 已具备有效标定的未连接设备收到 `connect(true)`
- **THEN** 不重新校准，应用配置后连接成功

#### Scenario: Calibration explicitly skipped
- **WHEN** 缺少安全运行所需校准的设备收到 `connect(false)`
- **THEN** 不触发校准，不绕过安全检查，无法安全配置时连接失败

### Requirement: Validated in-memory motor calibration
`MotorCalibration` SHALL 包含电机 id、驱动方向模式、`homing_offset`、`range_min`、`range_max`。标定文件和内存表 SHALL 标明单位，驱动相关值不得被无声明地当作公共动作单位。需要标定的子类 `calibrate()` SHALL 在通信资源就绪时测量/设置零点和范围，验证预期电机集合、唯一 id、有限数值、有效模式及 `range_min < range_max` 后整体替换内存表。失败 SHALL 不提交部分表，不保留未经硬件状态重新验证的有效校准标志，并执行安全清理。需校准设备在资源未就绪时调用 SHALL 抛出运行时异常。物理校准 SHALL 不隐式保存文件。

#### Scenario: Calibration commits all motors
- **WHEN** 所有电机完成校准且校验通过
- **THEN** 一次性更新内存标定表，`is_calibrated()` 返回 true，磁盘文件保持不变直到显式保存

#### Scenario: Calibration interrupted
- **WHEN** 校准中途发生错误或某电机范围无效
- **THEN** 不提交部分结果，校准状态失效，执行安全清理并抛出运行时异常

### Requirement: Protected persistence and path selection
基类 SHALL 提供受保护的 `void load_calibration(const std::filesystem::path& fpath = {})` 和 `void save_calibration(const std::filesystem::path& fpath = {}) const`。空参数 SHALL 使用实例默认路径；显式路径 SHALL 仅覆盖本次操作，不改变实例路径。加载/保存 SHALL 不打开硬件；加载 SHALL 不自动把参数写入硬件，也不通过额外虚 hook 触发硬件特定校验；设备适用性由子类在 is_calibrated/connect 中判断。需要标定的子类可在构造或连接时选择加载已有文件；选择加载时，缺失的默认文件 SHALL 保留空表，存在但损坏 SHALL 直接报错。有效文件 SHALL 包含格式版本、机器人类型、实例 id 和电机标定表，并拒绝不匹配身份或未知格式版本。

#### Scenario: Default and explicit paths
- **WHEN** 子类先用默认路径保存，再用显式路径保存
- **THEN** 各目标文件包含同一有效标定内容，实例默认路径不变

#### Scenario: Offline load
- **WHEN** 子类在未连接状态加载匹配的完整有效文件
- **THEN** 内存表整体更新且不访问硬件；硬件适配器仍须验证其与设备的适用性

#### Scenario: Adapter opts into loading existing calibration
- **WHEN** 需要标定的子类在构造中选择加载已有文件，默认路径已有合法且身份匹配的标定文件
- **THEN** 构造结束后内存表已加载，且没有硬件资源被打开

### Requirement: Persistence failure preserves valid state
显式加载遇到文件缺失、JSON 损坏、字段缺失、重复电机名或 id、类型错误、身份不匹配或非法范围时 SHALL 抛出 `std::runtime_error`，保持原内存表不变。保存 SHALL 创建必要目录，校验完整表，先写目标旁临时目录中的同一文件系统文件，成功关闭后以安全替换方式提交；写入或替换失败 SHALL 保留原目标文件并抛出运行时异常，不得先删除旧文件。

#### Scenario: Malformed file leaves memory intact
- **WHEN** 加载损坏或不属于当前实例的标定文件
- **THEN** 调用失败且原有内存表不变

#### Scenario: Save failure leaves disk intact
- **WHEN** 保存期间发生写入、关闭或替换错误
- **THEN** 调用失败，原文件仍可读取且内容不变，并尝试清理本次临时文件

### Requirement: Runtime configuration is explicit and safe
`configure()` SHALL 应用适配器定义的 PID、控制模式、电流和扭矩保护等配置，不执行物理校准或隐式持久化。同一配置重复应用 SHALL 不累积改变参数；需要的通信资源未就绪时 SHALL 抛出运行时异常。配置失败 SHALL 使连接失效并执行安全清理，不留下可供通用动作管线使用的半配置状态。

#### Scenario: Configure succeeds repeatedly
- **WHEN** 通信资源就绪时重复应用同一运行配置
- **THEN** 最终驱动参数一致，标定表及标定文件不被隐式改写

#### Scenario: Driver rejects protection parameter
- **WHEN** 驱动拒绝电流或扭矩保护参数
- **THEN** 配置抛出运行时异常，连接失效并执行安全清理
