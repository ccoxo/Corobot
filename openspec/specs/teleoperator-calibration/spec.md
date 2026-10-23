# teleoperator-calibration Specification

## Purpose

为需要标定的遥操作主端提供可选择使用的内存标定表和文件持久化支持，同时保持键盘等无标定设备的轻量生命周期，保证文件损坏、身份错误或保存失败不会破坏已有有效状态。

## Requirements

### Requirement: Opt-in calibration persistence

基类 SHALL 提供受保护的 `MotorCalibrationMap calibration_`、`void load_calibration(const std::filesystem::path& fpath = {})` 和 `void save_calibration(const std::filesystem::path& fpath = {}) const`。基类 SHALL 不强制在构造、连接或标定时加载／保存文件；只有子类显式调用辅助方法时才发生文件读写。无标定设备 SHALL 继续继承默认 true 状态与无操作标定。物理标定结果 SHALL 先由子类完整验证并更新内存表，不隐式保存；失败不提交部分结果或将失败标定报告为有效。

#### Scenario: Unused malformed file
- **WHEN** 主手或键盘默认标定路径存在损坏文件，子类未选择加载
- **THEN** 构造和连接不因该文件失败，文件内容不变

#### Scenario: Calibration without saving
- **WHEN** 主手完成物理标定但没有显式调用保存方法
- **THEN** 内存表更新，磁盘文件不变或仍不存在；无标定设备不创建目录或文件

### Requirement: Explicit paths and hardware-independent loading

空路径参数 SHALL 选择实例默认文件；非空路径 SHALL 只影响本次操作，不改变默认路径。加载和保存 SHALL 不打开硬件、不自动配置设备、不通过虚回调改变标定状态。需要加载已有文件的子类 SHALL 自己决定加载时机；显式加载缺失文件 SHALL 抛出 `std::runtime_error`，不得静默返回空表。加载成功仅代表数据格式和身份有效，硬件适用性 SHALL 由子类判断。

#### Scenario: Offline round trip
- **WHEN** 子类离线保存标定到默认文件和显式文件，然后显式加载
- **THEN** 标定内容完整往返、默认路径不变、硬件访问次数不增加

#### Scenario: Missing file or hardware mismatch
- **WHEN** 显式加载缺失文件，或已加载的合法参数不适用于实际主手电机集合及模式
- **THEN** 缺失文件加载抛出运行时异常并保留原表；合法但不适配硬件的表不被子类报告为有效标定

### Requirement: Validated calibration JSON

文件 SHALL 包含 `schema_version: 1`、匹配实例的 `teleoperator_type`、`id` 和 `motors` 对象。每个电机 SHALL 包含非负 int32 的 `id` 与 `drive_mode`、有限的 `homing_offset`、`range_min`、`range_max` 和非空 `unit`，并满足 `range_min < range_max`。电机名称 SHALL 非空、id SHALL 唯一；JSON 任意对象层级的重复字段 SHALL 被拒绝。未知版本、错误身份、缺失字段、错误类型、非有限数值或非法范围 SHALL 抛出 `std::runtime_error`，整个原内存表 SHALL 保持不变。Robot 的 `robot_type` 文件 SHALL 不被当作主端标定直接接受。

#### Scenario: Malformed or mismatched calibration
- **WHEN** 加载包含非法版本、类型／实例身份、重复字段／电机 id、非法参数或损坏 JSON 的文件
- **THEN** 调用失败且原内存标定表完整保留

### Requirement: Safe replacement preserves previous calibration

保存 SHALL 校验完整内存表，按需创建目标目录，将数据写入目标旁的独占临时目录并成功关闭后替换目标文件。格式 SHALL 与加载约定一致。数据非法、暂存目录占用或文件写入／关闭／替换失败 SHALL 抛出 `std::runtime_error` 并保留已有目标文件；清理 SHALL 仅移除本次拥有的暂存文件，不覆盖或删除其他保存操作的目录。无法解析输出绝对路径 SHALL 传播 `std::filesystem::filesystem_error`。实现 SHALL 保留现有 Robot 的 JSON 格式、路径与加载／保存行为。

#### Scenario: Failed save preserves existing file
- **WHEN** 保存遇到非法内存参数、占用的暂存目录或目标替换失败
- **THEN** 旧文件内容不变，他人暂存内容不变，本次创建的暂存内容尽可能被清理，调用方收到异常

#### Scenario: Successful replacement
- **WHEN** 子类显式保存修改后的有效标定
- **THEN** 目标文件整体替换为新数据，可重新加载，且本次暂存目录被清理
