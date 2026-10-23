# camera-depth Specification

## Purpose

让支持深度的相机以独立能力接口公开深度启用状态和最新缓存图像，使普通彩色相机保持最小实现负担，并为深度数据的物理单位、所有权和时效检查提供统一约定。

## Requirements

### Requirement: Optional depth capability

系统 SHALL 提供独立的 `corobot::DepthCamera` 抽象能力接口，具有公共不抛异常的虚析构函数、`bool use_depth() const noexcept` 和 `ImageFrame read_latest_depth(std::chrono::milliseconds max_age = std::chrono::milliseconds{500})` 纯虚方法。支持深度的相机 SHALL 同时继承 `Camera` 与 `DepthCamera`；普通彩色相机 SHALL 无须实现深度方法。调用方 SHALL 能从多态 `Camera` 对象查询是否具备该能力。能力存在与深度启用 SHALL 分开表达：`use_depth()` 离线可查，由具体相机配置决定，本次接口不支持运行期间切换。

#### Scenario: Color-only camera
- **WHEN** 调用方查询仅继承 `Camera` 的彩色相机是否具备深度能力
- **THEN** 查询结果为不支持，该相机仍能正常满足全部彩色接口

#### Scenario: Depth-capable camera with disabled stream
- **WHEN** 配置关闭深度的相机仍实现 `DepthCamera`
- **THEN** 能力查询成功而 `use_depth()` 返回 false，调用方能够区分不支持与未启用

### Requirement: Depth cache inspection

`read_latest_depth()` SHALL 沿用彩色缓存查看的非等待语义、默认 500 ms 帧龄、单调接收时间、负值校验、帧龄边界和独立数据所有权。它 SHALL 依次检查连接、深度启用状态、参数和缓存；未连接、深度未启用或暂无深度缓存 SHALL 抛出 `std::runtime_error`，负上限 SHALL 抛出 `std::invalid_argument`，过期 SHALL 抛出 `CameraTimeout`。查看深度 SHALL 不触发采集、不推进彩色异步消费位置、不修改彩色缓存。彩色预热 SHALL 不隐含深度首帧已到达；分别取得的彩色和深度帧 SHALL 不被宣称为自动对齐或同一曝光时刻。

#### Scenario: Disabled and missing depth data
- **WHEN** 相机已连接但深度关闭，或深度已启用但尚无深度缓存
- **THEN** 深度读取立即报告对应运行时错误，不等待、不返回彩色图像替代深度

#### Scenario: Fresh and stale depth inspection
- **WHEN** 深度已启用并缓存有效帧，随后该帧超过所给最大帧龄
- **THEN** 新鲜时返回深度图，过期时抛出 `CameraTimeout`，彩色缓存及消费位置保持不变

### Requirement: Metric owned depth image

深度图 SHALL 使用现有 `ImageFrame`，类型为 `ScalarType::Float32`，连续 HWC 形状为正尺寸 `(H,W,1)`，字节数 SHALL 等于 `H*W*sizeof(float)`。值 SHALL 为以米计的有限非负深度，0 表示无有效测量；后端原始整数值、单位缩放和无效标记 SHALL 在适配器边界转换。深度输出 SHALL 应用相机配置的旋转，尺寸由深度配置或设备约定确定，同次连接中保持稳定，但不要求与彩色尺寸相等。无效布局或未规范化数据 SHALL 被拒绝，不发布到缓存。

#### Scenario: Depth normalization
- **WHEN** 后端提供毫米单位的深度值 1500 以及一个无效测量
- **THEN** 公共接口分别输出 Float32 的 1.5 m 和 0，图像具有独立存储

#### Scenario: Different color and depth dimensions
- **WHEN** 合法彩色与深度配置采用不同分辨率
- **THEN** 深度返回其真实 `(H,W,1)` 形状，不伪装成彩色尺寸，也不隐式承诺像素对齐

#### Scenario: Invalid depth frame
- **WHEN** 深度帧字节数与形状不符，或公共输出仍包含负值、NaN 或无穷值
- **THEN** 报告运行时错误，该帧不替换缓存
