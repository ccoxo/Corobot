# camera-frame-acquisition Specification

## Purpose

定义相机阻塞采集、最新未消费帧读取与缓存查看之间的可观察差异，统一图像布局、数据所有权、等待期限和帧龄判断，避免控制循环误把重复缓存或过期数据当成新图像。

## Requirements

### Requirement: Owned color frame representation

三种彩色读取 SHALL 按值返回已有的 `ImageFrame`，类型为 `ScalarType::UInt8`，形状为正尺寸 `(H,W,3)`，数据为连续 HWC 字节，字节数 SHALL 等于 `H*W*3`。通道顺序 SHALL 符合配置的 RGB/BGR，旋转 SHALL 按配置顺时针应用；配置宽高表示旋转前的采集尺寸，90/270 度时输出宽高交换。已指定的尺寸 SHALL 被满足，未指定尺寸以返回帧形状为准；同次连接中输出形状 SHALL 稳定，不匹配或不完整数据 SHALL 抛出 `std::runtime_error`，不发布到缓存。已返回图像 SHALL 不被后续采集、调用方对其他帧的修改或断开覆盖。

#### Scenario: Configured image layout
- **WHEN** 640×480、RGB、不旋转的相机成功读取
- **THEN** 返回 UInt8 的 `(480,640,3)` 图像，包含 921600 字节且通道顺序为 RGB

#### Scenario: Rotation and negotiated size
- **WHEN** 相机配置 640×480 并顺时针旋转 90 度，或未指定尺寸由设备选择
- **THEN** 前者输出 `(640,480,3)`；后者用真实形状描述数据且同次连接不改变形状

#### Scenario: Retained frame and invalid source buffer
- **WHEN** 调用方保留图像后继续采样、修改另一个返回对象或断开，或者驱动提供尺寸/字节数不一致的帧
- **THEN** 已保留的图像不变；非法驱动帧被拒绝且不替换有效缓存

### Requirement: Blocking frame acquisition

`read()` SHALL 发起一次同步采集并阻塞至得到有效帧或底层采集失败，不以直接查看已有公共缓存代替采集。成功结果 SHALL 更新最新彩色缓存，同时保持 `async_read()` 的消费位置不变。具体适配器 SHALL 避免同步路径与后台路径并发访问不支持并发的 SDK；接口不承诺曝光发生在调用之后，也不在无参数的 `read()` 上承诺统一超时时间。

#### Scenario: Synchronous acquisition with existing cache
- **WHEN** 缓存已有帧 A，而下一次同步采集返回帧 B
- **THEN** `read()` 返回 B 并更新缓存；随后的 `read_latest()` 可以查看 B，`async_read()` 可以首次消费 B

### Requirement: Latest unconsumed frame acquisition

`async_read(timeout)` SHALL 返回截至读取快照时最新、且未被本实例此前成功 `async_read()` 消费的彩色帧；存在这样的帧时 SHALL 立即返回，否则等待新帧直至所给期限。多个新帧到达时 SHALL 允许跳过中间帧，选择最新帧而不排队补读。只有成功返回 SHALL 推进该实例唯一的异步消费位置；不同实例 SHALL 不共享消费状态。`read()`、`read_latest()` 和深度查看 SHALL 不推进该位置。

#### Scenario: Latest frame wins
- **WHEN** 自上次消费后依次收到 B、C、D 三帧
- **THEN** 下一次异步读取返回 D，后续调用等待比 D 更新的帧

#### Scenario: Wait for another frame
- **WHEN** 当前缓存已被消费，在等待期限内到达下一帧
- **THEN** 异步读取等待后返回新帧，而非重复上一次结果

#### Scenario: Peeking does not consume
- **WHEN** 对未消费帧多次调用 `read_latest()`，随后调用 `async_read()`
- **THEN** 缓存查看不改变消费状态，异步读取仍可立即返回该帧

#### Scenario: Independent consumers on separate cameras
- **WHEN** 两个相机实例都缓存了各自的首帧，其中一个执行异步读取
- **THEN** 另一个实例的首帧仍未被消费

### Requirement: Timeout and duration validation

`async_read()` 的默认等待期限 SHALL 为 200 ms；负期限 SHALL 抛出 `std::invalid_argument`，零期限 SHALL 仅检查一次当前可用帧。期限内没有未消费新帧 SHALL 抛出继承 `std::runtime_error` 的 `CameraTimeout`，不返回旧帧、不推进消费位置且不单独改变连接状态。等待 SHALL 以单调时钟的固定截止时间为准，不因唤醒重新累计完整期限；不承诺操作系统调度或图像拷贝的硬实时上界。

#### Scenario: Zero and negative timeout
- **WHEN** 已连接实例执行零期限异步读取，或传入负期限
- **THEN** 零期限有未消费帧即返回，否则立即抛出 `CameraTimeout`；负期限抛出 `std::invalid_argument`

#### Scenario: Deadline expires then capture resumes
- **WHEN** 没有新帧导致等待超时，随后又收到新帧
- **THEN** 超时未消耗帧或断开相机，下一次异步读取能够成功返回新帧

### Requirement: Non-waiting cached frame inspection

`read_latest(max_age)` SHALL 仅查看最新彩色缓存，不触发硬件采集、不等待新帧、不调用可能等待的 `async_read()`，也不消费帧。它 SHALL 允许多次返回同一张仍新鲜的图像；默认最大帧龄为 500 ms，负值 SHALL 抛出 `std::invalid_argument`。已连接但尚无缓存 SHALL 立即抛出 `std::runtime_error`；缓存帧龄严格大于最大值 SHALL 抛出 `CameraTimeout`；等于最大值 SHALL 仍可返回。这里不等待新帧不等于无锁或零拷贝。

#### Scenario: Repeated fresh inspection
- **WHEN** 缓存帧龄为 100 ms，连续以 500 ms 上限查看它
- **THEN** 两次均返回该图像，硬件采集计数和异步消费位置不变

#### Scenario: Missing or stale cache
- **WHEN** 已连接但缓存为空，或缓存帧龄为 501 ms 且上限为 500 ms
- **THEN** 前者立即报告暂无帧，后者立即抛出 `CameraTimeout`，均不等待下一帧

#### Scenario: Frame age boundary
- **WHEN** 缓存帧龄恰好为所给上限，或上限为负
- **THEN** 等于上限的帧有效；负上限抛出 `std::invalid_argument`

### Requirement: Frame age and publication identity

缓存帧龄 SHALL 使用主机单调时间衡量，自该帧首次被适配器接收时起算；查看、消费、复制或重新发布同一源帧 SHALL 不刷新该时间，也不得把同一源帧标记成新帧。这个时间 SHALL 不被宣称为传感器曝光时间或跨相机同步时间。异步“未消费” SHALL 只描述相对消费位置，不隐含最大帧龄约束；需要时效保证的调用方 SHALL 使用有帧龄检查的缓存接口。

#### Scenario: Repeated reads do not rejuvenate a frame
- **WHEN** 相机停止产生新帧，调用方反复查看旧帧
- **THEN** 旧帧最终超过最大帧龄并被拒绝，重复查看不会延长其有效期

#### Scenario: Old but unconsumed frame
- **WHEN** 缓存帧尚未被异步消费，但帧龄超过 500 ms
- **THEN** `async_read(0ms)` 仍可消费它，`read_latest(500ms)` 拒绝它，两个接口不混淆新旧消费状态和时效

### Requirement: Compatibility with robot observation contracts

将相机图像用于 `RobotObservation` 的适配器 SHALL 保持 Robot 已有的离线稳定 Schema、RGB 通道顺序和图像所有权要求。它 SHALL 在离线时通过显式配置或确定的设备约定确定输出尺寸；BGR 图像 SHALL 转换为 RGB 后接入 RGB 观测键；实际尺寸不匹配 SHALL 报告运行时错误而不修改既有 Schema。Camera 的缓存新鲜性 SHALL 不被当成多源观测同步保证。

#### Scenario: Image assignment and schema mismatch
- **WHEN** 将合法 RGB 帧放入匹配的 Robot 图像观测，或实际形状与离线声明不符
- **THEN** 匹配帧保持原有 `ImageFrame` 所有权语义；不匹配帧被拒绝，离线 Schema 不变
