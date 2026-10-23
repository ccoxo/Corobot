# Proposal

## Why

Corobot 已有 Robot 和 Teleoperator 契约，但相机尚无独立抽象；机器人采集图像时缺少统一的连接、阻塞读取、最新帧消费和缓存时效语义。需要先建立 C++17 Camera 基类与配置注入约定，让后续相机驱动通过一致接口接入现有图像数据类型。

## What Changes

- 新增 `corobot::Camera` 抽象基类，所有相机适配器继承它，通过对应的配置类型构造。
- 约定 `find_cameras()`、`connect()`、`is_connected()`、`read()`、`async_read()`、`read_latest()` 和 `disconnect()` 的行为，以及失败清理、资源所有权和析构责任。
- 提供公共配置、颜色与旋转枚举、设备发现信息，以及离线可访问的配置属性；构造只保存并校验配置。
- 区分阻塞采集、最新未消费帧读取和缓存查看，明确等待期限、帧龄、消费游标和重连后的缓存隔离。
- 复用现有拥有独立数据的 `ImageFrame`，提供独立的 `DepthCamera` 深度能力接口。
- 用无硬件的测试适配器验证契约，补充 CMake 接入及使用文档。

本次范围由用户确认为基类、公共配置与深度能力接口。配置工厂、OpenCV/RealSense/Reachy 2 驱动、SDK 依赖及真实相机集成留待后续变更；本次也不引入相机标定、内参持久化或通用采集线程框架。

## Capabilities

### New Capabilities

- `camera-contract`：抽象接口、配置注入、设备发现和资源生命周期。
- `camera-frame-acquisition`：图像布局与所有权、三种读取模式、超时与缓存时效。
- `camera-depth`：可选深度能力、启用状态、深度帧格式与缓存读取。

### Modified Capabilities

无。保持现有 Robot 的离线稳定 Schema、RGB 图像及观测所有权要求；相机接入这些要求的适配责任写入新设计。

## Impact

- 计划新增 `src/cameras/`，按现有模块方式加入 `corobot::corobot`，公开头文件位于 `include/corobot/`。
- 复用 `src/robot/include/corobot/robot_types.hpp` 的 `ImageFrame` 和 `ScalarType`，本次不移动已有公共类型。
- 增加相机契约测试与 `docs/camera-contract.md`，更新根 CMake、README 和验证说明。
- 无现有公共 API 破坏性变更；生产代码仅使用 C++17 标准库，不新增相机 SDK 依赖。
