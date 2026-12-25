# Corobot 四层架构与原生 ROS 2 集成

Corobot 采用严格单向依赖的四层架构，保证层与层之间低耦合、模块内部高内聚，并将 ROS 2 放在最外层完整释放其原生能力（`--ros-args`、话题重映射、参数系统、标准 Service、多频率异步定时器、进程内零拷贝与 `ros2 launch`）：

```text
Layer 4 · 系统集成层 (最外层)
  ├── ros2/                      原生 ROS 2 节点包 (Robot/Teleop/Camera BridgeNode, ControlNode, launch/)
  └── python/simulation/mujoco/  MuJoCo 原生 ROS 2 仿真节点 (Sim-to-Real 同构)
        │ (仅依赖抽象 HAL、Control 与 DeviceRegistry)
        ▼
Layer 3 · 控制与抽象工厂层 (零 ROS 2 / 零具体驱动依赖)
  ├── hal/control/  Control 基类、ChannelMapper
  └── registry/     极简 DeviceRegistry + AutoRegister
        │
        ▼
Layer 2 · 可插拔驱动层 (横向完全隔离，各自内聚硬件通信细节)
  └── drivers/virtual/   无硬件确定性虚拟驱动（后续实机串口/CAN/相机驱动按同结构接入）
        │
        ▼
Layer 1 · 核心硬件抽象层 (最稳定内核，公开头仅依赖 C++17 STL)
  └── hal/{robot, teleoperator, cameras, common}
```

## 原生 ROS 2 节点 (`ros2/`)

所有节点集中声明在 [ros2_nodes.hpp](../ros2/include/ros2_nodes.hpp)，由统一入口 `corobot_ros2_node` 启动：

| 节点类 | 托管抽象对象 | 标准 ROS 2 接口 |
| --- | --- | --- |
| `RobotBridgeNode` | 任意 `corobot::Robot`（按 `driver_type` 参数创建） | 发布 `joint_states`，订阅 `joint_commands`，提供 `configure` / `calibrate` (`std_srvs/Trigger`) |
| `TeleopBridgeNode` | 任意 `corobot::Teleoperator` | 发布 `joint_states` |
| `CameraBridgeNode` | 任意 `corobot::Camera` / `DepthCamera` | 独立帧率发布 `image_raw` (`rgb8`/`bgr8`) 与可选 `depth/image_raw` (`32FC1`) |
| `ControlNode` | 任意 `corobot::Control`（默认 `identity`，支持 `channel_mapper`） | 订阅 `leader/joint_states` 与 `follower/joint_states`，经安全限幅后发布 `follower/joint_commands` |

### 接入新驱动（零修改 `ros2/` 与 `hal/`）

1. 在 `drivers/<name>/` 实现 `corobot::Robot` / `Teleoperator` / `Camera`。
2. 在独立 `registration.cpp` 中通过 `corobot::AutoRegister` 注册，并将其 `OBJECT` 目标链接到 `corobot_ros2_node`。
3. 运行时直接通过 `--ros-args -p driver_type:=<name>` 启动即可。
