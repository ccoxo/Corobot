# Corobot

C++17 机器人硬件抽象层（HAL）、纯算法控制层与原生 ROS 2 集成框架。

## 四层低耦合架构

```text
hal/          # Layer 1: 核心抽象契约 (Robot / Teleoperator / Camera / DepthCamera / Safety)
              #          以及 Layer 3 纯控制基类 (hal/control: Control / ChannelMapper)
registry/     # Layer 3: 极简抽象组件工厂 (DeviceRegistry / AutoRegister)
drivers/      # Layer 2: 可插拔设备驱动 (当前内置 drivers/virtual/)
ros2/         # Layer 4: 原生 ROS 2 节点包 (Robot/Teleop/Camera BridgeNode, ControlNode, launch/)
python/       # Layer 4: MuJoCo 原生 ROS 2 仿真节点 (simulation.mujoco)
```

详见 [四层架构与原生 ROS 2 集成](docs/ros2-architecture.md)、[机器人契约](docs/robot-contract.md)、[主端契约](docs/teleoperator-contract.md)、[相机契约](docs/camera-contract.md)、[SO-ARM101 主从仿真](docs/so101-simulation.md) 与 [验证记录](docs/verification.md)。

## 构建与测试

依赖 C++17 编译器、CMake 3.20+ 与 nlohmann/json 3.12+；默认关闭 ROS 2，核心 HAL 零 ROS 2 依赖：

```sh
# 1. 基础构建（零 ROS 2 依赖）
cmake -S . -B build-release -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH=/path/to/json-install
cmake --build build-release
ctest --test-dir build-release --output-on-failure

# 2. 启用原生 ROS 2 节点包构建（需先 source ROS 2 环境）
source /opt/ros/humble/setup.bash
cmake -S . -B build-ros2 -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DCOROBOT_BUILD_ROS2=ON -DCMAKE_PREFIX_PATH="/path/to/json-install;/opt/ros/humble"
cmake --build build-ros2
ctest --test-dir build-ros2 --output-on-failure
```

## 运行示例

```sh
# 查看已注册驱动与控制器
./build-ros2/ros2/corobot_ros2_node list

# SO-ARM101 双臂 MuJoCo + 原生 ROS 2 仿真主从控制（见 docs/so101-simulation.md）
/usr/bin/python3 examples/so101_teleoperation/run.py
# 或使用标准 ros2 launch
ros2 launch ros2/launch/so101_teleop.launch.py
```
