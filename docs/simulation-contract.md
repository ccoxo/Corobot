# MuJoCo ROS 2 仿真与控制契约

## 仿真后端 (`python/simulation/mujoco/`)

- [world.py](../python/simulation/mujoco/world.py)：独占单线程 `MujocoWorld`，校验 hinge/slide 直接传动位置执行器，所有物理步进均由显式 `step()` 触发，拒绝非有限状态与异常警告。
- [viewer.py](../python/simulation/mujoco/viewer.py)：独立显示副本，渲染线程以约 60 Hz 刷新且不阻塞物理步进；交互模式下仅读取滑块目标并裁剪至模型精确范围。
- [ros2_server.py](../python/simulation/mujoco/ros2_server.py)：原生 `rclpy` ROS 2 仿真节点，按 50 Hz 推进 `MujocoWorld`，对外发布与订阅标准 `sensor_msgs/msg/JointState`（QoS：`KeepLast(8)`、`Reliable`、`Volatile`）。

## 控制层 (`hal/control/` + `ros2/`)

- `Control::process(const TeleoperatorAction& action_in)` 保持纯计算契约，不持有设备或中间件资源。
- `ChannelMapper` 在构造期离线校验通道、类型、单位及比例/偏置，防止非法输入或溢出下发。
- 原生 ROS 2 控制节点 [ControlNode](../ros2/include/control_node.hpp) 通过 `DeviceRegistry` 托管任意 `Control` 实现，并在发布指令前依据从端实测位置执行 `ensure_safe_goal_position()` 安全限幅。

## 单元测试

```sh
# MuJoCo 物理世界与 SO101 模型/视图隔离测试
PYTHONPATH=python /usr/bin/python3 -m unittest discover -s python/tests -v

# C++ 完整测试套件（含 HAL、Control、Registry、Standalone 与原生 ROS 2 节点测试）
ctest --test-dir build-ros2 --output-on-failure
```
