# SO-ARM101 ROS 2 主从仿真

本示例启动两个独立的 SO101 MuJoCo ROS 2 仿真节点（`SO101 LEADER - Control sliders` 与 `SO101 FOLLOWER`）和一个原生 C++ ROS 2 控制节点 `corobot_ros2_node control`。
模型来自 MuJoCo Menagerie，完整来源与许可证见 [模型记录](../models/so101/SOURCE.md)。

## 构建与启动

先在已加载 ROS 2 Humble 环境的终端中开启 `-DCOROBOT_BUILD_ROS2=ON` 构建：

```sh
source /opt/ros/humble/setup.bash
cmake -S . -B build-ros2 -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DCOROBOT_BUILD_ROS2=ON -DCMAKE_PREFIX_PATH="/path/to/json-install;/opt/ros/humble"
cmake --build build-ros2
```

方式一：使用启动脚本（交互打开双窗口，关闭任一窗口自动回收全部进程）：

```sh
/usr/bin/python3 examples/so101_teleoperation/run.py
```

方式二：使用标准 ROS 2 launch 文件：

```sh
ros2 launch ros2/launch/so101_teleop.launch.py
```

操作步骤：
1. 在 `SO101 LEADER - Control sliders` 窗口右侧展开 **Control**。
2. 拖动 `shoulder_pan`、`shoulder_lift`、`elbow_flex`、`wrist_flex`、`wrist_roll`、`gripper` 滑块（单位 `rad`）。
3. 观察主手响应后，从手经 ROS 2 `sensor_msgs/JointState` 与 C++ `ControlNode` 实时跟随（单周期安全限幅 `0.05 rad`）。

## 通信拓扑（纯 ROS 2 标准消息）

- `/so101/leader/joint_states` (`sensor_msgs/JointState`)：主手 MuJoCo 节点 → `ControlNode`
- `/so101/follower/joint_states` (`sensor_msgs/JointState`)：从手 MuJoCo 节点 → `ControlNode`（提供安全限幅参考）
- `/so101/follower/joint_commands` (`sensor_msgs/JointState`)：`ControlNode` → 从手 MuJoCo 节点

## 无头自动验收

```sh
/usr/bin/python3 examples/so101_teleoperation/run.py --auto --headless --cycles 220
```

主手按平滑六关节轨迹运动至目标 `(0.15, -0.15, 0.20, 0.15, 0.20, 0.50)` rad 并保持，遥测输出保存在 `.tools/so101-results/telemetry.log`。
