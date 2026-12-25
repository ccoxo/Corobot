# 验证记录

## 2026-12-25：彻底移除 Fast DDS，重构为四层低耦合原生 ROS 2 架构

移除全部 Fast DDS / Fast CDR / `Simulation.idl` / SWIG / Java 相关模块（`interfaces/`、`hal/mujoco/`、`devices/ros2/`、`cmake/patches/`、`tests/simulation_smoke/`、`python/simulation/mujoco/server.py`、`python/tests/test_session.py` 及旧 DDS 示例与文档），将仓库收束为四层单向依赖架构：`hal/`（L1）← `drivers/virtual/`（L2）← `hal/control/` + `registry/`（L3）← `ros2/` + `standalone/` + `python/simulation/mujoco/`（L4）。

Linux x86_64（WSL2）/ GCC 14.3.0 Release，CMake 3.22.1、Ninja 1.10.1、ROS 2 Humble（`rclcpp 16.0.19`、`sensor_msgs 4.9.2`、`std_srvs`）、MuJoCo 3.17.0、nlohmann/json 3.12.0。

| 检查项 | 实际结果 |
| --- | --- |
| `build-release`（`COROBOT_BUILD_ROS2=OFF`） | 零警告构建通过，CTest **17/17 通过**（0.26 s），含 `corobot.registry`，无 ROS 2 / DDS 依赖 |
| `build-ros2`（`COROBOT_BUILD_ROS2=ON`） | 零警告构建通过，CTest **19/19 通过**（0.67 s），含原生 4 节点同进程零拷贝 + 服务 + 深度图测试 `corobot.ros2.nodes` |
| Python 单元测试（`python/tests`） | **10/10 通过**（0.496 s），零 Fast DDS 依赖 |
| SO-ARM101 原生 ROS 2 端到端闭环（`examples/so101_teleoperation/run.py --auto --headless --cycles 220`） | 50 Hz 完成 220 周期（4.4000 s），6 关节稳态值 `(0.1500, -0.1490, 0.2010, 0.1503, 0.2000, 0.5000)`，稳态误差均 `<= 0.0010 rad` |
| 源码树 Fast DDS / IDL / SWIG 残留检查 | 零匹配 |

## 2026-12-25：SO-ARM101 ROS 2 + MuJoCo 主从仿真闭环

通过 `devices/ros2/` 注册 `ros2_joint_state` 机器人/主端插件到解耦主入口 `corobot_app`（不修改 `app/main.cpp` 与 `runtime/`），复用 `python/simulation/mujoco/world.py`、`viewer.py` 与 `examples/so101_teleoperation/run.py`（`--backend ros2`）完成 SO-ARM101 六关节主从仿真闭环。

- `build-release`：零警告构建，CTest **23/23 通过**。
- `build-ros2`（`ROS_DOMAIN_ID=12`）：零警告构建，CTest **27/27 通过**（新增 `corobot.ros2.devices`）。
- 端到端 SO-ARM101 ROS 2 闭环验证（`/usr/bin/python3 examples/so101_teleoperation/run.py --backend ros2 --auto --headless --cycles 220`）：50 Hz 完成 220 周期（4.4003 s），六关节稳态跟随值 `shoulder_pan=0.1500`、`shoulder_lift=-0.1490`、`elbow_flex=0.2010`、`wrist_flex=0.1503`、`wrist_roll=0.2000`、`gripper=0.5000`（目标 `(0.15, -0.15, 0.20, 0.15, 0.20, 0.50)`），稳态误差均 `<= 0.0010 rad`。

## 2026-12-25：解耦调度主入口与设备注册表

新增 `runtime/`（`corobot_runtime` / `corobot::runtime`）、内置虚拟设备插件 `devices/virtual/`（`corobot_virtual_devices` + `corobot_virtual_registration`）与统一主入口 `app/`（`corobot_app`），保持既有 `hal/`、`interfaces/` 与 `examples/` 兼容。

Linux x86_64（WSL2）/ GCC 14.3.0 Release，CMake 3.22.1、Ninja 1.10.1、nlohmann/json 3.12.0（以及 `build-ros2` 中的 ROS 2 Humble `rclcpp 16.0.19`）。

| 构建目录 | 开关与检查 | 实际结果 |
| --- | --- | --- |
| `build-release` | `COROBOT_BUILD_ROS2=OFF`、默认开启 `COROBOT_BUILD_VIRTUAL_DEVICES=ON` | 零警告构建通过，CTest 23/23 通过（含 3 组 runtime 套件与 4 组 `corobot_app` CLI/配置测试） |
| `build-ros2` | `COROBOT_BUILD_ROS2=ON`、`ROS_DOMAIN_ID=12` | 零警告构建通过，CTest 26/26 通过 |
| `build-no-virtual` | `COROBOT_BUILD_VIRTUAL_DEVICES=OFF` | `corobot_app` 零警告独立编译链接，`--list` 输出无具体设备、仅内置控制器，验证主入口与具体设备完全解耦 |

实际命令（仓库根目录）：

```sh
cmake --build build-release
ctest --test-dir build-release --output-on-failure
./build-release/app/corobot_app --list
./build-release/app/corobot_app --config docs/runtime.example.json --hz 200 --cycles 3
cmake --build build-ros2
ROS_DOMAIN_ID=12 ctest --test-dir build-ros2 --output-on-failure
```

## 2026-12-25：独立 ROS 2 通信扩展模块

新增 `interfaces/ros2/`（`corobot_ros2` / `corobot::ros2`）及默认关闭的根目录开关 `COROBOT_BUILD_ROS2`，
提供 `Ros2Config`、`Ros2Base`、`to_rclcpp_qos()` 及三组独立测试；不修改既有 `interfaces/dds/` 与 HAL 契约。

Linux x86_64（WSL2）/ GCC 14.3.0 Release，CMake 3.22.1、Ninja 1.10.1、ROS 2 Humble（`rclcpp 16.0.19`、`rmw_fastrtps_cpp 6.2.10`、`std_msgs`、`sensor_msgs 4.9.2`）、nlohmann/json 3.12.0。

| 构建目录 | 开关与检查 | 实际结果 |
| --- | --- | --- |
| `build-release` | `COROBOT_BUILD_ROS2=OFF`、DDS OFF、仿真 OFF，根目录构建及完整 CTest | 构建成功（零警告），16/16 通过，`CMakeCache.txt` 无 ROS 2 / DDS 依赖 |
| `build-ros2` | `COROBOT_BUILD_ROS2=ON`、`ROS_DOMAIN_ID=12` 冲突环境下构建及完整 CTest | 构建成功（零警告），19/19 通过（含 3 组 ROS 2 测试，无重复日志初始化告警） |
| `build-ros2-notest` | `COROBOT_BUILD_ROS2=ON`、`BUILD_TESTING=OFF` 纯库构建 | 构建成功（零警告），仅链接 `rclcpp::rclcpp`，未查找 `sensor_msgs` |

三组 ROS 2 套件覆盖：

- `corobot.ros2.config`：默认值、配置快照、非法 Domain / 节点名 / 命名空间 / 话题名 / QoS / 进程内约束离线拒绝及 `to_rclcpp_qos()` 映射。
- `corobot.ros2.lifecycle`：虚生命周期与登记钩子动态分派、失败回滚及析构独立于子类 `close()`、展开后同名话题复用与类型冲突、方向/类型校验、多实例上下文隔离。
- `corobot.ros2.communication`：`Reliable`/`BestEffort` × `Volatile`/`TransientLocal` 全组合收发与 `get_actual_qos()` 读回、`sensor_msgs::msg::JointState` 回调派发与同节点轮询订阅隔离、同节点进程内零拷贝回环及跨 Domain 隔离。

实际命令（仓库根目录）：

```sh
cmake -S . -B build-release -G Ninja -DCMAKE_BUILD_TYPE=Release -DCOROBOT_BUILD_ROS2=OFF -DCMAKE_PREFIX_PATH=/home/ccc/Corobot/.tools/json-install
cmake --build build-release
ctest --test-dir build-release --output-on-failure

cmake -S . -B build-ros2 -G Ninja -DCMAKE_BUILD_TYPE=Release -DCOROBOT_BUILD_ROS2=ON -DCMAKE_PREFIX_PATH="/home/ccc/Corobot/.tools/json-install;/opt/ros/humble"
cmake --build build-ros2
ROS_DOMAIN_ID=12 ctest --test-dir build-ros2 --output-on-failure
```

本次未实测 MSVC、跨主机 ROS 2 发现、CycloneDDS RMW 或真实硬件设备适配器。

## 2026-10-21：独立 DDS 模块（C++ 阶段）

变更 `add-dds-base` 的 C++ 部分已实现；Python 部署参数及相应自定义配置集成测试
按用户要求暂停，任务 4.1 至 4.3 保留未完成。未修改 Fast DDS Python 第三方绑定。
本机绑定虽然暴露 `setup_transports()`，却没有暴露其 `BuiltinTransports` 参数类型；
整数参数被 SWIG 以 TypeError 拒绝，Python 三种显式传输需要后续解决此接口缺口。

Windows x86_64 / MSVC 19.43.34808 Release，使用已有 Fast DDS 3.6.2、Fast CDR 2.3.6。

| 构建目录 | 开关与检查 | 实际结果 |
| --- | --- | --- |
| `build-release` | DDS OFF、仿真 OFF，根目录构建及完整 CTest | 构建成功，16/16 通过 |
| `build-dds` | DDS ON、仿真 OFF，新目录配置/构建及完整 CTest | 构建成功，19/19 通过 |
| `build-simulation-verify` | DDS OFF、仿真 ON，自动包含 DDS，构建及完整 CTest | 构建成功，20/20 通过 |
| Python 原有单元测试 | 使用 `.venv` 与现有生成类型 | 17/17 通过 |
| 原有 MuJoCo 双进程集成 | 离线检查、22 个服务夹具场景 | 全部通过，包含两轮各 200 周期重放和服务替换恢复 |
| OpenSpec | `openspec validate add-dds-base --strict` | 通过 |

仅 DDS 的配置缓存没有 Python、Java、SWIG 查找或仿真生成目标；通信测试仅链接
`corobot_dds`，使用独立 uint32 CDR 类型，不依赖 Robot 或仿真 IDL。
三种传输分别配合 Reliable/BestEffort、Volatile/TransientLocal 全部组合完成收发；
测试读回参与者名称、发现周期、UDPv4/SHM 描述符及端点队列/QoS，并验证独立实例关闭
不会中断其他实例。`build-dds` 在 `FASTDDS_BUILTIN_TRANSPORTS=SHM` 下通过，
仿真目录中的相同 DDS 套件在 `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` 下通过，
因此两种冲突环境均未覆盖显式选择。data sharing 保持 OFF。

MuJoCo 离线测试覆盖默认 Domain 77、2 秒预算、默认 Topic、role 集合、协议 QoS、
自定义 Topic 的离线构造与角色重排，以及无远端时握手有界失败并释放本地参与者。
C++ 示例使用嵌套 `dds.domain_id`；未修改协议 IDL 和业务超时。
跨语言自定义 Topic 和 Python 显式传输尚未实现，不列为通过项。

实际命令（仓库根目录）：

```powershell
.tools/with-msvc.cmd cmake --build build-release
.tools/with-msvc.cmd ctest --test-dir build-release --output-on-failure
.tools/with-msvc.cmd cmake -S . -B build-dds -G Ninja -DCMAKE_BUILD_TYPE=Release -DCOROBOT_BUILD_DDS=ON '-DCMAKE_PREFIX_PATH=F:/code/Corobot/.tools/simulation-install;F:/code/Corobot/.tools/json-install'
.tools/with-msvc.cmd cmake --build build-dds
$env:PATH = "$pwd/.tools/simulation-install/bin;" + $env:PATH
$env:FASTDDS_BUILTIN_TRANSPORTS = 'SHM'
.tools/with-msvc.cmd ctest --test-dir build-dds --output-on-failure
.tools/with-msvc.cmd cmake --build build-simulation-verify
$env:FASTDDS_BUILTIN_TRANSPORTS = 'UDPv4'
.tools/with-msvc.cmd ctest --test-dir build-simulation-verify --output-on-failure
.tools/with-msvc.cmd cmake --install build-simulation-verify
$env:PYTHONPATH = "$pwd/python;$pwd/.tools/simulation-install/lib/site-packages"
.venv/Scripts/python.exe -m unittest discover -s python/tests -v
.venv/Scripts/python.exe tests/simulation_smoke/run_integration.py --prefix .tools/simulation-install --build build-simulation-verify --scene examples/mujoco_teleoperation/scene.xml --output .tools/add-dds-integration
.venv/Scripts/python.exe examples/so101_teleoperation/run.py --auto --headless --output .tools/add-dds-so101
```

SO101 本次单独运行在既有 90 秒期限内通过：两轮各 300 周期、每轮 6 秒物理时间，
600 行完整 CSV，两轮最终最大主从误差均为 `0.0005087706687346705 rad`，
低于原有 `0.003 rad` 阈值，重放比较保持 `1e-10`。没有延长期限或放宽容差。
与本机保存的 `.tools/simplify-control-so101-baseline/teleoperation.csv` 比较，
此前超时基线的 573 行完整记录与本次对应行完全一致，所有数值字段最大差异为 0。
这一次通过不构成对旧超时根因的定位或稳定性保证；保留先前记录，未勾选
`simplify-control-base` 的未完成任务。运行日志为 `.tools/add-dds-so101-run.log`，
本次完整数据位于 `.tools/add-dds-so101/teleoperation.csv`。

构建日志为本机 `.tools/add-dds-build.log`、`.tools/add-dds-simulation-build.log`，
集成场景日志与 CSV 位于 `.tools/add-dds-integration/`。
本次未实测 GCC/Clang、真实硬件或跨主机 SHM；不改变其他变更的任务状态。

## 2026-10-21：精简 Control 基类

`hal/control/include/control.hpp` 收敛为 15 行的动作处理基类，输入参数为
`action_in`，结果变量为 `action_out`。通道映射继承 `Control`；会话、周期推进
及轨迹输入迁至示例支持代码。旧 `ActionMapper` 和 `map()` 接口已移除。

本次在 Windows / MSVC Release 环境验证：

- 默认构建成功，完整 CTest **16/16 通过**；新增独立的外部遥操作测试目标。
- 启用仿真的构建成功，完整 CTest **16/16 通过**，两个 C++ 示例均可编译。
- 控制测试覆盖有状态子类、输入不变、输出独立、通道及类型转换、非法输入和溢出。
- 外部会话测试覆盖阶段顺序、失败清理、连接所有权、幂等停止、请求/确认/观测区分、轨迹重放与非法周期拒绝。
- MuJoCo 双进程离线检查及 **22 个服务夹具场景通过**，包括故障、重启和两轮各 200 周期的重放；未改变既有容差。
- SO101 `--auto --headless` **未通过原有 90 秒期限**：并行与单独运行均超时，未报告数值或跟随误差。
- 为区分重构回归与既有问题，使用改动前保存的 `control.hpp`、`control.cpp` 和 SO101 `main.cpp` 构建对照程序，其余库及运行环境相同。原版也在 90 秒超时；原版与重构版均完成 573/600 个周期，最后完整记录为第 2 轮的索引 272，573 行 CSV 完全一致，最大数值差异为 0。
- 已完成的首轮最终最大主从误差为 `0.0005087706687346705 rad`，低于 `0.003 rad`；此局部结果不代替两轮完整验收，超时原因尚未确定。

实际命令：

```powershell
.tools/with-msvc.cmd cmake --build build-release
.tools/with-msvc.cmd ctest --test-dir build-release --output-on-failure
.tools/with-msvc.cmd cmake --build build-simulation-verify
.tools/with-msvc.cmd ctest --test-dir build-simulation-verify --output-on-failure
.tools/with-msvc.cmd cmake --install build-simulation-verify
.venv/Scripts/python.exe tests/simulation_smoke/run_integration.py --prefix .tools/simulation-install --build build-simulation-verify --scene examples/mujoco_teleoperation/scene.xml --output .tools/simplify-control-integration
.venv/Scripts/python.exe examples/so101_teleoperation/run.py --auto --headless --output .tools/simplify-control-so101-isolated
.venv/Scripts/python.exe examples/so101_teleoperation/run.py --auto --headless --build .tools/simplify-control-baseline --output .tools/simplify-control-so101-baseline
```

本机日志和 CSV 位于上述 `.tools/simplify-control-*` 目录。仿真构建的警告来自生成的
SWIG 包装代码；本次未修改它们。当前 PATH 中未发现 GCC/Clang，未实测这些编译器或真实硬件。

## 2026-10-20：SO-ARM101 交互主从仿真

在 Windows / MSVC 及 MuJoCo 3.3.7 环境验证：

- 默认 Release 与启用仿真的构建成功，CTest 各 15/15 通过。
- Python 单元测试 17/17 通过，包括真实 SO101 模型、输入去重、
  非法输入拒绝、显示副本隔离和渲染阻塞期间继续推进物理状态。
- DDS 离线检查及 22 个服务夹具场景通过；新增操作员输入、局部/非有限/
  越界响应、无输入源，以及主手适配器借用和拥有连接的生命周期检查。
- SO101 自动验收完成两轮各 300 周期，每轮物理时间 6 秒；
  六关节主从位置逐周期重放一致，比较容差 `1e-10`。
  两轮最终最大主从关节误差均约 `0.000509 rad`，小于 `0.003 rad`。
- 实际打开两个命名窗口，调节主手 Control 滑块后从手跟随；
  关闭从手窗口后控制器退出，启动脚本完成清理并返回 0。

自动轨迹及控制器日志保存在 `.tools/so101-results-final/`；
交互记录保存在 `.tools/so101-interactive-verified/`；
协议回归日志保存在 `.tools/simulation-results-so101/`。
模型来源、启动及复现方式见 [SO101 指南](so101-simulation.md)。
本次未实测 GCC/Clang 或真实机械臂。

## 2026-10-20：目录压平

将 `control/` 移至 `hal/control/`，公开头文件由 `include/corobot/` 移至 `include/`，
Python 包由 `python/corobot/simulation/` 移至 `python/simulation/`，同步更新引用与构建配置。
在同一 Windows / MSVC 环境下，默认 Release 和启用仿真的构建均成功，
两套 CTest 均为 15/15 通过；Python 单元测试 12/12 通过。
新入口 `python -m simulation.mujoco.server --help` 及 setuptools 包发现检查通过。
双进程集成测试的离线检查和 17 个服务夹具场景全部通过，
日志保存在本机 `.tools/simulation-results-directory-refactor/`。

## 2026-10-20：MuJoCo / Fast DDS 双进程仿真

本机 Windows x86_64，MSVC 19.43.34808、CMake 3.30.5-MSVC23、Ninja。
固定依赖及第三方诊断解析补丁见 [环境记录](simulation-environment.md)，
复现命令见 [仿真与控制指南](simulation-contract.md)。

| 检查 | 实际结果 |
| --- | --- |
| 默认关闭仿真的 `cmake --build build-release` | 成功 |
| `ctest --test-dir build-release --output-on-failure` | 15/15 通过，含原有 14 组 HAL 和新增控制层 |
| 干净 `build-hal-only`，只提供 JSON 安装前缀 | 配置及构建成功，无仿真依赖要求 |
| 干净 `build-simulation-missing`，启用仿真但不提供 DDS | 按预期报出 fastcdr 缺失及安装前缀说明 |
| 干净 `build-simulation-verify`，启用仿真 | 类型生成、C++ 和 Python 扩展编译成功；CTest 15/15 通过 |
| Python 场景/会话单元测试 | 12/12 通过 |
| C++/Python 共享 IDL 冒烟往返 | `41/1.25/cpp -> 42/2.5/python`，通过 |
| 真实双进程适配器及故障夹具 | 离线检查及 17 个服务夹具场景通过 |
| C++ 控制程序 DLL 依赖 | dumpbin 检查通过，不包含 Python 或 MuJoCo |
| GCC/Clang | PATH 未发现 `g++`、`clang++`、`clang-cl`，VS LLVM 目录亦不存在，未实测 |

17 个服务夹具覆盖：正常适配器、模型未就绪、非法配置确认、STOP 确认丢失、
错误客户端/设备/版本/会话、迟到请求结果、缺失状态、NaN 状态、目标确认丢失、
步进结果丢失、状态响应延迟、服务进程退出、重复 STEP 重放、真实服务进程替换。
服务重启用例保留同一个 C++ 客户端，确认旧会话请求失败，再显式重新握手恢复。
所有等待及子进程都有有限期限，服务正常退出通过停止事件完成，无窗口依赖。

重复 STEP 夹具执行两次 200 周期的轨迹，并在两次之间 RESET：

| 运行 | 周期数 | 最终仿真时间 | 最近动作序号 | 角度终点误差 | 直线终点误差 |
| --- | --- | --- | --- | --- | --- |
| 0 | 200 | 2 s | 999 | 约 2.2×10⁻⁷ rad | 约 3.61×10⁻⁵ m |
| 1 | 200 | 2 s | 999 | 约 2.2×10⁻⁷ rad | 约 3.61×10⁻⁵ m |

表中误差由 CSV 显示精度计算，完整双精度状态已在 C++ 内以 `1e-10`
绝对容差逐周期比较；两次重放通过。跟随阈值保持 `0.001 rad/m`。
CSV 同时保留请求目标、确认目标和实测位置，位于本机
`.tools/simulation-results-final/replay.csv`；其他故障日志位于同一目录。

最初 0.01 m 的示例目标增量限制阻碍了直线关节在 2 秒内跟随，最终示例使用
0.05 m；没有放宽跟随误差阈值。重连测试也发现 DDS 默认 3 秒发现公告
间隔超过 2 秒客户端预算，双方改为 250 ms 公告后通过，未延长请求截止时间。
对该模型独立测量 10 次 1000 步调用，中位耗时 9.152 ms，最大 9.724 ms；
因此 1000 步上限在本机样例中明显小于 2 秒预算，但不构成其他模型的耗时上界。

构建和回归的实际命令：

```powershell
.tools/with-msvc.cmd cmake --build build-release
.tools/with-msvc.cmd ctest --test-dir build-release --output-on-failure
.tools/with-msvc.cmd cmake --build build-simulation-verify
.tools/with-msvc.cmd ctest --test-dir build-simulation-verify --output-on-failure
.tools/simulation-venv/Scripts/python.exe -m unittest discover -s python/tests -v
.tools/simulation-venv/Scripts/python.exe tests/simulation_smoke/run_integration.py --prefix .tools/simulation-install --build build-simulation-verify --scene examples/mujoco_teleoperation/scene.xml --output .tools/simulation-results-final
```

干净启用构建使用指南中的配置命令，将 `-B build-simulation` 改为
`-B build-simulation-verify`。Python 单元测试需设置指南中的 `PYTHONPATH`
及 DLL 路径。受限沙箱内 DDS 发现失败；实际双进程验收在允许同机 UDP 的
进程环境中完成，未修改防火墙。上述结果不等同于真实硬件或跨平台动力学验证。

## 2026-10-20：HAL 目录迁移

现有 28 个源码、头文件、模块构建文件和测试文件从 `src/` 迁至根目录 `hal/`，
迁移前后逐文件 SHA-256 一致。新增 `hal/CMakeLists.txt` 统一接入各模块，
根目录构建命令、库目标和公共头文件引用方式不变，文档路径同步更新。

MSVC Release 重新配置并构建成功，新目录下完整 CTest **14/14 通过**。
现有 Robot 测试目标未配置 `/utf-8`，重新编译仍报告 C4819 编码警告；
这次仅迁移目录与构建入口，没有修改该目标的编译选项。

## 2026-10-20：Camera 基类接入

Windows x86_64、MSVC 19.43.34808、CMake 3.30.5-MSVC23、Ninja、nlohmann/json 3.12.0。
Release 构建成功，完整 CTest **14/14 通过**：Robot 5 组、Teleoperator 5 组、Camera 4 组。
新增 Camera 套件包含 **17 个运行期用例**，以及抽象接口、配置类型、所有权和异常类型的编译期检查。

| 相机测试组 | 运行期用例数 | 验证内容 |
| --- | --- | --- |
| `corobot.camera.types` | 2 | 离线配置快照、默认可选字段、非法参数与无设备副作用 |
| `corobot.camera.lifecycle` | 5 | 发现、预热/无预热、重复连接、回滚、断开、析构及后台错误清理 |
| `corobot.camera.acquisition` | 7 | 同步采集、最新未消费帧、期限、帧龄、旋转/颜色、所有权及 Robot 接入 |
| `corobot.camera.depth` | 3 | 可选能力、启用状态、独立缓存、米制格式、旋转和无效数据 |

逐项规格覆盖见 [Camera 适配指南](camera-contract.md#契约验证)。
帧龄采用可控单调时间，生产者/消费者测试通过条件变量握手，测试总超时为 20 秒。
检查在 Release 中仍生效。模拟器不验证真实硬件时延、SDK 取消、传感器曝光时间或彩深配准。
200 ms 和 500 ms 是可覆盖的参考默认值，没有硬件性能测量依据。

在配置好的 MSVC 开发环境中运行：

```powershell
cmake --build build-release
ctest --test-dir build-release --output-on-failure
```

本机也可通过 `.tools/with-msvc.cmd` 载入 Visual Studio 2022 工具链后执行相同命令。
该脚本属于本机工具缓存，不是项目依赖。相机生产代码不新增 SDK 依赖，
测试目标使用标准线程库。已配置 MSVC `/W4 /permissive- /utf-8` 和 GCC/Clang
`-Wall -Wextra -Wpedantic -Wconversion`；本次相机实现尚未实测 GCC/Clang 或 POSIX。

## 历史记录：2026-10-19 Robot

2026-10-19，精简版在 Windows x86_64 上通过 Debug 和 Release 构建，两个配置均通过 5/5 项 CTest，包含 13 个运行期用例及编译期接口检查。
工具链：Clang 20.1.0（LLVM-MinGW 20250305）、CMake 3.31.6、Ninja 1.12.1、nlohmann/json 3.12.0。

| 测试组 | 验证内容 |
| --- | --- |
| types | 离线 Schema、元数据、实例路径隔离、路径组件检查 |
| lifecycle | 连接幂等、可选标定默认实现、无需标定时忽略损坏文件、自动/跳过校准、析构释放和失败清理 |
| observation | 扁平观测、缺失数据报错、图像副本及销毁后的数据寿命 |
| safety | 非法动作不下发、绝对/单步限幅、实际返回值、参考缺失与部分写入失败 |
| calibration | 子类按需加载、默认/显式路径、往返保存、损坏内容不改内存、保存失败保护旧文件 |

标定保存测试使用 Windows 真实文件占用触发替换失败，不再引入专用文件故障注入接口。
编译期检查抽象性、配置类型绑定、虚析构、noexcept、禁复制/移动。运行期检查不依赖会被 Release 关闭的 assert。

### 历史记录的复现

在仓库根目录的 PowerShell 中运行：

```powershell
$env:PATH = "$pwd\.tools\llvm-mingw-20250305-ucrt-x86_64\bin;$pwd\.tools\ninja;" + $env:PATH
$cmake = '.tools\cmake-3.31.6-windows-x86_64\bin\cmake.exe'
$ctest = '.tools\cmake-3.31.6-windows-x86_64\bin\ctest.exe'
& $cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Debug -DCMAKE_PREFIX_PATH="$pwd/.tools/json-install"
& $cmake --build build
& $ctest --test-dir build --output-on-failure
& $cmake -S . -B build-release -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$pwd/.tools/json-install"
& $cmake --build build-release
& $ctest --test-dir build-release --output-on-failure
```

`.tools/` 为本机工具缓存，不随源码分发。项目配置不自动联网下载依赖。
源码与测试共 9 个 C++ 文件；标定默认实现及其回归均保留在 `hal/robot/`。
该次未连接真实硬件；设备同步、量化、实时性和物理停机仍需具体适配器验证。该次未验证 POSIX 或 MSVC。
