# Corobot C++ robot contract

C++17 hardware interface for robot lifecycle, typed observations/actions, safe target
clipping and per-instance JSON calibration. Concrete hardware adapters inherit `corobot::Robot`.

现有 C++ 硬件抽象层集中在根目录 `hal/`，后续 Python 和前端代码可作为并列模块扩展：

```text
hal/
├── CMakeLists.txt
├── robot/
├── teleoperator/
├── cameras/
├── control/
├── mujoco/
└── common/
```

根目录 `CMakeLists.txt` 统一接入 HAL，构建命令及 `corobot::corobot` 链接目标保持不变。

See [the adapter guide](docs/robot-contract.md), [build verification and scenario coverage](docs/verification.md),
and the [OpenSpec change](openspec/changes/define-cpp-robot-contract/proposal.md).

## Build

Requires a C++17 compiler, CMake 3.20+, and an installed nlohmann/json 3.12+ CMake package.
Dependencies are not downloaded during configuration. With a compiler and build tool on PATH:

```sh
cmake -S . -B build -DCMAKE_PREFIX_PATH=/path/to/json/install -DCMAKE_BUILD_TYPE=Debug
cmake --build build --config Debug
ctest --test-dir build -C Debug --output-on-failure
```

Use `-DBUILD_TESTING=OFF` to build just the static library. Consumers link
`corobot::corobot`; public headers use standard-library types and do not expose JSON.
各模块的公开头文件直接放在 `include/` 下，例如 `#include "robot.hpp"`。
机器人头文件与测试位于 `hal/robot/`，内部标定持久化实现由 `hal/common/` 共享。
The test adapter is a deterministic simulator in `hal/robot/tests/`, not a physical robot driver.

主手、遥控器和键盘等主端继承 `corobot::Teleoperator`，通过同一 `corobot::corobot`
目标使用。主端接口和测试位于 `hal/teleoperator/`，详见 [Teleoperator 适配指南](docs/teleoperator-contract.md)。

相机适配器继承 `corobot::Camera`，支持深度时同时实现 `corobot::DepthCamera`。
公共配置、接口与无硬件契约测试位于 `hal/cameras/`，复用同一目标及 `ImageFrame`，
详见 [Camera 适配指南](docs/camera-contract.md)。当前模块不包含具体相机驱动或配置工厂。

## MuJoCo 仿真与主从控制

`hal/control/` 提供 `Control` 基类，具体遥操作算法继承它并实现
`process(const TeleoperatorAction& action_in)`，按值返回 `RobotAction`：

```cpp
auto action_in = teleoperator.get_action();
auto action_out = control.process(action_in);
auto accepted = robot.send_action(action_out);
```

`control.hpp` 仅包含输入处理输出接口；`channel_mapper.hpp` 提供显式通道映射实现。
会话与周期调度位于 `examples/common/`，确定性轨迹主端位于 MuJoCo 示例中。
设置 `-DCOROBOT_BUILD_SIMULATION=ON` 可构建独立的 Fast DDS 仿真适配器，
由 C++ 控制进程驱动 Python MuJoCo 服务。该选项默认关闭。
Python 服务位于 `python/simulation/mujoco/`，模块入口为 `simulation.mujoco.server`。

独立 C++ DDS 模块位于 `interfaces/dds/`，默认关闭的 `COROBOT_BUILD_DDS`
可单独构建 `corobot_dds`，不要求 Python 或仿真 IDL 生成；启用仿真自动包含该目标。
配置、协议子类和生命周期说明见 [DDS 通信契约](docs/dds-contract.md)。
MuJoCo C++ 的 Domain 配置现使用 `config.dds.domain_id`，默认仍为 77。

依赖安装、Windows 兼容补丁见 [仿真环境记录](docs/simulation-environment.md)；
构建、启动、协议、限幅及重置重放见 [仿真与控制指南](docs/simulation-contract.md)。

SO-ARM101 双臂仿真见 [SO101 主从示例](docs/so101-simulation.md)：
在主手窗口调节六个关节目标，从手通过 C++ / DDS 跟随主手实测位置。

在根目录使用 `uv` 管理 Python 环境与依赖：

```powershell
uv sync --locked
uv run examples/so101_teleoperation/run.py
```

`.python-version` 固定 Python 版本，`uv.lock` 锁定依赖，环境位于 `.venv/`。
需要重新生成 DDS 类型支持时，使用 `uv sync --locked --group build` 安装 SWIG。
Fast DDS 原生库及类型支持的构建步骤见上述仿真指南。
