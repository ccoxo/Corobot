# SO-ARM101 主从仿真

本示例启动两个独立的 SO101 MuJoCo 世界和一个 C++ 控制进程。
在 `SO101 LEADER - Control sliders` 窗口调节目标，
`SO101 FOLLOWER` 跟随主手的实际关节位置，包括夹爪。
模型来自 MuJoCo Menagerie 的固定提交，完整来源与许可证见
[模型记录](../models/so101/SOURCE.md)。

## 构建与启动

需要现有 [仿真环境](simulation-environment.md)，并启用 `COROBOT_BUILD_SIMULATION=ON`。
协议现为版本 2，增加操作员输入读取；更新后需重新安装生成的 Python 类型支持。
本机已配置的构建可直接执行：

```powershell
.tools/with-msvc.cmd cmake --build build-simulation-verify
.tools/with-msvc.cmd cmake --install build-simulation-verify
uv sync --locked
uv run examples/so101_teleoperation/run.py
```

启动脚本自动设置 DLL、Python 包和 DDS 传输路径，等待两端就绪后启动 C++。
安装目录、构建目录和日志目录可分别通过 `--prefix`、`--build`、`--output` 指定。
默认日志位于 `.tools/so101-results/`，启动失败会显示服务日志。

Python 版本及依赖由根目录 `.python-version`、`pyproject.toml` 和 `uv.lock` 管理，
项目环境位于 `.venv/`。Fast DDS 及生成的 Simulation 原生扩展仍由 CMake 安装，
启动脚本通过 `--prefix` 接入该安装目录。

1. 在标题包含 `LEADER` 的窗口右侧展开 **Control**。
2. 拖动 `shoulder_pan`、`shoulder_lift`、`elbow_flex`、`wrist_flex`、
   `wrist_roll`、`gripper` 的滑块。
3. 观察主手先运动、从手随后跟随。**Joint** 面板不是动作入口。
4. 关闭任一窗口或在启动终端按 Ctrl+C，脚本回收本次启动的进程。

所有输入均为 rad。夹爪值是模型转角，不是百分比或开口米数。
主手滑块端点按模型精确范围裁剪，C++ 对主从两端均施加每周期 `0.05 rad`
的相对位置限幅。关节碰撞或伺服力矩限制可能让实测位置无法达到目标。
窗口显示副本不控制物理时间；窗口中的暂停、重置或拖拽不改变协议世界。

## 控制流程

主手与从手分别使用 DDS 域 81、82，身份及显式通道绑定位于
[scene.json](../examples/so101_teleoperation/scene.json)。
两个场景均引用同一份原始模型，各自拥有独立状态和控制会话。

每个 C++ 周期按以下顺序执行：

1. `READ_INPUT` 采集主手窗口目标；采样不下发、不推进。
2. 主手 `MujocoRobot::send_action()` 限幅并确认目标。
3. 主手显式推进 20 ms。
4. `MujocoTeleoperator::get_action()` 读取六个关节的实测位置。
5. `ChannelMapper::process(action_in)` 返回一对一映射的 `action_out`，
   由示例支持层 `corobot::examples::TeleoperationSession` 下发从手目标、
   显式推进从手 20 ms，再读取观测。

`ChannelMapper` 继承仅负责动作处理的 `Control` 基类；设备连接、周期与仿真推进
由 `examples/common/` 中的会话和本示例主循环负责。

原模型步长为 5 ms，因此每端每周期推进 4 步。交互模式按墙钟节流，
调度落后时不突发补步，不承诺硬实时。显示线程以约 60 Hz 刷新独立副本，
服务线程只发布最新状态快照，渲染等待不会阻塞 DDS 和物理推进。
通信或物理错误会结束控制流程，不能继续使用旧观测。

主手适配器只关闭自己建立的连接；复用调用方已连接的机器人时，
由调用方负责该连接的最终清理。主手不支持力反馈。

## 自动验收

```powershell
uv run examples/so101_teleoperation/run.py --auto --headless
```

`--auto` 执行两轮各 300 周期、每轮 6 秒的确定性六关节轨迹。
第一半程平滑运动，第二半程保持目标；轮次之间显式 RESET。
程序逐周期比较两轮主从位置，绝对容差 `1e-10`；每个关节的最终主从误差
要求不超过 `0.003 rad`。该阈值只用于此空载轨迹的仿真验收。
省略 `--headless` 可观察自动轨迹；自动模式不接收滑块输入。

`teleoperation.csv` 记录每个关节的操作员输入、主手实测位置、
从手确认目标和从手实测位置，便于区分目标、限幅和动态跟随。
自动验收有 90 秒墙钟期限，子进程清理也有期限。

当前主从两端采用同一 SO101 模型，未模拟真实主手的不同减速比与拖动力感。
本示例不涉及串口、电机 ID 配置、实物标定或真实机械臂。
