# MuJoCo 仿真与 C++ 主从控制

## 构建和启动

已验证的依赖版本、第三方补丁和安装命令见
[仿真环境记录](simulation-environment.md)。
仿真默认关闭；控制层只依赖既有 HAL。
启用仿真会自动包含 `corobot_dds`。只需要 C++ DDS 通信时，使用默认关闭的
`COROBOT_BUILD_DDS`，无需 Python 或仿真类型工具链，见 [DDS 通信契约](dds-contract.md)。

```powershell
cmake -S . -B build-release -DCOROBOT_BUILD_SIMULATION=OFF
cmake --build build-release
ctest --test-dir build-release --output-on-failure
```

在已配置 MSVC 工具链的终端中，用独立构建目录启用仿真：

```powershell
cmake -S . -B build-simulation -G Ninja -DCMAKE_BUILD_TYPE=Release -DCOROBOT_BUILD_SIMULATION=ON '-DCMAKE_PREFIX_PATH=F:/code/Corobot/.tools/simulation-install;F:/code/Corobot/.tools/json-install' -DCMAKE_INSTALL_PREFIX=F:/code/Corobot/.tools/simulation-install -DCOROBOT_FASTDDSGEN_JAR=F:/code/Corobot/.tools/fastddsgen-4.3.0/share/fastddsgen/java/fastddsgen.jar -DJava_JAVA_EXECUTABLE=F:/coding/java/JDK21/bin/java.exe -DSWIG_EXECUTABLE=F:/code/Corobot/.tools/simulation-venv/Scripts/swig.exe -DPython3_EXECUTABLE=F:/code/Corobot/.tools/simulation-venv/Scripts/python.exe -DPython3_ROOT_DIR=C:/Users/chenn/miniforge3/envs/lerobot '-DCMAKE_CXX_FLAGS=/DWIN32 /D_WINDOWS /W3 /GR /EHsc /utf-8'
cmake --build build-simulation --target install
```

本机也可在每条 CMake/CTest 命令前使用 `.tools/with-msvc.cmd` 加载工具链。
`Simulation.idl` 是线协议唯一来源；配置阶段生成双方类型。
生成目录位于构建树，不提交生成代码。Python 类型支持需要 C++ 编译，
`install` 安装 `Simulation.dll` 和 Python 扩展，不能省略。
`corobot_control` 和 `corobot_mujoco_demo` 不链接 Python 或 MuJoCo。

Python 工程依赖入口为根目录 `pyproject.toml`，执行 `uv sync --locked` 创建 `.venv/`。
开发运行可使用 `PYTHONPATH` 指向源码及生成类型的安装位置：

```powershell
$env:PYTHONPATH = "$pwd/python;$pwd/.tools/simulation-install/lib/site-packages"
$env:PATH = "$pwd/.tools/simulation-install/bin;" + $env:PATH
$env:FASTDDS_BUILTIN_TRANSPORTS = 'UDPv4'
$env:PYTHONIOENCODING = 'utf-8'
uv run python -m simulation.mujoco.server examples/mujoco_teleoperation/scene.json
```

出现 `READY demo` 后，在第二个已设置 DLL 路径的终端运行：

```powershell
build-simulation/examples/mujoco_teleoperation/corobot_mujoco_demo.exe
```

服务无需窗口或渲染器。Ctrl+C 正常关闭服务；作为 Python 宿主运行时，
可向 `serve` 传入 `threading.Event` 并设置它以正常退出。
`STOP` 只结束控制会话，服务继续等待新的 `OPEN`。
服务异常后，先确认旧控制端已退出，再重启服务并显式重新连接；
不自动抢占遗留的活动会话。

## 协议

同机可信环境默认使用请求 Topic `corobot/simulation/request` 与结果 Topic
`corobot/simulation/reply`。通过 DDS domain 和 `robot_id` 区分设备。
示例使用 domain 77，同时运行多个实例时必须分配不同域。

C++ 配置的顶层 `MujocoRobotConfig::domain` 已移除，改为嵌套的 `dds.domain_id`。
`default_mujoco_dds_config()` 保留 Domain 77 和既有 Topic，参与者名称默认
`corobot-mujoco-client`。例如匹配现有示例服务的配置：

```cpp
MujocoRobotConfig config;
config.id = "demo";
config.dds.domain_id = 77;
config.dds.participant_name = "demo-controller";
config.channels = {{"arm", "rad", {-1.0, 1.0, 0.05}},
                   {"carriage", "m", {-0.2, 0.2, 0.05}}};
MujocoRobot robot(config);
```

配置必须恰有 `request` 和 `reply` 两个 role，Topic 不同；类型及方向固定为
Request Writer 和 Reply Reader。构造阶段拒绝不兼容的可靠性、持久性、深度及
非零请求 Writer 阻塞预算。默认 2 秒操作预算与 IDL 保持不变。
C++ 可配置 Topic、传输和发现周期，Python 服务新增部署参数按用户要求暂停，
当前服务仍使用默认 Topic，并由原有环境变量选择传输；现有示例继续采用 UDPv4。
因此当前不能通过服务场景文件配置两端自定义 Topic 或显式覆盖服务端传输环境。

| 项目 | 约定及依据 |
| --- | --- |
| 版本 | `WIRE_VERSION = 2`，精确匹配，不降级；新增 `READ_INPUT` |
| 通道容量 | 32，限制分配和消息大小，覆盖本示例的 2 个通道及常见小型双臂配置 |
| 身份/名称 | 最长 64 字节；客户端随机身份、服务端 UUID 会话，均独立于 DDS 端点身份 |
| 单位/错误文本 | 分别最长 8 / 256 字节 |
| 标量 | float64，按握手通道顺序排列；位置 rad 或 m，速度 rad/s 或 m/s |
| 请求顺序 | 每会话一个未完成请求，普通操作序号必须递增 1 |
| 最大步数 | 每请求 1000，限制单次不可取消的物理工作量；示例对应 1 秒物理时间 |
| 客户端超时 | 默认 2000 ms，可在构造配置中修改；发现、写入和等结果共用单调时钟截止时间 |
| DDS 写入 | 客户端最大阻塞时间为 0，队列满时立即失败；服务端最大阻塞 100 ms |
| QoS | RELIABLE、VOLATILE、KEEP_LAST 深度 8，最多 8 样本、1 实例、每实例 8 样本 |
| 发现公告 | 250 ms；默认 3 秒间隔曾导致超出 2 秒预算的重连失败 |
| 传输 | UDPv4、关闭 data sharing；不以共享内存或零拷贝作为前提 |

这些取值适用于当前同机小模型，不构成硬实时或远程部署性能保证。
1000 步上限和 2 秒等待预算独立于仿真时间，暂停场景不会让通信无限等待。
样例 1000 步调用实测 10 次最大耗时约 9.724 ms，测量记录见
[验证记录](verification.md)。

`OPEN` 返回有序通道名称、单位、模型范围及物理步长。
构造阶段的本地 Schema 始终可用；只有握手、通道及范围验证、CONFIGURE 目标
对齐和完整初态校验通过后，`MujocoRobot::is_connected()` 才返回真。
DDS 发现或匹配本身不能使设备就绪。
内部 `Impl` 继承 `DdsBase`，其 `is_open()` 只表示本地资源完整；握手失败会释放这些
资源且不报告 Robot 已连接。断开先尝试既有有界 STOP，再释放本地通信资源。

`SET_TARGET` 成功表示目标已完整校验并写入 `data.ctrl`。
结果返回实际接受目标；Python 不做隐蔽的二次限幅。
`READ_INPUT` 返回可选交互窗口的完整目标，使用 `Reply.targets` 和协商通道顺序。
它不下发目标、不推进时间，也不改变最近动作序号；无输入源时明确失败。
输入仍须由 C++ 经限幅后通过 `SET_TARGET` 提交。版本升级后须重新生成、
编译并安装两端类型支持，旧版本服务不会被静默兼容。

只有 `STEP` 推动物理时间。`READ_STATE` 返回独立快照，读取次数不会改变
`state_seq`；每次成功 STEP 将该计数增加 1。

示例第一周期的消息顺序为：

```text
OPEN(1) -> 通道及会话
CONFIGURE(2) -> 初始目标与完整初态
READ_STATE(3) -> 新鲜安全参考
SET_TARGET(4) -> 已接受目标，物理时间仍为 0
READ_STATE(5) -> 推进前状态
STEP(6, step_count=10, after_action=4) -> t=0.01, state_seq=1
READ_STATE(7) -> 相同物理时间的完整观测
```

第一点故意请求 `arm=π rad`、`carriage=0.3 m`。初态为
`0.2 rad/-0.1 m`，示例安全限制把目标裁剪为 `0.25 rad/-0.05 m`。
10 步后实测位置仍不同于确认目标。CSV 同时输出请求、确认和实测值，
避免把目标接受误认为物理运动完成。

超时示例：

```text
SET_TARGET(4) -> 服务端可能已应用
               结果丢失
本地截止时间到 -> 报告执行结果不确定、连接失效、停止后续周期
STOP(5)       -> 尽力清理，可跨越未完成的普通请求序号
```

客户端不会以新序号重试有副作用的请求，也不声称撤销远端已完成的运动。
迟到结果、错误客户端/设备/会话/请求身份不会满足当前等待。
匹配结果中的缺失状态或非有限数据直接使本次调用失败。

服务端缓存最后一条已完成请求及结果，相同序号和载荷重发原结果，
重复 STEP 不再次推进。同序号不同载荷、旧请求和普通跳号请求拒绝。
活动会话的重复 OPEN 返回原握手，其他客户端不能覆盖它。
STOP 终止会话并保留终止结果；RESET 恢复模型初态并终止旧会话。
重复的最后 RESET 仅返回原结果，不影响后来新会话的场景。
服务进程重启不继承旧会话；旧请求必须失败，控制端重新 OPEN 才可恢复。

## 场景与数值验证

`MujocoWorld` 只支持 hinge/slide、直接关节传动、单位 gear 和固定增益位置
执行器。名称缺失、重复绑定、力矩控制或不支持的传动在就绪前失败。
关节位置地址、速度地址与执行器索引分别从模型查询。
所有模型访问由服务的单个工作线程执行；DDS 原生接收线程只缓存消息，
Python 工作线程轮询取出并执行，不在接收回调中步进。

存在关键帧时使用第一个关键帧作为初态，否则使用模型默认初态。
RESET 明确恢复该初态及目标，并将仿真时间和状态计数置零。
正常目标写入只更新执行器控制量，不直接修改关节位置。
物理步进产生非有限状态、MuJoCo 警告或意外时间恢复时，场景失效，
会话停止接受后续动作；故障会话通过重启服务及新握手恢复。
正常暂停且未终止的会话可使用 RESET，直接使用场景 API 时也可显式调用 `reset()`。

示例模型使用无重力、1 ms 固定步长和 `implicitfast` 积分器：

| 关节 | 位置增益 | 速度增益 | 关节阻尼 | 示例最大目标增量 |
| --- | --- | --- | --- | --- |
| hinge | 80 | 4 | 1 | 0.05 rad |
| slide | 100 | 20 | 1 | 0.05 m |

控制周期为 10 ms，即每周期推进 10 步。轨迹按周期索引生成，
200 周期中后 100 周期保持终点。首点使用超范围输入展示限幅。
终点允许误差为 `0.001 rad` 和 `0.001 m`；此阈值用于该模型的
稳态跟随，不宣称对其他负载或模型有效。重置重放用 `1e-10` 绝对误差
比较全部位置、速度；固定输入的直接后端测试使用 `1e-12`。
逐步运动测试还要求第一次步进后位置位于初态与目标之间，排除瞬移实现。

## 控制层接口

`Control` 的唯一处理入口为 `process(const TeleoperatorAction& action_in)`，
具体算法继承它，按值返回 `action_out`，同一实例由调用方串行访问。
基类不访问设备；调用方负责采样、下发和控制循环：

```cpp
auto action_in = leader.get_action();
auto action_out = control.process(action_in);
auto accepted = robot.send_action(action_out);
```

`channel_mapper.hpp` 中的 `ChannelMapper` 继承 `Control`，在构造时验证完整的一对一映射。每个映射显式给出源键、
目标键、两侧单位、比例和偏置；支持 float32/float64 精度转换。
输入类型不匹配、非有限值或转换溢出时，在发送从端动作前失败。

```cpp
#include "channel_mapper.hpp"
#include "teleoperation.hpp"

using namespace corobot;
using namespace corobot::examples;

ChannelMapper mapper(leader.action_features(), robot.action_features(), {
    {"angle_deg", "arm.pos", "deg", "rad", std::acos(-1.0) / 180.0, 0.0},
    {"distance_cm", "carriage.pos", "cm", "m", 0.01, 0.0}
});
SimulationControlClient simulation(robot);
std::uint32_t steps = 0;
TeleoperationSession session(leader, robot, mapper, [&] { simulation.step(steps); });
session.start();
steps = control_steps(0.01, simulation.timestep());
auto result = session.cycle();
session.stop();
```

示例支持接口 `TeleoperationSession`、`CycleResult` 和 `control_steps` 位于
`examples/common/teleoperation.hpp`，链接内部目标 `corobot_example_teleoperation`。
它们不属于 `corobot_control` 公共接口；轨迹主端位于
`examples/mujoco_teleoperation/trajectory_teleoperator.hpp`。

`TeleoperationSession` 按采样、`process`、发送、推进、观测顺序执行，
分别保存请求目标、确认目标与实测观测。
它只清理本次启动建立的连接，预先已连接的设备仍归调用方
管理。启动或周期失败按从端、主端顺序清理并传播异常，不执行下一阶段或周期。
调用方须串行访问同一设备和共用它的 `SimulationControlClient`。
RESET 仅在循环暂停且没有未完成请求时使用；完成后必须重新连接。
通用 Robot 基类未增加仿真方法。

## 验收命令

```powershell
ctest --test-dir build-simulation --output-on-failure
uv run python -m unittest discover -s python/tests -v
uv run tests/simulation_smoke/run_integration.py --prefix .tools/simulation-install --build build-simulation --scene examples/mujoco_teleoperation/scene.xml --output .tools/simulation-results
```

Python 单元测试使用前述 `PYTHONPATH` 和 DLL 路径。
集成脚本自行设置这些路径，创建独立服务进程并有限等待其正常退出。
故障注入只位于测试夹具，生产服务不提供丢包或异常结果配置。
网络受限的沙箱无法完成 DDS 发现，必须在允许同机 UDP 的环境执行；
不能把超时当作通过或通过无界等待掩盖它。
