# Design

## Context

动机见 `proposal.md`。当前 `control.hpp` 暴露映射、会话、轨迹输入及步数换算；`control.cpp` 实现这些职责。两个仿真示例使用同一个会话类和通道映射器，只有基础 MuJoCo 示例使用轨迹主端。现有 `hal/control/tests.cpp` 同时验证映射与会话失败清理。

主端动作已经是 `RobotAction` 的语义别名，无需增加数据容器。现有规格要求显式映射、采样到观测的执行顺序和失败清理；这次将后两项明确归属外部会话，保留其行为。

## Goals / Non-Goals

**Goals:**
- 让自定义算法只需继承 `Control` 并实现一个处理函数。
- `control.hpp` 只依赖动作类型；仅使用基类的代码不需要设备、会话或仿真接口。
- 移出已有非处理职责，保持现有示例可运行和错误传播语义。
- 以最少的类型、文件及检查表达现有需求。

**Non-Goals:**
- 不增加配置基类、工厂、注册表、插件加载、算法流水线、线程或定时器。
- 不新增滤波、逆运动学、力反馈或多设备路由算法。
- 不改动硬件安全限位及通信协议；不承诺硬实时。

## Decisions

### 1. 一个基类、一个处理入口

`control.hpp` 只声明 `Control`：公开虚析构函数与纯虚函数 `RobotAction process(const TeleoperatorAction& action_in)`。函数接收只读输入并按值返回输出，不保存设备引用、设备指针或回调。基类没有生命周期、Schema 查询或默认处理逻辑。

输入参数及调用方输入变量统一命名为 `action_in`，处理实现的结果变量及调用方接收变量统一命名为 `action_out`。子类、测试和当前使用文档采用同一约定。输出仍通过返回值交付，不增加输出参数。示意调用为 `auto action_out = control.process(action_in);`；外部周期结果中的 `requested`、`accepted`、`observation` 保留各自语义。

`process` 为非 const，允许具体算法保存历史数据；基类本身不保存算法状态，不预设 reset 接口。调用方串行访问同一实例。动作名称、类型及物理单位由具体算法构造时获得的契约确定。非法数据抛出 `std::invalid_argument`，算法无法完成处理时传播明确异常；不返回零值或旧值伪装成功。

替代方案：保留 `ActionMapper` 再让 `Control` 包装它，会重复同一抽象职责；将采样和下发作为基类钩子，会重新引入设备编排。因此直接替换旧抽象，不提供别名、旧 `map()` 或兼容适配器。

### 2. 具体通道转换与基类分开

保留 `ChannelMapping` 和 `ChannelMapper` 的已有名称与必要数据，移入 `hal/control/include/channel_mapper.hpp`；`ChannelMapper final : public Control` 实现 `process()`。实现位于 `hal/control/channel_mapper.cpp`，移除旧的 `hal/control/control.cpp`。保留 `corobot_control` 库目标。

该实现继续在构造时校验 Schema 与映射配置，在处理入口验证完整输入，并检查转换结果有限性和 float32 范围。复用已有动作校验函数，不重复实现通用校验器。位置安全限制仍由 Robot 下发接口执行。

拒绝为这一实现增加策略对象或二级映射接口；不通过删除单位、完整性或溢出检查来缩短代码。

### 3. 旧编排职责离开 hal/control

- 将现有 `TeleoperationSession`、`CycleResult` 和 `control_steps` 移至 `examples/common/teleoperation.hpp` 与 `.cpp`，放在 `corobot::examples` 命名空间；保留已有成功、失败及连接所有权语义。
- 会话接收 `Control&`，每周期执行 `get_action -> process -> send_action -> advance -> get_observation`。保留显式、非空的推进回调。设备连接、停止及调度均不进入 Control。
- 将 `TrajectoryTeleoperator` 移至 `examples/mujoco_teleoperation/trajectory_teleoperator.hpp` 与 `.cpp`，同样作为示例支持类型；只迁移必要逻辑，不扩大成新的 HAL 产品接口。
- 两个示例引用新的映射头文件及示例支持头文件。调用方继续分别保留请求目标、确认目标与实测观测。

直接在两个 main 中复制连接清理会制造重复逻辑；将现有会话搬到新的通用运行时框架又超出需求。因此只复用已存在的示例支持代码，不新增编排抽象。

### 4. 构建和测试边界

`corobot_control` 只编译映射实现；公共基类不包含 `robot.hpp`、`teleoperator.hpp` 或 `<functional>`，通过动作类型头文件使用现有类型。

示例支持代码可用一个小型内部 CMake 目标同时供两个示例和编排测试链接，只有启用示例或测试时才构建，不从 `corobot_control` 反向依赖它。轨迹源文件直接用于唯一消费示例及相关测试。默认关闭仿真时，基类、映射和编排单元测试仍可运行，不需要 DDS 或 MuJoCo。

将原有测试按职责迁移：`hal/control/tests.cpp` 验证抽象接口、转换和错误；`tests/teleoperation/` 验证外部会话顺序、失败清理、轨迹与步数计算。用一个保存累计值的简单测试子类验证非 const 的扩展能力，不新增生产算法。

## Risks / Trade-offs

- [旧源码调用方无法直接编译] → 同步迁移仓库内所有调用点和文档，明确不提供兼容层。
- [迁移时丢失异常清理] → 保留并迁移现有阶段故障注入测试，覆盖启动失败、运行失败、重复停止及预先已连接设备的所有权。
- [只运行默认构建漏掉可选示例错误] → 同时构建启用仿真的配置，并执行现有双进程重放与 SO101 自动验收。
- [模块代码减少但全仓库行数不一定明显减少] → 目标是消除职责混合及重复抽象；保留仍有消费者的必要示例行为，不以行数为唯一验收依据。

## Migration Plan

1. 引入最小基类，迁移通道处理实现和对应测试，移除旧抽象。
2. 迁移会话、轨迹和步数支持代码及测试，更新两个示例与构建依赖。
3. 更新当前使用文档，搜索并消除活动源码中的旧接口调用；归档规格和历史验证记录保持历史含义。
4. 执行默认构建和完整 CTest，再验证可选仿真构建与已有自动验收。缺少运行依赖时如实记录未验证项，不以旧结果替代本次验证。

这是一次源码级迁移，无持久化格式变化。回退时撤销本次实现改动及调用方迁移，保留工作区内与本变更无关的修改。
