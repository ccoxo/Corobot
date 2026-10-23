# Design

## Context

动机及范围见 `proposal.md`。当前 `MujocoRobot::Impl` 同时管理 Fast DDS 实体和仿真请求协议；构造保存配置，connect 创建通信资源并完成 OPEN/CONFIGURE。Python 服务使用固定请求与回复 Topic，现有启动脚本通过环境变量选择 UDPv4。构建入口将 Fast DDS 依赖绑定在仿真开关下。

仓库已使用 Fast DDS 3.6.2；其本机头文件提供 UDPv4、SHM 及两者组合的内建传输设置，TypeSupport 持有共享所有权。本变更复用这些设施，不实现另一套 DDS 中间件抽象。`simplify-control-base` 的代码迁移已落地，但 SO101 原版和重构版均存在 90 秒验收超时；该事项单独保留。

## Goals / Non-Goals

**Goals:**
- 让非 Robot 的协议类也可以继承 DdsBase，具体 Robot 或 Teleoperator 通过组合接入。
- 用一个配置快照决定本地参与者、传输和端点部署；协议保留消息类型与业务含义。
- 使用普通 C++17 类、明确所有权和现有 Fast DDS API 完成资源管理。

**Non-Goals:**
- 不创建公共遥操作入口、统一 JSON/YAML 加载器、设备注册表或工厂。
- 不实现厂商设备、SDK 包装、多厂商 DDS 后端、Participant 共享池或跨实例 Topic 注册表。
- 不增加应用后台线程、自动重连、自动重发或新控制算法。
- 不改变仿真 IDL、轮询策略、业务期限或既有 SO101 验收期限。

## Decisions

### 1. 独立模块与组合关系

新增 `interfaces/dds/include/dds_config.hpp`、`dds_base.hpp`、`dds_base.cpp` 和 `corobot_dds` 目标。配置头文件使用标准库及本模块枚举，不依赖 Robot 或 Teleoperator；基类的受保护端点创建接口允许使用 Fast DDS 的 TypeSupport 和端点类型。

具体协议类继承 DdsBase。现有私有 `MujocoRobot::Impl` 直接继承即可，不额外添加一层包装；MujocoRobot 继续通过 unique_ptr 组合它。RobotConfig、TeleoperatorConfig 和 Control 不新增 DDS 字段。

替代方案：将 DDS 加入 Robot 基类会影响非 DDS 设备；让设备多重继承 Robot 和 DdsBase 会混合设备与通信生命周期；增加独立 SimulationClient 再转发一次当前 Impl 的全部调用没有必要。

### 2. 有限、类型明确的配置

本次配置以 C++ 值对象提供。未来入口可以将外部文件转换为相同对象，无需现在决定入口格式。

| 类型/字段 | 首版约定 |
| --- | --- |
| DdsConfig.domain_id | unsigned，项目支持 0 至 232；通用默认 0，不把此范围表述为 DDS 标准的通用限制 |
| participant_name | 非空字符串，通用默认 corobot；用于通信标识，不代替 robot_id/client/session |
| transport | 枚举 UdpV4、SharedMemory、UdpV4AndSharedMemory；默认 UdpV4 |
| discovery_announcement_period | 正毫秒时长，默认 250 ms，沿用已有重连发现设置；须能表示为 SDK 时长 |
| endpoints | DdsEndpointConfig 列表，每项有唯一逻辑 role、非空 topic_name 和 qos |
| endpoint.qos.reliability | Reliable 或 BestEffort，默认 Reliable |
| endpoint.qos.durability | Volatile 或 TransientLocal，默认 Volatile |
| endpoint.qos.history_depth | 正 int32，默认 8；固定 KEEP_LAST，样本资源上限按深度一致设置，首版单实例队列 |
| endpoint.qos.max_blocking_time | 非负毫秒时长，默认 0；仅应用于 Writer，Reader 不使用该字段 |

空端点表、重复/空 role、空 Topic、非法枚举、非法时长或队列深度在构造时抛出 invalid_argument。配置保存为快照，仅提供 const 访问，不支持打开期间修改。协议构造函数再校验自己需要的 role 集合和允许的 QoS，不在内部每层重复检查。

role 是本地配置键，例如 request/reply 或 command/state，不是线上消息的一部分。不同端点可以使用同一 Topic，但必须采用相同的已注册类型；类型和端点方向由子类代码绑定，不接受配置注入任意类型名。首版不提供网卡白名单、TCP、IPv6、XML profile、任意 SDK QoS 透传或 data sharing 开关；data sharing 保持关闭，与 SHM 传输的选择分开。需要这些功能时再按真实设备协议扩展。

选择有限枚举和数值字段而非暴露整套 SDK QoS，既便于后续文件加载，也保留实现可验证的范围。

### 3. 生命周期与端点扩展

公开接口限定为虚析构、非虚 open()/close()/is_open() 和只读 config()；构造为 protected，禁复制和移动。子类实现 protected 的纯虚 create_endpoints()。基类提供创建 Reader/Writer 的受保护辅助方法，参数为逻辑 role 与 TypeSupport，并提供按 role 取得对应端点引用的方法；不提供通用 void* send/receive/request 接口。

open 顺序为创建 Participant、Publisher/Subscriber、调用 create_endpoints、检查配置端点全部绑定、标记本地打开。已经打开时重复 open 不重建。任何阶段失败都清理本次资源、保持关闭并传播异常；允许调用方之后显式重新 open。open 不等待远端发现或业务握手，无远端时也可完成本地初始化。

端点辅助方法负责应用对应配置、复用同名同类型 Topic、注册类型并保留 TypeSupport 所有权；同名冲突类型或重复绑定 role 明确报错。所有 DDS 实体生命周期属于基类。子类通过按 role 取得的借用引用访问 SDK，不单独删除实体，不保留跨 close/open 的端点引用，不在 close 前留下未归还的 loan。受保护端点访问在未打开时报告明确错误。

close 按依赖顺序释放端点、Publisher/Subscriber、Topic、Participant，最后释放所保留的类型支持。类型支持不能只放在派生类成员中，否则派生成员可能先于基类资源销毁。close 幂等、noexcept；基类析构只走自身清理，不调用 create_endpoints 或其他派生虚函数，不发送 STOP。正常串行使用下释放应成功，意外 SDK 清理失败不得被记录为远端安全停机成功。

同一实例的应用调用由调用方串行化，基类不引入应用线程和监听回调；DDS 库内部线程仍由库管理。每个实例独立拥有 Participant，关闭时只释放本实例资源。先不引入共享 Participant，避免一个设备的 delete_contained_entities 影响另一个设备。

### 4. 迁移 MuJoCo 配置与协议

MujocoRobotConfig 增加 `DdsConfig dds`，默认值由仿真模块的 `default_mujoco_dds_config()` 构造。移除原顶层 domain，更新 C++ 示例和测试为 `config.dds.domain_id`。默认 Domain 77、request/reply Topic 名称不变，Participant 名称有明确默认值且可覆盖。

仿真配置必须恰有 request 和 reply 两个 role；客户端方向固定为 request Writer、reply Reader，消息类型保持现有生成的 Request/Reply。客户端要求 Reliable、Volatile、深度 8 和 Writer 零阻塞，拒绝改变这些协议约束的配置；通用 DDS 模块仍允许其他子类使用支持的其他 QoS。两侧 Topic 必须不同。

现有 OPEN、CONFIGURE、请求序号、会话标识、结果校验、单请求互斥及 operation_timeout 全部留在 Impl 中。connect 在 DDS open 后继续握手，成功前 is_connected 仍为 false。disconnect 先按既有期限尝试业务 STOP，再关闭本地 DDS。保持 2 秒默认请求预算、无自动重试和控制循环的现有行为。

### 5. Python 对端与配置优先级

为了让自定义 Topic 和传输真正可用，Python 服务增加可选的 keyword-only 参数：participant_name、request_topic、reply_topic、transport、discovery_announcement_period_ms；现有 positional domain 及全部默认行为保留。参数采用与 C++ 相同的枚举语义与校验规则。服务端继续固定既有协议 QoS，Writer 阻塞预算保持 100 ms。

现有服务场景 JSON 可读取这些可选字段并传给 serve；SO101 启动脚本按端透传对应字段。这里只扩展现有服务配置，不引入通用遥操作加载器或 Python DDS 基类。

在参与者创建前显式应用选定传输，不依赖进程环境暗中决定传输。配置的 transport 优先于 FASTDDS_BUILTIN_TRANSPORTS；示例默认仍为 UDPv4。未知传输或绑定不支持的设置在初始化前明确失败，不回退其他模式。共享内存模式仅作为同机通信使用，不宣称跨主机可达。

现有固定 Topic 文档需要改成“默认 Topic”，业务协议和 IDL 无须升级。测试夹具相应接收自定义部署参数，避免只验证客户端字段发生变化。

### 6. 独立构建与测试

新增 `COROBOT_BUILD_DDS`，默认 OFF。有效 DDS 开关为 `COROBOT_BUILD_DDS OR COROBOT_BUILD_SIMULATION`；启用仿真自动构建 DDS 目标，不要求用户同时设置两个开关，也不强制覆盖缓存值。Fast DDS/Fast CDR 的查找移至此共同条件，仿真特有生成与 Python 依赖仍由仿真开关控制。

测试覆盖三种构建：基础 HAL、仅 DDS、DDS 加仿真。DDS 模块测试使用 Fast DDS 已有动态类型设施构造一个小型测试消息，或等价的本地 C++ 测试类型，不依赖仿真生成类型，不新增 IDL 工具链。通过两个非 Robot 测试子类验证收发、可配置 Topic、实际传输和资源隔离；通过在 create_endpoints 中分阶段抛错验证失败清理及重新打开。测试等待必须有明确期限，不用固定 sleep 充当成功条件。

默认 MuJoCo 集成场景继续运行；增加自定义 Topic 往返、Topic 不匹配有界失败、协议非法 QoS 拒绝及配置传输覆盖环境变量的检查。SHM 与组合模式的同机测试检查实际生效的参与者配置，避免组合模式通过 UDP 掩盖 SHM 未启用。

## Risks / Trade-offs

- [通用配置不能保证不同设备自动互通] → 消息类型和协议由子类实现，非法协议配置离线拒绝。
- [只配置 C++ 导致对端仍监听旧 Topic] → 同时提供 Python 服务参数，并执行跨进程自定义 Topic 往返。
- [销毁顺序导致类型支持先释放] → 所有已注册 TypeSupport 的所有权保留到 Participant 销毁后，增加生命周期测试。
- [配置选项扩张] → 首版限定三种传输、两种可靠性/持久性和有界队列，不引入通用配置框架。
- [真实设备可能需要 keyed 多实例队列、网卡约束或厂商 SDK] → 这些能力不在首版承诺内，首个实际接入时按协议扩展；当前先证明不依赖 Robot 的复用。
- [SO101 现有验收超时干扰判断] → 记录当前基线并保留原期限；默认单元与 MuJoCo 集成必须通过，SO101 另列实际结果，不以本提案消除或掩盖旧变更的未完成项。

## Migration Plan

1. 实现独立 DDS 配置、生命周期及单独构建，先完成不依赖设备的测试和文档。
2. 迁移 MuJoCo 私有 Impl 和嵌套配置，更新现有调用方；新增 Python 部署参数及跨语言匹配测试。
3. 完成三种构建矩阵与协议回归，更新当前使用说明及本次验证记录。

不改动 IDL 或持久化标定。回退时成组撤销本变更的模块、构建、配置与调用方迁移，保留此前 Control 重构和其他工作区改动；不得只回退其中一侧的配置接口。
