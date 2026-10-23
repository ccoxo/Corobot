# DDS 通信契约

`interfaces/dds/` 提供 `corobot_dds` 目标、`dds_config.hpp` 和 `dds_base.hpp`。
模块只依赖标准库、Fast DDS 3.6.2 和 Fast CDR 2.3.6，不依赖设备契约、Python、
MuJoCo 或 IDL 生成器。具体通信协议继承 `DdsBase`，Robot 或 Teleoperator
通过组合使用通信对象；通用设备配置没有 DDS 字段。

## 配置

构造保存配置快照并离线校验；`config()` 只返回 const 引用，调用方随后修改原对象
不会影响通信对象。配置非法抛出 `std::invalid_argument`，不创建参与者。

| 字段 | 默认值与约束 |
| --- | --- |
| `DdsConfig::domain_id` | `0`，项目支持 `0..232`，不是 DDS 标准通用上限 |
| `participant_name` | `corobot`，非空；不替代设备或业务会话身份 |
| `transport` | `DdsTransport::UdpV4`；另有 `SharedMemory`、`UdpV4AndSharedMemory` |
| `discovery_announcement_period` | `std::chrono::milliseconds{250}`，正值且可表示为 SDK 时长 |
| `endpoints` | 非空 `std::vector<DdsEndpointConfig>`，每项包含 `role`、`topic_name`、`qos` |
| `DdsEndpointConfig::role` | 本地逻辑键，非空且唯一，不进入线上消息 |
| `topic_name` | 非空；同名 Topic 只能复用相同注册类型 |
| `DdsEndpointQos::reliability` | `DdsReliability::Reliable`，另有 `BestEffort` |
| `durability` | `DdsDurability::Volatile`，另有 `TransientLocal` |
| `history_depth` | `std::int32_t{8}`，必须为正，固定 KEEP_LAST |
| `max_blocking_time` | `std::chrono::milliseconds{0}`，非负且可表示，仅应用于 Writer |

时长支持的最大毫秒值为 `INT32_MAX * 1000 + 999`；转换保留毫秒精度。
队列固定为单实例：最大样本数、每实例样本数及预分配数均等于深度，最大实例数为 1。
有键多实例队列不在本版契约内。协议在自己的构造边界继续验证 role 集合和协议 QoS。
配置不接受消息类型或端点方向，它们由协议代码指定。

三种传输都显式设置到参与者，关闭内建传输选择，因此优先于
`FASTDDS_BUILTIN_TRANSPORTS`。共享内存只承诺同机通信；组合模式实际包含 UDPv4
和 SHM。SDK 构建不支持指定模式时明确失败。data sharing 始终关闭，与 SHM 传输无关。

## 生命周期与协议扩展

`open()`、`close()`、`create_writer()`、`create_reader()`、`writer()` 和 `reader()`
均为虚方法并保留默认实现。不同传感器的通信子类可通过构造函数向 `DdsBase`
注入各自的 `DdsConfig`，按需重写这些方法；`create_endpoints()` 仍为纯虚方法。
复用默认 DDS 资源时，重写方法应调用相应的 `DdsBase::` 实现，例如在自定义
`open()` 中调用 `DdsBase::open()`，在自定义端点创建中调用基类创建方法完成登记。
仅重写端点方法不会改变已经创建的 Participant 传输配置。

`open()` 依次创建参与者、发布/订阅者及协议端点，全部绑定后才报告 `is_open()`。
无远端时也可以打开；重复打开不重建。派生类的 `create_endpoints()` 必须为每个配置
role 恰好创建一个端点。未知、重复或遗漏 role、同名 Topic 类型冲突和 SDK 创建失败
都会回滚资源并传播异常，调用方可在问题解除后显式再次打开。

`close()` 幂等且 noexcept；释放端点、发布/订阅者、Topic、参与者后，才释放保留的
TypeSupport。派生成员先析构也不会提前销毁已注册类型。SDK 意外清理失败会输出诊断
并终止进程，避免遗留实体访问已销毁的类型支持。关闭与析构不发送业务 STOP，
也不表示远端已停机。基类析构不调用派生虚函数。
默认 `open()` 失败时直接调用 `DdsBase::close()` 回滚基类资源，不分派到子类的
`close()`。派生类新增资源的异常回滚与析构清理由派生类负责；`is_open()` 仅反映
基类默认资源的状态，完全替换生命周期时不能用它表示自管资源的状态。

`writer(role)` 和 `reader(role)` 返回借用的 SDK 引用，只允许在已打开时访问；
关闭状态或 role/方向不匹配会抛出异常。不要跨 close/open 保存引用；关闭前须归还 loan。
同一实例的应用调用由调用方串行化；模块不增加应用线程、监听器、控制循环、
自动重连、重试或通用 send/request 接口。各实例独立拥有参与者，关闭一个不会关闭另一个。

下面的最小协议与独立测试中的 `Sender` 使用相同 API；`CounterType` 为协议自有
的 `TopicDataType`，测试中用手写 uint32 CDR 类型实现，不依赖仿真 IDL：

```cpp
#include "dds_base.hpp"

class Sender : public corobot::DdsBase {
public:
    // 仅保存部署参数，设备尚未进行业务握手。
    explicit Sender(const corobot::DdsConfig& config) : DdsBase(config) {}

protected:
    // 消息类型及发布方向由协议固定。
    void create_endpoints() override
    {
        create_writer("command", eprosima::fastdds::dds::TypeSupport(new CounterType()));
    }
};

struct Device {
    Sender link;
    bool ready = false;
};

corobot::DdsConfig config;
config.endpoints = {{"command", "my/device/command", {}}};
Device device{Sender(config)};
device.link.open();
// |device.link.is_open()| 为真；|device.ready| 仍须由设备协议握手确认。
```

需要收发的具体协议方法可在有效期内使用 `writer("command")` 或对应 Reader，
请求身份关联、业务截止时间和握手仍由该协议定义。设备组合通信对象并维护自己的
就绪状态；`DdsBase::is_open()` 不替代 `Robot::is_connected()`。

## 构建与验证

在已配置 C++ 工具链的终端中运行，替换下列安装前缀：

```powershell
cmake -S . -B build-dds -G Ninja -DCMAKE_BUILD_TYPE=Release -DCOROBOT_BUILD_DDS=ON -DCOROBOT_BUILD_SIMULATION=OFF '-DCMAKE_PREFIX_PATH=F:/code/Corobot/.tools/simulation-install;F:/code/Corobot/.tools/json-install'
cmake --build build-dds
$env:PATH = "$pwd/.tools/simulation-install/bin;" + $env:PATH
ctest --test-dir build-dds --output-on-failure
```

本机可在 CMake/CTest 命令前使用 `.tools/with-msvc.cmd`。单独启用 DDS 不查找 Python、
MuJoCo、Java 或 SWIG，不生成仿真类型。`COROBOT_BUILD_DDS` 默认 OFF；启用
`COROBOT_BUILD_SIMULATION` 自动包含 DDS，但不改写 DDS 开关缓存。两者均关闭时
基础 HAL 不查找 Fast DDS/Fast CDR。

三个 DDS CTest 组覆盖配置快照与非法输入、资源生命周期及失败恢复、三种传输的
纯通信收发与实际 QoS。每次发现和收样等待最多 5 秒，每组 CTest 最多 30 秒。
传输测试包含全部可靠性/持久性组合、自定义 Topic 和另一实例释放后的继续收发；
用冲突环境分别执行可验证显式配置优先级：

```powershell
$env:FASTDDS_BUILTIN_TRANSPORTS = 'SHM'
ctest --test-dir build-dds -R corobot.dds --output-on-failure
$env:FASTDDS_BUILTIN_TRANSPORTS = 'UDPv4'
ctest --test-dir build-dds -R corobot.dds.transport --output-on-failure
```
