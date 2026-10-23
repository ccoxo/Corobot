#include "dds_base.hpp"
#include <fastdds/dds/domain/DomainParticipant.hpp>
#include <fastdds/dds/domain/DomainParticipantFactory.hpp>
#include <fastdds/dds/publisher/Publisher.hpp>
#include <fastdds/dds/publisher/DataWriter.hpp>
#include <fastdds/dds/subscriber/DataReader.hpp>
#include <fastdds/rtps/transport/UDPv4TransportDescriptor.hpp>
#include <fastdds/rtps/transport/shared_mem/SharedMemTransportDescriptor.hpp>

#include <iostream>
#include <limits>
#include <stdexcept>
#include <thread>
#include <type_traits>

namespace {
using namespace corobot;
namespace fd = eprosima::fastdds::dds;
namespace rtps = eprosima::fastdds::rtps;
using namespace std::chrono_literals;

// 保持 Release 中的验证有效。
void check(bool value, const char* message)
{
    if (!value) throw std::runtime_error(message);
}

// 验证操作抛出指定异常，例如非法 Domain 抛出 invalid_argument。
template<class Error, class Function>
void rejects(Function function)
{
    try { function(); } catch (const Error&) { return; }
    throw std::runtime_error("Expected exception was not raised");
}

// 在单调时钟期限内等待可观测条件，避免把固定延时当作通信成功。
template<class Predicate>
void until(Predicate predicate)
{
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (!predicate()) {
        check(std::chrono::steady_clock::now() < deadline, "DDS condition timed out");
        std::this_thread::sleep_for(1ms);
    }
}

// 使用独立的 uint32 CDR 测试类型，不依赖 IDL 生成器或仿真消息。
class CounterType final : public fd::TopicDataType {
public:
    // 分配固定 8 字节的无键消息；类型名可覆盖以测试冲突。
    explicit CounterType(const std::string& name = "CorobotCounter")
    {
        set_name(name);
        max_serialized_type_size = 8;
    }
    // 写入 CDR 小端封装及一个 uint32 值。
    bool serialize(const void* const data, rtps::SerializedPayload_t& payload, fd::DataRepresentationId_t) override
    {
        if (payload.max_size < 8) return false;
        payload.data[0] = 0;
        payload.data[1] = 1;
        payload.data[2] = payload.data[3] = 0;
        const auto value = *static_cast<const std::uint32_t*>(data);
        for (unsigned int index = 0; index < 4; ++index) {
            payload.data[index + 4] = static_cast<unsigned char>(value >> (index * 8));
        }
        payload.encapsulation = CDR_LE;
        payload.length = 8;
        return true;
    }
    // 拒绝不完整或非预期封装的消息，输出完整计数器值。
    bool deserialize(rtps::SerializedPayload_t& payload, void* data) override
    {
        if (payload.length != 8 || payload.data[0] != 0 || payload.data[1] != 1) return false;
        std::uint32_t value = 0;
        for (unsigned int index = 0; index < 4; ++index) {
            value |= static_cast<std::uint32_t>(payload.data[index + 4]) << (index * 8);
        }
        *static_cast<std::uint32_t*>(data) = value;
        return true;
    }
    // 返回包含 CDR 封装的固定字节数。
    std::uint32_t calculate_serialized_size(const void* const, fd::DataRepresentationId_t) override { return 8; }
    // 创建 SDK 拥有的样本。
    void* create_data() override { return new std::uint32_t(0); }
    // 释放 SDK 创建的样本。
    void delete_data(void* data) override { delete static_cast<std::uint32_t*>(data); }
    // 无键类型不计算实例键。
    bool compute_key(rtps::SerializedPayload_t&, rtps::InstanceHandle_t&, bool) override { return false; }
    // 无键类型不计算实例键。
    bool compute_key(const void* const, rtps::InstanceHandle_t&, bool) override { return false; }
};

// 提供一对可重用的纯通信协议，Device 等设备对象可直接组合它们。
class Sender : public DdsBase {
public:
    // 仅保存配置和类型支持，不创建资源。
    explicit Sender(const DdsConfig& config) : DdsBase(config) {}
    using DdsBase::writer;
    fd::TypeSupport type{new CounterType()};
protected:
    // 协议固定 command 为 Writer。
    void create_endpoints() override { create_writer("command", type); }
};

class Receiver : public DdsBase {
public:
    // 仅保存配置，类型支持可由基类独立持有。
    explicit Receiver(const DdsConfig& config) : DdsBase(config) {}
    using DdsBase::reader;
protected:
    // 协议固定 command 为 Reader。
    void create_endpoints() override { create_reader("command", fd::TypeSupport(new CounterType())); }
};

// 构造非 Robot 协议的部署参数，两个实例使用相同 Topic。
DdsConfig configuration()
{
    DdsConfig config;
    config.domain_id = 93;
    config.participant_name = "dds-test";
    config.endpoints = {{"command", "corobot/test/custom-counter", {}}};
    return config;
}

// 覆盖非法枚举、边界时长、role 和快照，保证构造阶段离线拒绝。
void configuration_tests()
{
    static_assert(std::has_virtual_destructor_v<DdsBase>);
    static_assert(!std::is_copy_constructible_v<Sender> && !std::is_move_constructible_v<Sender>);
    static_assert(noexcept(std::declval<Sender&>().close()));
    DdsConfig defaults;
    const DdsEndpointQos qos;
    check(defaults.domain_id == 0 && defaults.participant_name == "corobot" &&
          defaults.transport == DdsTransport::UdpV4 && defaults.discovery_announcement_period == 250ms &&
          qos.history_depth == 8 && qos.max_blocking_time == 0ms &&
          qos.reliability == DdsReliability::Reliable && qos.durability == DdsDurability::Volatile,
          "Generic defaults changed");
    rejects<std::invalid_argument>([&] { Sender value(defaults); });
    auto config = configuration();
    Sender snapshot(config);
    config.domain_id = 4;
    config.endpoints[0].topic_name = "mutated";
    check(snapshot.config().domain_id == 93 && snapshot.config().endpoints[0].topic_name != "mutated" &&
          !snapshot.is_open(), "Configuration was not snapshotted offline");
    const auto invalid = [](auto change) {
        auto value = configuration();
        change(value);
        rejects<std::invalid_argument>([&] { Sender sender(value); });
    };
    invalid([](auto& c) { c.domain_id = 233; });
    invalid([](auto& c) { c.domain_id = std::numeric_limits<unsigned int>::max(); });
    invalid([](auto& c) { c.participant_name.clear(); });
    invalid([](auto& c) { c.transport = static_cast<DdsTransport>(-1); });
    invalid([](auto& c) { c.discovery_announcement_period = 0ms; });
    invalid([](auto& c) { c.discovery_announcement_period = -1ms; });
    invalid([](auto& c) { c.discovery_announcement_period = std::chrono::milliseconds::max(); });
    invalid([](auto& c) { c.endpoints.clear(); });
    invalid([](auto& c) { c.endpoints.push_back(c.endpoints[0]); });
    invalid([](auto& c) { c.endpoints[0].role.clear(); });
    invalid([](auto& c) { c.endpoints[0].topic_name.clear(); });
    invalid([](auto& c) { c.endpoints[0].qos.reliability = static_cast<DdsReliability>(-1); });
    invalid([](auto& c) { c.endpoints[0].qos.durability = static_cast<DdsDurability>(-1); });
    invalid([](auto& c) { c.endpoints[0].qos.history_depth = 0; });
    invalid([](auto& c) { c.endpoints[0].qos.history_depth = -1; });
    invalid([](auto& c) { c.endpoints[0].qos.max_blocking_time = -1ms; });
    invalid([](auto& c) { c.endpoints[0].qos.max_blocking_time = std::chrono::milliseconds::max(); });
    config = configuration();
    config.domain_id = 232;
    validate_dds_config(config);
}

// 注入端点绑定错误，验证部分初始化的回滚和显式恢复。
class Bindings : public DdsBase {
public:
    enum class Mode { Normal, PartialFailure, Duplicate, Missing, Conflict, Unknown };
    Mode mode = Mode::Normal;
    // 使用同名 Topic 验证复用，协议仍将类型及方向绑定在代码内。
    explicit Bindings(const DdsConfig& config) : DdsBase(config) {}
    using DdsBase::writer;
    using DdsBase::reader;
protected:
    // 在第一个端点创建后注入故障，例如 Conflict 使用另一注册类型。
    void create_endpoints() override
    {
        fd::TypeSupport type(new CounterType());
        create_writer("command", type);
        if (mode == Mode::PartialFailure) throw std::runtime_error("Injected after writer creation");
        if (mode == Mode::Missing) return;
        if (mode == Mode::Duplicate) create_reader("command", type);
        if (mode == Mode::Unknown) create_reader("unknown", type);
        create_reader("state", mode == Mode::Conflict ? fd::TypeSupport(new CounterType("OtherCounter")) : type);
    }
};

// 模拟注入不同部署配置的传感器，观察六个扩展方法的动态分派。
class SensorBindings final : public Bindings {
public:
    // 保存传感器专属配置，复用端点绑定及故障注入逻辑。
    explicit SensorBindings(const DdsConfig& config) : Bindings(config) {}
    int opens = 0;
    int closes = 0;
    int writers_created = 0;
    int readers_created = 0;
    mutable int writers_accessed = 0;
    mutable int readers_accessed = 0;
    bool skip_base_close = false;

    // 复用基类打开流程，记录经基类引用发起的调用。
    void open() override { ++opens; DdsBase::open(); }
    // 可故意省略基类清理，以验证失败回滚及析构不依赖此重写。
    void close() noexcept override
    {
        ++closes;
        if (!skip_base_close) DdsBase::close();
    }
    // 记录端点访问，同时保留基类的状态与角色检查。
    fd::DataWriter& writer(const std::string& role) const override
    {
        ++writers_accessed;
        return DdsBase::writer(role);
    }
    // 记录端点访问，同时保留基类的状态与角色检查。
    fd::DataReader& reader(const std::string& role) const override
    {
        ++readers_accessed;
        return DdsBase::reader(role);
    }
protected:
    // 复用基类注册，确保端点进入统一资源生命周期。
    void create_writer(const std::string& role, fd::TypeSupport type) override
    {
        ++writers_created;
        DdsBase::create_writer(role, type);
    }
    // 复用基类注册，确保端点进入统一资源生命周期。
    void create_reader(const std::string& role, fd::TypeSupport type) override
    {
        ++readers_created;
        DdsBase::create_reader(role, type);
    }
};

// 验证配置注入与虚调用，并确认重写关闭不会破坏基类的失败及析构清理。
void customization_tests()
{
    auto config = configuration();
    config.endpoints.push_back({"state", config.endpoints[0].topic_name, {}});
    for (const auto transport : {DdsTransport::UdpV4, DdsTransport::SharedMemory}) {
        config.transport = transport;
        config.participant_name = transport == DdsTransport::UdpV4 ? "udp-sensor" : "shm-sensor";
        {
            SensorBindings sensor(config);
            DdsBase& lifecycle = sensor;
            Bindings& endpoints = sensor;
            lifecycle.open();
            const auto& participant = endpoints.writer("command").get_publisher()->get_participant()->get_qos();
            check(participant.name() == config.participant_name, "Sensor configuration was not injected");
            const auto& transports = participant.transport().user_transports;
            check(transports.size() == 1, "Unexpected sensor transport count");
            check(transport == DdsTransport::UdpV4 ?
                  bool(std::dynamic_pointer_cast<rtps::UDPv4TransportDescriptor>(transports.front())) :
                  bool(std::dynamic_pointer_cast<rtps::SharedMemTransportDescriptor>(transports.front())),
                  "Sensor transport configuration was not applied");
            endpoints.reader("state");
            check(sensor.opens == 1 && sensor.writers_created == 1 && sensor.readers_created == 1 &&
                  sensor.writers_accessed == 1 && sensor.readers_accessed == 1,
                  "DDS methods did not dispatch to sensor overrides");
            lifecycle.close();
            check(sensor.closes == 1 && !lifecycle.is_open(), "Close did not dispatch to sensor override");

            sensor.skip_base_close = true;
            sensor.mode = Bindings::Mode::PartialFailure;
            rejects<std::runtime_error>([&] { lifecycle.open(); });
            check(!lifecycle.is_open() && sensor.closes == 1 &&
                  fd::DomainParticipantFactory::get_instance()->lookup_participant(config.domain_id) == nullptr,
                  "Base rollback depended on the overridden close");
            sensor.mode = Bindings::Mode::Normal;
            lifecycle.open();
            check(lifecycle.is_open(), "Sensor could not reopen after rollback");
        }
        check(fd::DomainParticipantFactory::get_instance()->lookup_participant(config.domain_id) == nullptr,
              "Base destruction depended on the overridden close");
    }
}

// 观察派生成员先销毁后类型仍存活，基类析构结束后所有权释放。
class Lifetime final : public Sender {
public:
    // 绑定外部观察结果；外部对象须比本测试对象长寿。
    Lifetime(const DdsConfig& config, bool& retained) : Sender(config), retained_(retained) {}
    // 主动释放派生持有的支持，检查基类仍持有共享所有权。
    ~Lifetime() override
    {
        std::weak_ptr<fd::TopicDataType> observed = type;
        type.reset();
        retained_ = !observed.expired();
    }
private:
    bool& retained_;
};

// 检查对象隔离、无远端打开、幂等操作和各阶段失败清理。
void lifecycle_tests()
{
    customization_tests();
    auto config = configuration();
    struct Device {
        Sender link;
        bool ready = false;
    };
    {
        Device device{Sender(config)};
        device.link.open();
        check(device.link.is_open() && !device.ready, "Local open implied device readiness");
    }
    config.endpoints.push_back({"state", config.endpoints[0].topic_name, {}});
    Bindings bindings(config);
    rejects<std::logic_error>([&] { bindings.writer("command"); });
    for (const auto mode : {Bindings::Mode::PartialFailure, Bindings::Mode::Duplicate,
                           Bindings::Mode::Missing, Bindings::Mode::Conflict, Bindings::Mode::Unknown}) {
        bindings.mode = mode;
        rejects<std::exception>([&] { bindings.open(); });
        check(!bindings.is_open(), "Failed open retained open state");
        rejects<std::logic_error>([&] { bindings.reader("state"); });
        bindings.close();
        bindings.mode = Bindings::Mode::Normal;
        bindings.open();
        auto* writer = &bindings.writer("command");
        check(writer->get_topic() == bindings.reader("state").get_topicdescription(), "Topic was not reused");
        bindings.open();
        check(writer == &bindings.writer("command"), "Repeated open recreated endpoints");
        rejects<std::invalid_argument>([&] { bindings.writer("state"); });
        rejects<std::invalid_argument>([&] { bindings.reader("command"); });
        bindings.close();
        bindings.close();
    }
    bool retained = false;
    std::weak_ptr<fd::TopicDataType> released;
    {
        Lifetime sender(configuration(), retained);
        released = sender.type;
        sender.open();
    }
    check(retained && released.expired(), "Type support lifetime did not span base cleanup");
    check(fd::DomainParticipantFactory::get_instance()->lookup_participant(config.domain_id) == nullptr,
          "Participant leaked after failure or destruction");
}

// 检查实际 Participant 和端点 QoS，而非只检查输入配置快照。
void effective_qos(Sender& sender, Receiver& receiver)
{
    const auto& config = sender.config();
    const auto& participant = sender.writer("command").get_publisher()->get_participant()->get_qos();
    check(participant.name() == config.participant_name, "Participant name was not applied");
    const auto period = participant.wire_protocol().builtin.discovery_config.leaseDuration_announcementperiod;
    check(period == fd::Duration_t(0, 125000000), "Discovery period was not applied");
    const auto& transport = participant.transport();
    check(!transport.use_builtin_transports, "Builtin transports could override explicit config");
    int udp = 0, shm = 0;
    for (const auto& descriptor : transport.user_transports) {
        if (std::dynamic_pointer_cast<rtps::UDPv4TransportDescriptor>(descriptor)) ++udp;
        if (std::dynamic_pointer_cast<rtps::SharedMemTransportDescriptor>(descriptor)) ++shm;
    }
    check(udp == (config.transport != DdsTransport::SharedMemory ? 1 : 0) &&
          shm == (config.transport != DdsTransport::UdpV4 ? 1 : 0), "Effective transports mismatch");
    const auto expected = config.endpoints[0].qos;
    const auto& out = sender.writer("command").get_qos();
    const auto& in = receiver.reader("command").get_qos();
    const auto check_qos = [&](const auto& qos) {
        check(qos.history().kind == fd::KEEP_LAST_HISTORY_QOS && qos.history().depth == expected.history_depth &&
              qos.resource_limits().max_samples == expected.history_depth &&
              qos.resource_limits().max_samples_per_instance == expected.history_depth &&
              qos.resource_limits().max_instances == 1 && qos.resource_limits().allocated_samples == expected.history_depth &&
              qos.reliability().kind == (expected.reliability == DdsReliability::Reliable ?
                  fd::RELIABLE_RELIABILITY_QOS : fd::BEST_EFFORT_RELIABILITY_QOS) &&
              qos.durability().kind == (expected.durability == DdsDurability::Volatile ?
                  fd::VOLATILE_DURABILITY_QOS : fd::TRANSIENT_LOCAL_DURABILITY_QOS) &&
              qos.data_sharing().kind() == fd::OFF, "Effective endpoint QoS mismatch");
    };
    check_qos(out);
    check_qos(in);
    check(out.reliability().max_blocking_time == fd::Duration_t(0, 17000000), "Writer budget mismatch");
    check(in.reliability().max_blocking_time != out.reliability().max_blocking_time, "Reader used Writer budget");
}

// 验证三种传输及全部有限 QoS 组合，并在一个实例关闭后继续收发。
void transport_tests()
{
    for (const auto transport : {DdsTransport::UdpV4, DdsTransport::SharedMemory, DdsTransport::UdpV4AndSharedMemory}) {
        for (const auto reliability : {DdsReliability::Reliable, DdsReliability::BestEffort}) {
            for (const auto durability : {DdsDurability::Volatile, DdsDurability::TransientLocal}) {
                std::cout << "transport=" << static_cast<int>(transport) << " reliability=" << static_cast<int>(reliability)
                          << " durability=" << static_cast<int>(durability) << std::endl;
                auto config = configuration();
                config.transport = transport;
                config.discovery_announcement_period = 125ms;
                config.endpoints[0].qos = {reliability, durability, 5, 17ms};
                Sender sender(config);
                Receiver receiver(config);
                sender.open();
                receiver.open();
                effective_qos(sender, receiver);
                const auto exchange = [&](std::uint32_t value) {
                    std::cout << "exchange=" << value << std::endl;
                    until([&] {
                        fd::PublicationMatchedStatus status;
                        fd::SubscriptionMatchedStatus incoming;
                        sender.writer("command").get_publication_matched_status(status);
                        receiver.reader("command").get_subscription_matched_status(incoming);
                        return status.current_count > 0 && incoming.current_count > 0;
                    });
                    check(sender.writer("command").write(&value) == fd::RETCODE_OK, "Counter write failed");
                    until([&] {
                        std::uint32_t result = 0;
                        fd::SampleInfo info;
                        return receiver.reader("command").take_next_sample(&result, &info) == fd::RETCODE_OK &&
                            info.valid_data && result == value;
                    });
                };
                exchange(41);
                { Sender independent(config); independent.open(); independent.close(); }
                exchange(42);
                receiver.close();
                receiver.open();
                exchange(43);
            }
        }
    }
}
}

/// 运行独立 DDS 配置、生命周期或有界通信测试，不加载设备模块。
int main(int argc, char** argv)
{
    try {
        const std::string suite = argc > 1 ? argv[1] : "config";
        if (suite == "config") configuration_tests();
        else if (suite == "lifecycle") lifecycle_tests();
        else if (suite == "transport") transport_tests();
        else throw std::invalid_argument("Unknown test suite");
        std::cout << "PASS " << suite << '\n';
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
