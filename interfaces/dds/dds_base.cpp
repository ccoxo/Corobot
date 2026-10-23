#include "dds_base.hpp"

#include <fastdds/dds/domain/DomainParticipant.hpp>
#include <fastdds/dds/domain/DomainParticipantFactory.hpp>
#include <fastdds/dds/publisher/Publisher.hpp>
#include <fastdds/dds/publisher/DataWriter.hpp>
#include <fastdds/dds/subscriber/Subscriber.hpp>
#include <fastdds/dds/subscriber/DataReader.hpp>

#include <algorithm>
#include <cstdio>
#include <exception>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>
#include <utility>

namespace corobot {
namespace {
namespace fd = eprosima::fastdds::dds;
namespace rtps = eprosima::fastdds::rtps;

// SDK 使用 int32 秒与纳秒表示时长，转换前拒绝溢出。
bool valid_duration(std::chrono::milliseconds value, bool positive)
{
    constexpr auto max_ms = static_cast<std::int64_t>(std::numeric_limits<std::int32_t>::max()) * 1000 + 999;
    return value.count() >= (positive ? 1 : 0) && value.count() <= max_ms;
}

// 已校验的毫秒时长可无损转换，例如 1250 ms 转为 1 s 和 250000000 ns。
eprosima::fastdds::dds::Duration_t duration(std::chrono::milliseconds value)
{
    return {static_cast<std::int32_t>(value.count() / 1000),
            static_cast<std::uint32_t>(value.count() % 1000) * 1000000U};
}

// 将有限配置应用于有界单实例队列；data sharing 与 SHM 传输分别控制。
template<class Qos>
void endpoint_qos(Qos& qos, const DdsEndpointQos& config)
{
    qos.reliability().kind = config.reliability == DdsReliability::Reliable ?
        fd::RELIABLE_RELIABILITY_QOS : fd::BEST_EFFORT_RELIABILITY_QOS;
    qos.durability().kind = config.durability == DdsDurability::Volatile ?
        fd::VOLATILE_DURABILITY_QOS : fd::TRANSIENT_LOCAL_DURABILITY_QOS;
    qos.history().kind = fd::KEEP_LAST_HISTORY_QOS;
    qos.history().depth = config.history_depth;
    qos.resource_limits().max_samples = config.history_depth;
    qos.resource_limits().max_instances = 1;
    qos.resource_limits().max_samples_per_instance = config.history_depth;
    qos.resource_limits().allocated_samples = config.history_depth;
    qos.data_sharing().off();
}
}

void validate_dds_config(const DdsConfig& config)
{
    if (config.domain_id > 232) throw std::invalid_argument("DDS domain must be between 0 and 232");
    if (config.participant_name.empty()) throw std::invalid_argument("DDS participant name must not be empty");
    if (config.transport != DdsTransport::UdpV4 && config.transport != DdsTransport::SharedMemory &&
        config.transport != DdsTransport::UdpV4AndSharedMemory) {
        throw std::invalid_argument("Invalid DDS transport");
    }
    if (!valid_duration(config.discovery_announcement_period, true)) {
        throw std::invalid_argument("Invalid DDS discovery announcement period");
    }
    if (config.endpoints.empty()) throw std::invalid_argument("DDS endpoints must not be empty");
    std::set<std::string> roles;
    for (const auto& endpoint : config.endpoints) {
        if (endpoint.role.empty() || !roles.insert(endpoint.role).second || endpoint.topic_name.empty()) {
            throw std::invalid_argument("DDS endpoint requires a unique role and nonempty topic");
        }
        const auto& qos = endpoint.qos;
        if ((qos.reliability != DdsReliability::Reliable && qos.reliability != DdsReliability::BestEffort) ||
            (qos.durability != DdsDurability::Volatile && qos.durability != DdsDurability::TransientLocal) ||
            qos.history_depth <= 0 || !valid_duration(qos.max_blocking_time, false)) {
            throw std::invalid_argument("Invalid DDS endpoint QoS: " + endpoint.role);
        }
    }
}

struct DdsBase::Impl {
    fd::DomainParticipant* participant = nullptr;
    fd::Publisher* publisher = nullptr;
    fd::Subscriber* subscriber = nullptr;
    std::map<std::string, fd::TypeSupport> types;
    std::map<std::string, fd::Topic*> topics;
    std::map<std::string, fd::DataWriter*> writers;
    std::map<std::string, fd::DataReader*> readers;
    bool creating = false;
    bool opened = false;

    // 仅在受控的端点创建阶段绑定一次 role，例如第二次绑定 request 必须失败。
    const DdsEndpointConfig& binding(const DdsConfig& config, const std::string& role) const
    {
        if (!creating) throw std::logic_error("DDS endpoints can only be created during open");
        if (writers.count(role) || readers.count(role)) throw std::logic_error("DDS role already bound: " + role);
        const auto found = std::find_if(config.endpoints.begin(), config.endpoints.end(),
            [&](const auto& value) { return value.role == role; });
        if (found == config.endpoints.end()) throw std::invalid_argument("Unknown DDS role: " + role);
        return *found;
    }

    // 持有已注册类型，允许同名同类型 Topic 复用，拒绝同名异类型。
    fd::Topic* topic(const std::string& name, fd::TypeSupport type)
    {
        if (!type) throw std::invalid_argument("DDS type support must not be empty");
        const std::string type_name = type.get_type_name();
        const auto existing = topics.find(name);
        if (existing != topics.end()) {
            if (existing->second->get_type_name() != type_name) {
                throw std::invalid_argument("Conflicting DDS topic type: " + name);
            }
            return existing->second;
        }
        const auto registered = types.emplace(type_name, type);
        if (registered.second && type.register_type(participant) != fd::RETCODE_OK) {
            throw std::runtime_error("Cannot register DDS type: " + type_name);
        }
        auto* result = participant->create_topic(name, type_name, fd::TOPIC_QOS_DEFAULT);
        if (!result) throw std::runtime_error("Cannot create DDS topic: " + name);
        topics.emplace(name, result);
        return result;
    }
};

DdsBase::DdsBase(const DdsConfig& config) : config_(config), impl_(std::make_unique<Impl>())
{
    validate_dds_config(config_);
}

DdsBase::~DdsBase() noexcept { DdsBase::close(); }

void DdsBase::open()
{
    if (impl_->opened) return;
    if (impl_->creating) throw std::logic_error("Recursive DDS open");
    try {
        fd::DomainParticipantQos qos;
        const auto transport = config_.transport == DdsTransport::UdpV4 ? rtps::BuiltinTransports::UDPv4 :
            config_.transport == DdsTransport::SharedMemory ? rtps::BuiltinTransports::SHM :
            rtps::BuiltinTransports::DEFAULT;
        // 显式创建 user transports 并关闭 builtin，避免环境变量覆盖部署配置。
        qos.setup_transports(transport);
        const std::size_t expected = config_.transport == DdsTransport::UdpV4AndSharedMemory ? 2U : 1U;
        if (qos.transport().use_builtin_transports || qos.transport().user_transports.size() != expected) {
            throw std::runtime_error("DDS transport is not supported by this SDK build");
        }
        qos.name(config_.participant_name);
        qos.wire_protocol().builtin.discovery_config.leaseDuration_announcementperiod =
            duration(config_.discovery_announcement_period);
        impl_->participant = fd::DomainParticipantFactory::get_instance()->create_participant(config_.domain_id, qos);
        if (!impl_->participant) throw std::runtime_error("Cannot create DDS participant");
        impl_->publisher = impl_->participant->create_publisher(fd::PUBLISHER_QOS_DEFAULT);
        impl_->subscriber = impl_->participant->create_subscriber(fd::SUBSCRIBER_QOS_DEFAULT);
        if (!impl_->publisher || !impl_->subscriber) throw std::runtime_error("Cannot create DDS publisher/subscriber");
        impl_->creating = true;
        create_endpoints();
        if (impl_->writers.size() + impl_->readers.size() != config_.endpoints.size()) {
            throw std::logic_error("Not all DDS roles were bound");
        }
        impl_->creating = false;
        impl_->opened = true;
    } catch (...) {
        // 回滚基类资源不依赖派生类的关闭策略，避免重写后遗漏部分初始化的实体。
        DdsBase::close();
        throw;
    }
}

void DdsBase::close() noexcept
{
    impl_->opened = false;
    impl_->creating = false;
    if (impl_->participant) {
        // SDK 按依赖顺序删除端点、发布/订阅者和 Topic；类型持有到参与者释放之后。
        const auto contained = impl_->participant->delete_contained_entities();
        const auto participant = fd::DomainParticipantFactory::get_instance()->delete_participant(impl_->participant);
        if (contained != fd::RETCODE_OK || participant != fd::RETCODE_OK) {
            std::fputs("DDS local cleanup failed; remote stop is not confirmed\n", stderr);
            // 无法确认实体释放时不能销毁其类型支持，也不能继续使用损坏的所有权状态。
            std::terminate();
        }
    }
    impl_->participant = nullptr;
    impl_->publisher = nullptr;
    impl_->subscriber = nullptr;
    impl_->writers.clear();
    impl_->readers.clear();
    impl_->topics.clear();
    impl_->types.clear();
}

bool DdsBase::is_open() const noexcept { return impl_->opened; }
const DdsConfig& DdsBase::config() const noexcept { return config_; }

void DdsBase::create_writer(const std::string& role, fd::TypeSupport type)
{
    const auto& endpoint = impl_->binding(config_, role);
    auto* topic = impl_->topic(endpoint.topic_name, std::move(type));
    fd::DataWriterQos qos;
    endpoint_qos(qos, endpoint.qos);
    qos.reliability().max_blocking_time = duration(endpoint.qos.max_blocking_time);
    auto* result = impl_->publisher->create_datawriter(topic, qos);
    if (!result) throw std::runtime_error("Cannot create DDS writer: " + role);
    impl_->writers.emplace(role, result);
}

void DdsBase::create_reader(const std::string& role, fd::TypeSupport type)
{
    const auto& endpoint = impl_->binding(config_, role);
    auto* topic = impl_->topic(endpoint.topic_name, std::move(type));
    fd::DataReaderQos qos;
    endpoint_qos(qos, endpoint.qos);
    auto* result = impl_->subscriber->create_datareader(topic, qos);
    if (!result) throw std::runtime_error("Cannot create DDS reader: " + role);
    impl_->readers.emplace(role, result);
}

fd::DataWriter& DdsBase::writer(const std::string& role) const
{
    if (!is_open()) throw std::logic_error("DDS is closed");
    const auto found = impl_->writers.find(role);
    if (found == impl_->writers.end()) throw std::invalid_argument("Unknown DDS writer role: " + role);
    return *found->second;
}

fd::DataReader& DdsBase::reader(const std::string& role) const
{
    if (!is_open()) throw std::logic_error("DDS is closed");
    const auto found = impl_->readers.find(role);
    if (found == impl_->readers.end()) throw std::invalid_argument("Unknown DDS reader role: " + role);
    return *found->second;
}
}
