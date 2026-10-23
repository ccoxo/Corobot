#include "mujoco_robot.hpp"
#include "SimulationPubSubTypes.hpp"
#include "dds_base.hpp"

#include <fastdds/dds/publisher/DataWriter.hpp>
#include <fastdds/dds/subscriber/DataReader.hpp>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <mutex>
#include <random>
#include <set>
#include <sstream>
#include <stdexcept>
#include <thread>

namespace corobot {
namespace {
namespace fd = eprosima::fastdds::dds;
using Clock = std::chrono::steady_clock;

// 为每次本地连接生成 128 位随机身份，隔离此前连接遗留的数据包。
std::string new_client_id()
{
    std::random_device random;
    std::ostringstream output;
    for (int index = 0; index < 4; ++index) {
        output << std::hex << std::setw(8) << std::setfill('0') << random();
    }
    return output.str();
}

// 检查远端完整状态的维度及有限性；拒绝局部或非法数据，不引入缓存兜底。
SimulationState state_from(const Reply& reply, std::size_t count)
{
    const auto finite = [](const auto& values) {
        return std::all_of(values.begin(), values.end(), [](double value) { return std::isfinite(value); });
    };
    if (reply.positions().size() != count || reply.velocities().size() != count ||
        !finite(reply.positions()) || !finite(reply.velocities()) ||
        !std::isfinite(reply.sim_time()) || reply.sim_time() < 0) {
        throw std::runtime_error("Invalid complete simulation state");
    }
    return {reply.positions(), reply.velocities(), reply.sim_time(), reply.state_seq(), reply.last_action()};
}

// 配置确认必须给出与当前位置相同的完整目标，不能以有效状态掩盖目标初始化失败。
void validate_configured(const Reply& reply, std::size_t count)
{
    const auto state = state_from(reply, count);
    if (reply.targets() != state.positions || state.last_action != 0) {
        throw std::runtime_error("CONFIGURE did not align targets with the current state");
    }
}

// 仿真只允许 request/reply 两个 role 及固定协议 QoS，避免两端静默不兼容。
void validate_simulation_dds(const DdsConfig& config)
{
    validate_dds_config(config);
    if (config.endpoints.size() != 2) throw std::invalid_argument("Simulation requires request/reply DDS roles");
    for (const auto& endpoint : config.endpoints) {
        const auto& qos = endpoint.qos;
        if ((endpoint.role != "request" && endpoint.role != "reply") ||
            qos.reliability != DdsReliability::Reliable || qos.durability != DdsDurability::Volatile ||
            qos.history_depth != 8 ||
            (endpoint.role == "request" && qos.max_blocking_time != std::chrono::milliseconds(0))) {
            throw std::invalid_argument("Incompatible simulation DDS role or QoS");
        }
    }
    if (config.endpoints[0].topic_name == config.endpoints[1].topic_name) {
        throw std::invalid_argument("Simulation request/reply topics must differ");
    }
}
}

DdsConfig default_mujoco_dds_config()
{
    DdsConfig config;
    config.domain_id = 77;
    config.participant_name = "corobot-mujoco-client";
    config.endpoints = {{"request", "corobot/simulation/request", {}},
                        {"reply", "corobot/simulation/reply", {}}};
    return config;
}

struct MujocoRobot::Impl : DdsBase {
    std::string robot_id;
    std::string client = new_client_id();
    std::string session;
    std::uint64_t request_id = 0;
    std::uint64_t last_action = 0;
    double timestep = 0;
    std::vector<ValueRange> model_ranges;
    std::chrono::milliseconds timeout;
    std::mutex pending;

    // 仅保存配置；DDS 实体由连接过程显式创建，构造失败不会泄漏资源。
    explicit Impl(const MujocoRobotConfig& config)
        : DdsBase(config.dds), robot_id(config.id), timeout(config.operation_timeout) {}

    // 仿真协议固定请求发布与回复订阅；类型的共享所有权交给基类保存。
    void create_endpoints() override
    {
        create_writer("request", fd::TypeSupport(new RequestPubSubType()));
        create_reader("reply", fd::TypeSupport(new ReplyPubSubType()));
    }

    // 串行关联一次请求；发现、写入和响应共享同一单调时钟预算，绝不自动重发。
    Reply call(Operation operation, const std::vector<double>& targets = {}, std::uint32_t steps = 0)
    {
        std::unique_lock<std::mutex> lock(pending, std::try_to_lock);
        if (!lock.owns_lock()) {
            throw std::runtime_error("Another simulation request is pending");
        }
        const auto deadline = Clock::now() + timeout;
        if (operation == Operation::OPEN) {
            while (Clock::now() < deadline) {
                fd::PublicationMatchedStatus out;
                fd::SubscriptionMatchedStatus in;
                writer("request").get_publication_matched_status(out);
                reader("reply").get_subscription_matched_status(in);
                if (out.current_count > 0 && in.current_count > 0) {
                    break;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        }
        if (Clock::now() >= deadline) {
            throw std::runtime_error("Simulation discovery timed out");
        }
        Request request;
        request.protocol_version(WIRE_VERSION);
        request.robot_id(robot_id);
        request.client_instance_id(client);
        request.session_id(session);
        request.request_id(++request_id);
        request.operation(operation);
        request.targets(targets);
        request.step_count(steps);
        request.after_action(operation == Operation::STEP ? last_action : 0);
        if (writer("request").write(&request) != fd::RETCODE_OK) {
            throw std::runtime_error("DDS send failed; execution outcome is uncertain");
        }
        while (Clock::now() < deadline) {
            Reply reply;
            fd::SampleInfo info;
            if (reader("reply").take_next_sample(&reply, &info) == fd::RETCODE_OK && info.valid_data) {
                if (reply.protocol_version() != WIRE_VERSION ||
                    std::string(reply.robot_id().c_str()) != robot_id ||
                    std::string(reply.client_instance_id().c_str()) != client ||
                    reply.request_id() != request_id || reply.operation() != operation ||
                    (operation != Operation::OPEN && std::string(reply.session_id().c_str()) != session)) {
                    continue;
                }
                if (!reply.success()) {
                    throw std::runtime_error("Simulation rejected request: " +
                                             std::string(reply.error_message().c_str()));
                }
                if (operation == Operation::OPEN) {
                    session = reply.session_id().c_str();
                    if (session.empty()) {
                        throw std::runtime_error("OPEN returned an empty session");
                    }
                }
                return reply;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        throw std::runtime_error("Simulation request timed out; execution outcome is uncertain");
    }
};

MujocoRobot::MujocoRobot(const MujocoRobotConfig& config)
    : Robot(config, "mujoco", true), simulation_config_(config)
{
    if (config.id.size() > 64 || config.channels.empty() || config.channels.size() > MAX_CHANNELS ||
        config.operation_timeout.count() <= 0) {
        throw std::invalid_argument("Invalid simulation configuration");
    }
    validate_simulation_dds(config.dds);
    std::set<std::string> names;
    for (const auto& channel : config.channels) {
        const auto limits = channel.limits;
        if (channel.name.empty() || channel.name.size() > 64 || !names.insert(channel.name).second ||
            (channel.unit != "rad" && channel.unit != "m") ||
            !std::isfinite(limits.min) || !std::isfinite(limits.max) || !std::isfinite(limits.max_delta) ||
            limits.min > limits.max || limits.max_delta < 0) {
            throw std::invalid_argument("Invalid simulation channel");
        }
    }
}

MujocoRobot::~MujocoRobot() noexcept { disconnect(); }

FeatureMap MujocoRobot::action_features() const
{
    FeatureMap features;
    for (const auto& channel : simulation_config_.channels) {
        features.emplace(channel.name + ".pos", FeatureSpec{ScalarType::Float64, {}, channel.unit});
    }
    return features;
}

FeatureMap MujocoRobot::observation_features() const
{
    auto features = action_features();
    for (const auto& channel : simulation_config_.channels) {
        features.emplace(channel.name + ".vel", FeatureSpec{ScalarType::Float64, {}, channel.unit + "/s"});
    }
    return features;
}

bool MujocoRobot::is_connected() const noexcept { return connected_; }

void MujocoRobot::connect(bool)
{
    if (connected_) {
        return;
    }
    disconnect();
    impl_ = std::make_unique<Impl>(simulation_config_);
    try {
        impl_->open();
        const auto reply = impl_->call(Operation::OPEN);
        if (reply.channels().size() != simulation_config_.channels.size() ||
            !std::isfinite(reply.timestep()) || reply.timestep() <= 0) {
            throw std::runtime_error("Invalid remote channel description");
        }
        for (std::size_t index = 0; index < reply.channels().size(); ++index) {
            const auto& remote = reply.channels()[index];
            const auto& local = simulation_config_.channels[index];
            if (std::string(remote.name().c_str()) != local.name ||
                std::string(remote.unit().c_str()) != local.unit ||
                !std::isfinite(remote.lower()) || !std::isfinite(remote.upper()) ||
                remote.lower() > remote.upper() ||
                std::max(remote.lower(), local.limits.min) > std::min(remote.upper(), local.limits.max)) {
                throw std::runtime_error("Remote channel schema or range mismatch");
            }
            impl_->model_ranges.push_back({remote.lower(), remote.upper()});
        }
        impl_->timestep = reply.timestep();
        const auto initial = impl_->call(Operation::CONFIGURE);
        validate_configured(initial, simulation_config_.channels.size());
        connected_ = true;
    } catch (...) {
        disconnect();
        throw;
    }
}

void MujocoRobot::configure()
{
    require_connected();
    try {
        validate_configured(impl_->call(Operation::CONFIGURE), simulation_config_.channels.size());
        impl_->last_action = 0;
    } catch (...) {
        connected_ = false;
        throw;
    }
}

RobotObservation MujocoRobot::get_observation()
{
    require_connected();
    try {
        const auto state = state_from(impl_->call(Operation::READ_STATE), simulation_config_.channels.size());
        RobotObservation result;
        for (std::size_t index = 0; index < simulation_config_.channels.size(); ++index) {
            const auto& name = simulation_config_.channels[index].name;
            result.emplace(name + ".pos", state.positions[index]);
            result.emplace(name + ".vel", state.velocities[index]);
        }
        return result;
    } catch (...) {
        connected_ = false;
        throw;
    }
}

RobotAction MujocoRobot::send_action(const RobotAction& action)
{
    require_connected();
    validate_action(action, action_features());
    try {
        const auto state = state_from(impl_->call(Operation::READ_STATE), simulation_config_.channels.size());
        std::vector<double> targets;
        for (std::size_t index = 0; index < simulation_config_.channels.size(); ++index) {
            const auto& channel = simulation_config_.channels[index];
            auto limits = channel.limits;
            limits.min = std::max(limits.min, impl_->model_ranges[index].min);
            limits.max = std::min(limits.max, impl_->model_ranges[index].max);
            targets.push_back(ensure_safe_goal_position(std::get<double>(action.at(channel.name + ".pos")),
                                                       state.positions[index], limits));
        }
        const auto reply = impl_->call(Operation::SET_TARGET, targets);
        if (reply.targets() != targets) {
            throw std::runtime_error("Remote target acknowledgement differs from submitted values");
        }
        state_from(reply, targets.size());
        if (reply.last_action() != reply.request_id()) {
            throw std::runtime_error("Remote target acknowledgement has the wrong action identity");
        }
        impl_->last_action = reply.request_id();
        RobotAction accepted;
        for (std::size_t index = 0; index < targets.size(); ++index) {
            accepted.emplace(simulation_config_.channels[index].name + ".pos", targets[index]);
        }
        return accepted;
    } catch (...) {
        connected_ = false;
        throw;
    }
}

void MujocoRobot::disconnect() noexcept
{
    connected_ = false;
    if (impl_ && impl_->is_open() && !impl_->session.empty()) {
        try {
            impl_->call(Operation::STOP);
        } catch (...) {
            // 断开契约要求继续释放本地资源；未确认的远端停止不能声称已完成。
        }
    }
    impl_.reset();
}

SimulationState MujocoRobot::step(std::uint32_t count)
{
    require_connected();
    if (count == 0 || count > MAX_STEPS) {
        throw std::invalid_argument("Step count must be between 1 and 1000");
    }
    try {
        const auto before = state_from(impl_->call(Operation::READ_STATE), simulation_config_.channels.size());
        const auto state = state_from(impl_->call(Operation::STEP, {}, count), simulation_config_.channels.size());
        const double expected = before.sim_time + count * impl_->timestep;
        if (state.last_action != impl_->last_action || state.state_seq != before.state_seq + 1 ||
            std::abs(state.sim_time - expected) > 1e-12 * std::max(1.0, expected)) {
            throw std::runtime_error("STEP returned an inconsistent physical state");
        }
        return state;
    } catch (...) {
        connected_ = false;
        throw;
    }
}

void MujocoRobot::reset()
{
    require_connected();
    try {
        const auto state = state_from(impl_->call(Operation::RESET), simulation_config_.channels.size());
        if (state.sim_time != 0 || state.state_seq != 0 || state.last_action != 0) {
            throw std::runtime_error("RESET did not return the initial state counters");
        }
        connected_ = false;
        impl_.reset();
    } catch (...) {
        connected_ = false;
        throw;
    }
}

RobotAction MujocoRobot::read_input()
{
    require_connected();
    try {
        const auto reply = impl_->call(Operation::READ_INPUT);
        if (reply.targets().size() != simulation_config_.channels.size()) {
            throw std::runtime_error("Incomplete operator input");
        }
        state_from(reply, simulation_config_.channels.size());
        RobotAction result;
        for (std::size_t index = 0; index < reply.targets().size(); ++index) {
            const double value = reply.targets()[index];
            const auto range = impl_->model_ranges[index];
            if (!std::isfinite(value) || value < range.min || value > range.max) {
                throw std::runtime_error("Invalid operator input");
            }
            result.emplace(simulation_config_.channels[index].name + ".pos", value);
        }
        return result;
    } catch (...) {
        connected_ = false;
        throw;
    }
}

double SimulationControlClient::timestep() const
{
    if (!robot_.connected_) {
        throw std::runtime_error("Simulation is disconnected");
    }
    return robot_.impl_->timestep;
}
}
