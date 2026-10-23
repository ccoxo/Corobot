#include "teleoperation.hpp"
#include "trajectory_teleoperator.hpp"
#include <algorithm>
#include <chrono>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <thread>

using namespace corobot;
using namespace corobot::examples;

// 保留 Release 构建中的测试断言，失败时直接报告契约。
void check(bool value, const char* message)
{
    if (!value) {
        throw std::runtime_error(message);
    }
}

// 验证指定异常类型；例如 rejects<invalid_argument>(非法映射) 必须捕获该异常。
template<class Error, class Function>
void rejects(Function function)
{
    try {
        function();
    } catch (const Error&) {
        return;
    }
    throw std::runtime_error("Expected exception was not raised");
}

struct Events {
    std::vector<std::string> values;
    std::string failure;
    // 记录阶段并在指定位置失败，供顺序及清理验证使用。
    void record(const std::string& value)
    {
        values.push_back(value);
        if (failure == value) {
            throw std::runtime_error(value);
        }
    }
};

class Leader final : public Teleoperator {
public:
    /// 绑定共享事件记录器。
    Leader(const TeleoperatorConfig& config, Events& events) : Teleoperator(config, "test"), events_(events) {}
    /// 返回单通道输入。
    FeatureMap action_features() const override { return {{"x", {ScalarType::Float64, {}, "rad"}}}; }
    /// 返回空反馈描述。
    FeatureMap feedback_features() const override { return {}; }
    /// 返回当前测试连接状态。
    bool is_connected() const noexcept override { return connected_; }
    /// 记录连接，支持失败注入。
    void connect(bool = true) override { events_.record("connectL"); connected_ = true; }
    /// 记录断开并复位状态。
    void disconnect() noexcept override { events_.values.push_back("disconnectL"); connected_ = false; }
    /// 保持测试配置不变。
    void configure() override {}
    /// 记录采样并返回完整动作。
    TeleoperatorAction get_action() override { events_.record("sample"); return {{"x", 1.5}}; }
    /// 测试不使用反馈。
    void send_feedback(const TeleoperatorFeedback&) override {}
private:
    Events& events_;
    bool connected_ = false;
};

class Follower final : public Robot {
public:
    /// 绑定共享事件记录器。
    Follower(const RobotConfig& config, Events& events) : Robot(config, "test"), events_(events) {}
    /// 返回单通道观测。
    FeatureMap observation_features() const override { return action_features(); }
    /// 返回单通道动作。
    FeatureMap action_features() const override { return {{"x", {ScalarType::Float64, {}, "rad"}}}; }
    /// 返回当前测试连接状态。
    bool is_connected() const noexcept override { return connected_; }
    /// 记录连接，支持失败注入。
    void connect(bool = true) override { events_.record("connectF"); connected_ = true; }
    /// 记录断开并复位状态。
    void disconnect() noexcept override { events_.values.push_back("disconnectF"); connected_ = false; }
    /// 保持测试配置不变。
    void configure() override {}
    /// 记录采样并返回完整观测。
    RobotObservation get_observation() override { events_.record("observe"); return {{"x", 1.0}}; }
    /// 模拟限幅，使确认目标与请求目标、实测位置不同。
    RobotAction send_action(const RobotAction&) override { events_.record("send"); return {{"x", 1.1}}; }
private:
    Events& events_;
    bool connected_ = false;
};

class Mapper final : public Control {
public:
    /// 绑定共享事件记录器。
    explicit Mapper(Events& events) : events_(events) {}
    /// 记录映射，支持失败注入。
    RobotAction process(const TeleoperatorAction& action_in) override { events_.record("process"); return action_in; }
private:
    Events& events_;
};

// 验证每个运行阶段失败后不继续调度，且按逆序清理已建立的连接。
void session_tests()
{
    const std::vector<std::string> stages{"sample", "process", "send", "advance", "observe"};
    for (std::size_t failure = 0; failure <= stages.size(); ++failure) {
        Events events;
        TeleoperatorConfig leader_config;
        leader_config.id = "leader";
        RobotConfig follower_config;
        follower_config.id = "follower";
        Leader leader(leader_config, events);
        Follower follower(follower_config, events);
        Mapper mapper(events);
        TeleoperationSession session(leader, follower, mapper, [&] { events.record("advance"); });
        session.start();
        events.values.clear();
        if (failure < stages.size()) {
            events.failure = stages[failure];
            rejects<std::runtime_error>([&] { session.cycle(); });
            rejects<std::runtime_error>([&] { session.cycle(); });
        } else {
            const auto result = session.cycle();
            check(std::get<double>(result.requested.at("x")) == 1.5, "Requested target was replaced");
            check(std::get<double>(result.accepted.at("x")) == 1.1, "Accepted target was replaced");
            check(std::get<double>(result.observation.at("x")) == 1.0, "Observation was not returned");
            session.stop();
        }
        std::vector<std::string> expected(stages.begin(), stages.begin() +
            static_cast<std::ptrdiff_t>(std::min(failure + 1, stages.size())));
        expected.insert(expected.end(), {"disconnectF", "disconnectL"});
        check(events.values == expected, "Cycle ordering or cleanup failed");
        check(!leader.is_connected() && !follower.is_connected(), "Connections leaked");
    }
    Events events;
    TeleoperatorConfig leader_config;
    leader_config.id = "leader";
    RobotConfig follower_config;
    follower_config.id = "follower";
    Leader leader(leader_config, events);
    Follower follower(follower_config, events);
    Mapper mapper(events);
    TeleoperationSession session(leader, follower, mapper, [] {});
    events.failure = "connectF";
    rejects<std::runtime_error>([&] { session.start(); });
    check(events.values == std::vector<std::string>{"connectL", "connectF", "disconnectF", "disconnectL"},
          "Failed startup leaked the leader");
    rejects<std::invalid_argument>([&] { TeleoperationSession invalid(leader, follower, mapper, {}); });
    events.values.clear();
    events.failure = "connectL";
    rejects<std::runtime_error>([&] { session.start(); });
    check(events.values == std::vector<std::string>{"connectL", "disconnectL"},
          "Failed leader startup was not cleaned up");
    events.failure.clear();
    for (bool borrow_leader : {false, true}) {
        for (bool borrow_follower : {false, true}) {
            if (borrow_leader) leader.connect();
            if (borrow_follower) follower.connect();
            session.start();
            events.values.clear();
            session.start();
            check(events.values.empty(), "Repeated start reopened devices");
            session.stop();
            const auto stopped = events.values;
            session.stop();
            rejects<std::runtime_error>([&] { session.cycle(); });
            check(events.values == stopped, "Stopped session accessed devices");
            check(leader.is_connected() == borrow_leader && follower.is_connected() == borrow_follower,
                  "Session changed borrowed connection ownership");
            leader.disconnect();
            follower.disconnect();
        }
    }
}

// 验证轨迹采样按索引重放且非法控制周期在运行前被拒绝。
void trajectory_tests()
{
    TeleoperatorConfig config;
    config.id = "trajectory";
    const FeatureMap features{{"x", {ScalarType::Float32, {}, "rad"}}};
    TrajectoryTeleoperator leader(config, features, {{{"x", 0.5F}}, {{"x", 1.0F}}});
    leader.connect();
    const auto first = leader.get_action();
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    const auto second = leader.get_action();
    leader.disconnect();
    leader.connect();
    check(leader.get_action() == first && leader.get_action() == second, "Trajectory depends on wall clock");
    rejects<std::runtime_error>([&] { leader.get_action(); });
    leader.disconnect();
    rejects<std::runtime_error>([&] { leader.get_action(); });
    check(control_steps(0.01, 0.001) == 10, "Integer timestep conversion failed");
    for (double period : {0.0, -1.0, 0.0015, std::numeric_limits<double>::infinity()}) {
        rejects<std::invalid_argument>([&] { control_steps(period, 0.001); });
    }
    for (double timestep : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN()}) {
        rejects<std::invalid_argument>([&] { control_steps(0.01, timestep); });
    }
    rejects<std::invalid_argument>([&] { control_steps(1.0, 1e-12); });
}

/// 执行无需仿真依赖的外部遥操作契约验证。
int main()
{
    try {
        session_tests();
        trajectory_tests();
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
