#include "mujoco_robot.hpp"
#include "mujoco_teleoperator.hpp"
#include <fastdds/dds/domain/DomainParticipantFactory.hpp>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace corobot;

// 保持 Release 测试断言有效。
void check(bool condition, const char* message)
{
    if (!condition) throw std::runtime_error(message);
}

// 比较仿真 float64 观测，不要求通用图像观测支持相等运算符。
bool same_observation(const RobotObservation& left, const RobotObservation& right)
{
    if (left.size() != right.size()) return false;
    for (const auto& [key, value] : left) {
        const auto found = right.find(key);
        if (found == right.end() || std::get<double>(value) != std::get<double>(found->second)) return false;
    }
    return true;
}

// 验证调用抛出预期异常，例如非法动作必须抛出 invalid_argument。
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

// 为协议夹具生成固定的双通道离线配置。
MujocoRobotConfig configuration()
{
    MujocoRobotConfig config;
    config.id = "demo";
    config.channels = {{"arm", "rad", {-1.0, 1.0, 0.05}},
                       {"carriage", "m", {-0.2, 0.2, 0.01}}};
    config.calibration_dir = std::filesystem::temp_directory_path() /
        ("corobot-offline-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    return config;
}

// 验证离线构造、Schema 和默认标定没有文件或网络副作用。
void offline()
{
    auto config = configuration();
    check(config.dds.domain_id == 77 && config.operation_timeout == std::chrono::seconds(2) &&
          config.dds.endpoints[0].role == "request" && config.dds.endpoints[1].role == "reply" &&
          config.dds.endpoints[0].topic_name == "corobot/simulation/request" &&
          config.dds.endpoints[1].topic_name == "corobot/simulation/reply", "Simulation defaults changed");
    const auto invalid = [](auto change) {
        auto value = configuration();
        change(value.dds);
        rejects<std::invalid_argument>([&] { MujocoRobot robot(value); });
        check(eprosima::fastdds::dds::DomainParticipantFactory::get_instance()->lookup_participant(77) == nullptr,
              "Invalid simulation configuration created DDS resources");
    };
    invalid([](auto& d) { d.domain_id = 233; });
    invalid([](auto& d) { d.participant_name.clear(); });
    invalid([](auto& d) { d.endpoints.pop_back(); });
    invalid([](auto& d) { d.endpoints.erase(d.endpoints.begin()); });
    invalid([](auto& d) { d.endpoints.push_back({"extra", "extra", {}}); });
    invalid([](auto& d) { d.endpoints[0].role = "other"; });
    invalid([](auto& d) { d.endpoints[1].role = "request"; });
    invalid([](auto& d) { d.endpoints[1].topic_name = d.endpoints[0].topic_name; });
    invalid([](auto& d) { d.endpoints[0].qos.reliability = DdsReliability::BestEffort; });
    invalid([](auto& d) { d.endpoints[1].qos.reliability = DdsReliability::BestEffort; });
    invalid([](auto& d) { d.endpoints[0].qos.durability = DdsDurability::TransientLocal; });
    invalid([](auto& d) { d.endpoints[1].qos.history_depth = 9; });
    invalid([](auto& d) { d.endpoints[0].qos.max_blocking_time = std::chrono::milliseconds(1); });
    auto custom = configuration();
    custom.dds.domain_id = 79;
    custom.dds.endpoints[0].topic_name = "custom/request";
    custom.dds.endpoints[1].topic_name = "custom/reply";
    // Reader 不使用 Writer 的阻塞字段，合法值不改变协议约束。
    custom.dds.endpoints[1].qos.max_blocking_time = std::chrono::milliseconds(17);
    MujocoRobot customized(custom);
    std::swap(custom.dds.endpoints[0], custom.dds.endpoints[1]);
    MujocoRobot reordered(custom);
    check(!customized.is_connected() && !reordered.is_connected(), "Custom DDS construction connected");
    config.dds.domain_id = 78;
    config.operation_timeout = std::chrono::milliseconds(250);
    MujocoRobot robot(config);
    check(!robot.is_connected() && robot.is_calibrated(), "Offline lifecycle is invalid");
    check(robot.id() == "demo" && robot.robot_type() == "mujoco", "Identity is invalid");
    check(robot.action_features().size() == 2 && robot.observation_features().size() == 4,
          "Offline schema is incomplete");
    check(!std::filesystem::exists(config.calibration_dir), "Constructor wrote calibration files");
    const auto start = std::chrono::steady_clock::now();
    rejects<std::runtime_error>([&] { robot.connect(); });
    const auto elapsed = std::chrono::steady_clock::now() - start;
    check(elapsed >= config.operation_timeout && elapsed < std::chrono::seconds(2),
          "Absent peer did not fail within the configured budget");
    check(!robot.is_connected(), "Failed connect left the robot connected");
    check(eprosima::fastdds::dds::DomainParticipantFactory::get_instance()->lookup_participant(78) == nullptr,
          "Failed handshake leaked its local participant");
    robot.disconnect();
    robot.disconnect();
    rejects<std::runtime_error>([&] { robot.get_observation(); });
}

// 验证真实服务下的动作校验、限幅、重复连接、步进、重置和失败回滚。
void normal()
{
    auto config = configuration();
    MujocoRobot robot(config);
    SimulationControlClient simulation(robot);
    robot.connect();
    const auto initial = robot.get_observation();
    check(std::get<double>(initial.at("arm.pos")) == 0.2, "Initial posture mismatch");
    for (const RobotAction& invalid : std::vector<RobotAction>{
             {{"arm.pos", 0.5}}, {{"arm.pos", 0.5F}, {"carriage.pos", 0.1}},
             {{"arm.pos", 0.5}, {"carriage.pos", std::numeric_limits<double>::quiet_NaN()}}}) {
        rejects<std::invalid_argument>([&] { robot.send_action(invalid); });
        check(robot.is_connected(), "Invalid local action destroyed a healthy session");
    }
    const auto accepted = robot.send_action({{"arm.pos", 0.9}, {"carriage.pos", 0.1}});
    check(std::abs(std::get<double>(accepted.at("arm.pos")) - 0.25) < 1e-12, "Arm clipping failed");
    check(std::abs(std::get<double>(accepted.at("carriage.pos")) + 0.09) < 1e-12, "Slide clipping failed");
    check(same_observation(robot.get_observation(), initial), "SET_TARGET moved the robot without STEP");
    robot.connect();
    const auto state = simulation.step(10);
    check(state.state_seq == 1 && std::abs(state.sim_time - 0.01) < 1e-12,
          "STEP did not return the exact physical time");
    check(state.positions[0] > 0.2 && state.positions[0] < 0.25, "Position changed by teleportation");
    simulation.reset();
    check(!robot.is_connected(), "RESET did not terminate the connection");
    robot.connect();
    check(same_observation(robot.get_observation(), initial), "RESET failed to restore initial state");
    TeleoperatorConfig leader_config;
    leader_config.id = "test_leader";
    MujocoTeleoperator leader(leader_config, robot);
    leader.connect();
    leader.configure();
    check(leader.action_features().size() == 2 && leader.feedback_features().empty(),
          "Leader schema mismatch");
    const auto action = leader.get_action();
    check(std::get<double>(action.at("arm.pos")) == 0.2, "Leader did not sample measured position");
    leader.send_feedback({});
    rejects<std::invalid_argument>([&] { leader.send_feedback({{"arm.pos", 0.2}}); });
    leader.disconnect();
    check(robot.is_connected(), "Leader disconnected a borrowed connection");
    robot.disconnect();
    leader.connect();
    check(robot.is_connected(), "Leader did not open its owned connection");
    leader.disconnect();
    check(!robot.is_connected(), "Leader did not close its owned connection");
    rejects<std::runtime_error>([&] { leader.get_action(); });
    robot.disconnect();
    check(std::get<double>(initial.at("arm.pos")) == 0.2, "Returned state changed after later operations");
    config.channels[0].limits = {2, 3, 0.1};
    MujocoRobot incompatible(config);
    rejects<std::runtime_error>([&] { incompatible.connect(); });
    check(!incompatible.is_connected(), "Infeasible range did not roll back connect");
}

// 验证结果丢失、非法回包或服务退出会使调用失败并使连接失效。
void fault(const std::string& operation)
{
    auto config = configuration();
    MujocoRobot robot(config);
    SimulationControlClient simulation(robot);
    if (operation == "connect") {
        rejects<std::runtime_error>([&] { robot.connect(); });
        check(!robot.is_connected(), "Not-ready service was reported connected");
        return;
    }
    robot.connect();
    const auto start = std::chrono::steady_clock::now();
    if (operation == "stop") {
        robot.disconnect();
        check(!robot.is_connected(), "Missing STOP acknowledgement prevented local cleanup");
    } else if (operation == "target") {
        rejects<std::runtime_error>([&] { robot.send_action({{"arm.pos", 0.4}, {"carriage.pos", 0.0}}); });
    } else if (operation == "step") {
        robot.send_action({{"arm.pos", 0.4}, {"carriage.pos", 0.0}});
        rejects<std::runtime_error>([&] { simulation.step(10); });
    } else if (operation == "input-fault") {
        rejects<std::runtime_error>([&] { simulation.input(); });
    } else {
        rejects<std::runtime_error>([&] { robot.get_observation(); });
    }
    check(!robot.is_connected(), "Fault did not invalidate the connection");
    rejects<std::runtime_error>([&] { robot.get_observation(); });
    robot.disconnect();
    check(std::chrono::steady_clock::now() - start < std::chrono::seconds(6),
          "Fault and cleanup exceeded the bounded waits");
}

// 验证远端操作员输入读取不会覆盖已确认目标或推进状态。
void operator_input()
{
    MujocoRobot robot(configuration());
    SimulationControlClient simulation(robot);
    robot.connect();
    const auto before = robot.get_observation();
    const auto input = simulation.input();
    check(std::get<double>(input.at("arm.pos")) == 0.8 &&
          std::get<double>(input.at("carriage.pos")) == 0.1, "Operator input mismatch");
    check(same_observation(before, robot.get_observation()), "Input sampling changed physical state");
    robot.send_action(input);
    const auto state = simulation.step(10);
    check(std::abs(state.sim_time - 0.01) < 1e-12, "Input sampling changed the clock");
}

// 等待夹具实际替换服务进程后，验证旧会话失败且显式重新握手可恢复。
void restart()
{
    MujocoRobot robot(configuration());
    robot.connect();
    const auto initial = robot.get_observation();
    std::cout << "CONNECTED\n" << std::flush;
    std::cin.get();
    rejects<std::runtime_error>([&] { robot.get_observation(); });
    check(!robot.is_connected(), "Old session survived service replacement");
    robot.disconnect();
    robot.connect();
    check(same_observation(robot.get_observation(), initial), "Explicit restart recovery failed");
    robot.disconnect();
}

/// 根据夹具模式运行离线、正常闭环或故障适配器验证。
int main(int argc, char** argv)
{
    try {
        const std::string mode = argc > 1 ? argv[1] : "offline";
        if (mode == "offline") offline();
        else if (mode == "normal") normal();
        else if (mode == "restart") restart();
        else if (mode == "input") operator_input();
        else fault(mode);
        std::cout << "PASS " << mode << '\n';
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
