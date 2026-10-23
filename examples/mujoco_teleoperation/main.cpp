#include "channel_mapper.hpp"
#include "teleoperation.hpp"
#include "trajectory_teleoperator.hpp"
#include "mujoco_robot.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

/// 运行两次重置重放的无硬件闭环，输出时间、动作序号、目标及实测位置。
int main()
{
    using namespace corobot;
    using namespace corobot::examples;
    try {
        MujocoRobotConfig config;
        config.id = "demo";
        config.dds.domain_id = 77;
        config.dds.participant_name = "demo-controller";
        config.channels = {{"arm", "rad", {-1.0, 1.0, 0.05}},
                           {"carriage", "m", {-0.2, 0.2, 0.05}}};
        MujocoRobot robot(config);
        SimulationControlClient simulation(robot);
        TeleoperatorConfig leader_config;
        leader_config.id = "trajectory";
        FeatureMap features{{"angle_deg", {ScalarType::Float32, {}, "deg"}},
                            {"distance_cm", {ScalarType::Float32, {}, "cm"}}};
        // 固定 200 个周期，各为 10 ms；最后一秒保持目标，便于测量稳态跟随误差。
        std::vector<TeleoperatorAction> trajectory;
        for (int index = 0; index < 200; ++index) {
            const float fraction = static_cast<float>(std::min(index, 99)) / 99.0F;
            trajectory.push_back({{"angle_deg", 12.0F + 18.0F * fraction},
                                  {"distance_cm", -10.0F + 20.0F * fraction}});
        }
        // 首点故意超出范围，展示请求、限幅确认与实测位置的区别。
        trajectory.front() = {{"angle_deg", 180.0F}, {"distance_cm", 30.0F}};
        TrajectoryTeleoperator leader(leader_config, features, trajectory);
        ChannelMapper mapper(features, robot.action_features(),
            {{"angle_deg", "arm.pos", "deg", "rad", std::acos(-1.0) / 180.0, 0.0},
             {"distance_cm", "carriage.pos", "cm", "m", 0.01, 0.0}});
        SimulationState state;
        std::uint32_t steps = 0;
        TeleoperationSession session(leader, robot, mapper, [&] { state = simulation.step(steps); });
        std::vector<RobotObservation> first;
        std::cout << "run,cycle,sim_time,last_action,requested_arm,accepted_arm,measured_arm,"
                     "requested_slide,accepted_slide,measured_slide\n";
        for (int run = 0; run < 2; ++run) {
            session.start();
            steps = control_steps(0.01, simulation.timestep());
            for (int index = 0; index < 200; ++index) {
                const auto result = session.cycle();
                if (run == 0) {
                    first.push_back(result.observation);
                } else {
                    for (const auto& [key, value] : result.observation) {
                        if (std::abs(std::get<double>(value) - std::get<double>(first[index].at(key))) > 1e-10) {
                            throw std::runtime_error("Reset replay differs from the first run");
                        }
                    }
                }
                std::cout << run << ',' << index << ',' << state.sim_time << ',' << state.last_action << ','
                          << std::get<double>(result.requested.at("arm.pos")) << ','
                          << std::get<double>(result.accepted.at("arm.pos")) << ','
                          << std::get<double>(result.observation.at("arm.pos")) << ','
                          << std::get<double>(result.requested.at("carriage.pos")) << ','
                          << std::get<double>(result.accepted.at("carriage.pos")) << ','
                          << std::get<double>(result.observation.at("carriage.pos")) << '\n';
                if (index == 199 &&
                    (std::abs(state.positions[0] - std::acos(-1.0) / 6) > 0.001 ||
                     std::abs(state.positions[1] - 0.1) > 0.001)) {
                    throw std::runtime_error("Model tracking error exceeds the demonstration tolerance");
                }
            }
            simulation.reset();
            session.stop();
        }
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
