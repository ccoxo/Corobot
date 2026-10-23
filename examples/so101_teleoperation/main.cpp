#include "channel_mapper.hpp"
#include "teleoperation.hpp"
#include "mujoco_teleoperator.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <csignal>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <thread>

namespace {
volatile std::sig_atomic_t running = 1;
const std::array<std::string, 6> joints{
    "shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"};

// 信号处理仅设置标志，资源由主线程的 RAII 路径释放。
void stop(int) { running = 0; }

// 使用宽于模型的应用范围，实际目标由协商模型范围与单周期 0.05 rad 限幅共同约束。
corobot::MujocoRobotConfig configuration(const std::string& id, unsigned int domain)
{
    corobot::MujocoRobotConfig config;
    config.id = id;
    config.dds.domain_id = domain;
    for (const auto& joint : joints) config.channels.push_back({joint, "rad", {-3.15, 3.15, 0.05}});
    return config;
}
}

/// 运行 SO101 主从仿真；默认读取主手窗口滑块，--auto 执行两轮固定轨迹并验证重放。
int main(int argc, char** argv)
{
    using namespace corobot;
    using namespace corobot::examples;
    try {
        const bool automatic = argc == 2 && std::string(argv[1]) == "--auto";
        if (argc != 1 && !automatic) throw std::invalid_argument("Usage: corobot_so101_demo [--auto]");
        std::signal(SIGINT, stop);
        std::signal(SIGTERM, stop);
        MujocoRobot leader_robot(configuration("so101_leader", 81));
        MujocoRobot follower(configuration("so101_follower", 82));
        SimulationControlClient leader_simulation(leader_robot), follower_simulation(follower);
        TeleoperatorConfig leader_config;
        leader_config.id = "so101";
        MujocoTeleoperator leader(leader_config, leader_robot);
        std::vector<ChannelMapping> mappings;
        for (const auto& joint : joints) {
            mappings.push_back({joint + ".pos", joint + ".pos", "rad", "rad", 1.0, 0.0});
        }
        ChannelMapper mapper(leader.action_features(), follower.action_features(), mappings);
        std::uint32_t follower_steps = 0;
        SimulationState follower_state;
        TeleoperationSession session(leader, follower, mapper, [&] {
            follower_state = follower_simulation.step(follower_steps);
        });
        // 20 ms 为演示调度周期；不会因桌面调度延迟而隐式补步。
        constexpr double period = 0.02;
        constexpr int cycles = 300;
        const std::array<double, 6> goal{0.15, -0.15, 0.2, 0.15, 0.2, 0.5};
        std::vector<std::vector<double>> replay;
        std::cout << std::setprecision(17) << "run,cycle,sim_time";
        for (const auto& joint : joints) {
            std::cout << ',' << joint << "_input," << joint << "_leader,"
                      << joint << "_accepted," << joint << "_follower";
        }
        std::cout << '\n';
        for (int run = 0; run < (automatic ? 2 : 1) && running; ++run) {
            session.start();
            leader.send_feedback({});
            const auto leader_steps = control_steps(period, leader_simulation.timestep());
            follower_steps = control_steps(period, follower_simulation.timestep());
            auto deadline = std::chrono::steady_clock::now();
            for (int cycle = 0; running && (!automatic || cycle < cycles); ++cycle) {
                RobotAction input;
                if (automatic) {
                    // 前半程平滑改变六个关节，后半程保持，以区分动态跟随和稳态误差。
                    const double fraction = std::min(cycle, 149) / 149.0;
                    const double blend = fraction * fraction * (3.0 - 2.0 * fraction);
                    for (std::size_t index = 0; index < joints.size(); ++index) {
                        input.emplace(joints[index] + ".pos", goal[index] * blend);
                    }
                } else {
                    input = leader_simulation.input();
                }
                leader_robot.send_action(input);
                const auto leader_state = leader_simulation.step(leader_steps);
                const auto result = session.cycle();
                if (std::abs(leader_state.sim_time - follower_state.sim_time) > 1e-10) {
                    throw std::runtime_error("Leader and follower simulation clocks diverged");
                }
                std::vector<double> sample;
                std::cout << run << ',' << cycle << ',' << follower_state.sim_time;
                for (const auto& joint : joints) {
                    const auto key = joint + ".pos";
                    const double measured_leader = std::get<double>(result.requested.at(key));
                    const double measured_follower = std::get<double>(result.observation.at(key));
                    sample.push_back(measured_leader);
                    sample.push_back(measured_follower);
                    std::cout << ',' << std::get<double>(input.at(key)) << ',' << measured_leader
                              << ',' << std::get<double>(result.accepted.at(key)) << ',' << measured_follower;
                    // 3 mrad 覆盖此空载轨迹的位置伺服静差，不作为真实机器人精度声明。
                    if (automatic && cycle == cycles - 1 &&
                        std::abs(measured_leader - measured_follower) > 0.003) {
                        throw std::runtime_error("SO101 steady-state tracking exceeds 0.003 rad");
                    }
                }
                std::cout << '\n';
                if (automatic) {
                    if (run == 0) replay.push_back(sample);
                    else for (std::size_t index = 0; index < sample.size(); ++index) {
                        if (std::abs(sample[index] - replay.at(cycle)[index]) > 1e-10) {
                            throw std::runtime_error("SO101 reset replay differs");
                        }
                    }
                } else {
                    deadline += std::chrono::milliseconds(20);
                    std::this_thread::sleep_until(deadline);
                    // 超时周期不追赶墙钟，避免随后连续突发控制请求。
                    deadline = std::max(deadline, std::chrono::steady_clock::now());
                }
            }
            if (automatic && running) {
                leader_simulation.reset();
                follower_simulation.reset();
            }
            session.stop();
        }
        if (!running && automatic) throw std::runtime_error("Automatic verification was interrupted");
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
