#pragma once

#include "robot.hpp"
#include "safety.hpp"
#include "dds_config.hpp"

#include <chrono>
#include <memory>

namespace corobot {
/// 绑定离线通道名称、位置单位（rad 或 m）和应用位置安全限制。
struct MujocoChannel {
    std::string name;
    std::string unit;
    PositionLimits limits;
};

/// 返回仿真协议的默认 DDS 配置：Domain 77、request/reply Topic、UDPv4。
DdsConfig default_mujoco_dds_config();

/// 配置独立仿真服务；通道顺序必须与远端场景完全一致。
struct MujocoRobotConfig : RobotConfig {
    std::vector<MujocoChannel> channels;
    DdsConfig dds = default_mujoco_dds_config();
    // 两秒为同机请求预算，包含发现和发送；不随仿真暂停而延长。
    std::chrono::milliseconds operation_timeout{2000};
};

/// 保存一次仿真步进的独立结果，位置和速度使用协商的 SI 单位。
struct SimulationState {
    std::vector<double> positions;
    std::vector<double> velocities;
    double sim_time;
    std::uint64_t state_seq;
    std::uint64_t last_action;
};

class SimulationControlClient;

/// 经 Fast DDS 驱动独立 MuJoCo 服务；实例及其控制客户端须由调用方串行访问。
class MujocoRobot final : public Robot {
public:
    using config_class = MujocoRobotConfig;
    /// 保存身份及离线 Schema，不创建 DDS 实体或访问标定文件。
    /// 空通道、非法单位/范围、非正超时或不兼容协议的 DDS 配置抛出 std::invalid_argument。
    explicit MujocoRobot(const MujocoRobotConfig& config);
    /// 尽力停止远端会话并释放本地 DDS 资源。
    ~MujocoRobot() noexcept override;
    /// 返回位置与速度 float64 标量 Schema，例如 |arm.pos| 和 |arm.vel|。
    FeatureMap observation_features() const override;
    /// 返回位置 float64 标量 Schema，例如 |arm.pos|。
    FeatureMap action_features() const override;
    /// 返回最后已知的会话有效性，不发起网络调用。
    bool is_connected() const noexcept override;
    /// 完成 OPEN、配置及初态校验；失败回滚资源并抛出 std::runtime_error。
    void connect(bool calibrate = true) override;
    /// 将目标对齐当前实测位置；远端错误或超时使连接失效并抛出运行时异常。
    void configure() override;
    /// 获取完整当前状态；无隐式步进，不以旧缓存代替失败结果。
    RobotObservation get_observation() override;
    /// 先完整校验动作，再读取新鲜状态并按模型和应用范围交集限幅。
    /// 返回远端确认目标；非法动作抛出 invalid_argument，远端失败抛出 runtime_error。
    RobotAction send_action(const RobotAction& action) override;
    /// 有限等待地尝试 STOP 后释放本地资源；幂等且不抛异常。
    void disconnect() noexcept override;

private:
    friend class SimulationControlClient;
    struct Impl;
    MujocoRobotConfig simulation_config_;
    std::unique_ptr<Impl> impl_;
    bool connected_ = false;
    // 在同一会话推进并返回精确步数后的状态；错误使连接失效。
    SimulationState step(std::uint32_t count);
    // 读取独立的交互输入；不改变已确认动作或物理状态。
    RobotAction read_input();
    // 重置远端初态并终止旧会话；完成后须显式重新连接。
    void reset();
};

/// 共用 Robot 的会话与请求通道；所引用 Robot 的寿命必须长于本对象。
class SimulationControlClient {
public:
    /// 绑定外部拥有的仿真机器人，不创建第二个 DDS 会话。
    explicit SimulationControlClient(MujocoRobot& robot) : robot_(robot) {}
    /// 在最近确认动作之后推进 1 至 1000 步；非法步数抛出 invalid_argument。
    /// 远端失败抛出 runtime_error，例如 |step(10)| 在 1 ms 步长下推进 10 ms。
    SimulationState step(std::uint32_t count) { return robot_.step(count); }
    /// 在无未完成请求的暂停循环中恢复初态并断开；远端失败抛出 runtime_error。
    void reset() { robot_.reset(); }
    /// 返回协商物理步长（秒）；未连接时抛出 runtime_error。
    double timestep() const;
    /// 返回主手窗口的完整操作员目标（SI 单位），不下发或推进。
    /// 无输入源、非法响应或断线抛出 runtime_error 并使会话失效。
    RobotAction input() { return robot_.read_input(); }

private:
    MujocoRobot& robot_;
};
}
