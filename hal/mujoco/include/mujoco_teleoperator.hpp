#pragma once
#include "mujoco_robot.hpp"
#include "teleoperator.hpp"

namespace corobot {
/// 将仿真主手的实测位置作为主端动作；调用方显式驱动和推进主手。
/// 引用的机器人必须比本对象长寿，所有调用须串行化。
class MujocoTeleoperator final : public Teleoperator {
public:
    using config_class = TeleoperatorConfig;
    /// 保存主手引用及身份，不连接服务。例如 |get_action()| 读取 shoulder_pan.pos。
    MujocoTeleoperator(const TeleoperatorConfig& config, MujocoRobot& robot);
    /// 释放本对象建立的主手连接。
    ~MujocoTeleoperator() noexcept override;
    /// 返回主手的位置通道 Schema。
    FeatureMap action_features() const override;
    /// 仿真主手不提供力反馈，返回空表。
    FeatureMap feedback_features() const override;
    /// 返回本对象及底层主手的已知就绪状态。
    bool is_connected() const noexcept override;
    /// 按需连接主手；复用已有连接，失败抛出 runtime_error。
    void connect(bool calibrate = true) override;
    /// 仅关闭由本对象建立的连接，幂等且不抛异常。
    void disconnect() noexcept override;
    /// 验证主手就绪；不重新配置已在运行的机器人。
    void configure() override;
    /// 读取完整实测位置，不推进；断线或采样失败清理并抛出 runtime_error。
    TeleoperatorAction get_action() override;
    /// 就绪时只接受空反馈，否则抛出 invalid_argument。
    void send_feedback(const TeleoperatorFeedback& feedback) override;
private:
    MujocoRobot& robot_;
    bool connected_ = false;
    bool owns_connection_ = false;
};
}
