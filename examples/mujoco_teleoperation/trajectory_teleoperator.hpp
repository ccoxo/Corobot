#pragma once
#include "teleoperator.hpp"

namespace corobot::examples {
/// 按采样调用索引输出固定轨迹；不使用墙钟决定输入，不支持反馈。
class TrajectoryTeleoperator final : public Teleoperator {
public:
    using config_class = TeleoperatorConfig;
    /// 保存离线轨迹并完整校验；空轨迹或非法动作抛出 invalid_argument。
    TrajectoryTeleoperator(const TeleoperatorConfig& config, FeatureMap features,
                           std::vector<TeleoperatorAction> trajectory);
    /// 释放本地轨迹会话。
    ~TrajectoryTeleoperator() noexcept override;
    /// 返回离线输入通道 Schema。
    FeatureMap action_features() const override;
    /// 返回空反馈 Schema。
    FeatureMap feedback_features() const override;
    /// 返回本地连接状态。
    bool is_connected() const noexcept override;
    /// 新连接从索引零开始，重复连接保留当前索引。
    void connect(bool calibrate = true) override;
    /// 幂等结束本地会话。
    void disconnect() noexcept override;
    /// 验证本地已连接；不改变轨迹索引。
    void configure() override;
    /// 返回下一轨迹点；未连接或轨迹耗尽抛出 runtime_error。
    TeleoperatorAction get_action() override;
    /// 已连接时仅接受空反馈；其他输入抛出 invalid_argument。
    void send_feedback(const TeleoperatorFeedback& feedback) override;
private:
    FeatureMap features_;
    std::vector<TeleoperatorAction> trajectory_;
    std::size_t index_ = 0;
    bool connected_ = false;
};
}
