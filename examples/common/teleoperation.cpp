#include "teleoperation.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace corobot::examples {
TeleoperationSession::TeleoperationSession(
    Teleoperator& leader, Robot& follower, Control& control, std::function<void()> advance)
    : leader_(leader), follower_(follower), control_(control), advance_(std::move(advance))
{
    if (!advance_) {
        throw std::invalid_argument("A cycle advance function is required");
    }
}

TeleoperationSession::~TeleoperationSession() noexcept { stop(); }

void TeleoperationSession::start()
{
    if (active_) {
        return;
    }
    try {
        if (!leader_.is_connected()) {
            own_leader_ = true;
            leader_.connect();
        }
        if (!follower_.is_connected()) {
            own_follower_ = true;
            follower_.connect();
        }
        active_ = true;
    } catch (...) {
        stop();
        throw;
    }
}

CycleResult TeleoperationSession::cycle()
{
    if (!active_) {
        throw std::runtime_error("Teleoperation session is stopped");
    }
    try {
        const auto action_in = leader_.get_action();
        auto action_out = control_.process(action_in);
        auto accepted = follower_.send_action(action_out);
        advance_();
        auto observation = follower_.get_observation();
        return {std::move(action_out), std::move(accepted), std::move(observation)};
    } catch (...) {
        stop();
        throw;
    }
}

void TeleoperationSession::stop() noexcept
{
    active_ = false;
    if (own_follower_) {
        follower_.disconnect();
        own_follower_ = false;
    }
    if (own_leader_) {
        leader_.disconnect();
        own_leader_ = false;
    }
}

std::uint32_t control_steps(double period, double timestep)
{
    if (!std::isfinite(period) || !std::isfinite(timestep) || period <= 0 || timestep <= 0) {
        throw std::invalid_argument("Control period and timestep must be finite and positive");
    }
    const double ratio = period / timestep;
    const double steps = std::round(ratio);
    // 仅容忍浮点表示误差，不允许把非整数控制周期变成另一个周期。
    if (!std::isfinite(ratio) || steps < 1 || steps > std::numeric_limits<std::uint32_t>::max() ||
        std::abs(ratio - steps) > 1e-10 * std::max(1.0, std::abs(ratio))) {
        throw std::invalid_argument("Control period is not an integer multiple of the physics timestep");
    }
    return static_cast<std::uint32_t>(steps);
}
}
