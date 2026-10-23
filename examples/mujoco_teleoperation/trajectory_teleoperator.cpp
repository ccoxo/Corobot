#include "trajectory_teleoperator.hpp"
#include "safety.hpp"

#include <stdexcept>
#include <utility>

namespace corobot::examples {
TrajectoryTeleoperator::TrajectoryTeleoperator(
    const TeleoperatorConfig& config, FeatureMap features, std::vector<TeleoperatorAction> trajectory)
    : Teleoperator(config, "trajectory"), features_(std::move(features)), trajectory_(std::move(trajectory))
{
    if (trajectory_.empty()) {
        throw std::invalid_argument("Trajectory must not be empty");
    }
    for (const auto& action : trajectory_) {
        validate_action(action, features_);
    }
}

TrajectoryTeleoperator::~TrajectoryTeleoperator() noexcept { disconnect(); }
FeatureMap TrajectoryTeleoperator::action_features() const { return features_; }
FeatureMap TrajectoryTeleoperator::feedback_features() const { return {}; }
bool TrajectoryTeleoperator::is_connected() const noexcept { return connected_; }
void TrajectoryTeleoperator::connect(bool)
{
    if (!connected_) {
        index_ = 0;
        connected_ = true;
    }
}
void TrajectoryTeleoperator::disconnect() noexcept { connected_ = false; }
void TrajectoryTeleoperator::configure() { require_connected(); }
TeleoperatorAction TrajectoryTeleoperator::get_action()
{
    require_connected();
    if (index_ == trajectory_.size()) {
        throw std::runtime_error("Trajectory is exhausted");
    }
    return trajectory_[index_++];
}
void TrajectoryTeleoperator::send_feedback(const TeleoperatorFeedback& feedback)
{
    require_connected();
    if (!feedback.empty()) {
        throw std::invalid_argument("Trajectory input does not accept feedback");
    }
}
}
