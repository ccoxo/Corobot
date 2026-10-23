#include "mujoco_teleoperator.hpp"
#include <stdexcept>

namespace corobot {
MujocoTeleoperator::MujocoTeleoperator(const TeleoperatorConfig& config, MujocoRobot& robot)
    : Teleoperator(config, "mujoco"), robot_(robot) {}
MujocoTeleoperator::~MujocoTeleoperator() noexcept { disconnect(); }
FeatureMap MujocoTeleoperator::action_features() const { return robot_.action_features(); }
FeatureMap MujocoTeleoperator::feedback_features() const { return {}; }
bool MujocoTeleoperator::is_connected() const noexcept { return connected_ && robot_.is_connected(); }

void MujocoTeleoperator::connect(bool calibrate)
{
    if (is_connected()) return;
    disconnect();
    owns_connection_ = !robot_.is_connected();
    try {
        if (owns_connection_) robot_.connect(calibrate);
        connected_ = true;
    } catch (...) {
        disconnect();
        throw;
    }
}

void MujocoTeleoperator::disconnect() noexcept
{
    connected_ = false;
    if (owns_connection_) robot_.disconnect();
    owns_connection_ = false;
}

void MujocoTeleoperator::configure() { require_connected(); }

TeleoperatorAction MujocoTeleoperator::get_action()
{
    require_connected();
    try {
        const auto observation = robot_.get_observation();
        TeleoperatorAction action;
        for (const auto& [name, feature] : action_features()) {
            action.emplace(name, std::get<double>(observation.at(name)));
        }
        return action;
    } catch (...) {
        disconnect();
        throw;
    }
}

void MujocoTeleoperator::send_feedback(const TeleoperatorFeedback& feedback)
{
    require_connected();
    if (!feedback.empty()) throw std::invalid_argument("Simulated leader does not accept feedback");
}
}
