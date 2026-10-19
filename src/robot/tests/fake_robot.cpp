/* 实现可注入故障的连接、采样和动作流程，验证具体子类的清理与限幅责任。 */
#include "fake_robot.hpp"
#include "corobot/safety.hpp"
#include <stdexcept>

namespace corobot::test {
void FakeRobot::connect(bool auto_calibrate) {
    if (ready_) return;
    try {
        connection_ = std::make_unique<Connection>(device_);
        check_link();
        if (auto_calibrate && !is_calibrated()) calibrate();
        configure();
        ready_ = true;
    } catch (...) { disconnect(); throw; }
}
void FakeRobot::disconnect() noexcept {
    ready_ = false;
    if (connection_) { ++device_.stops; connection_.reset(); }
}
void FakeRobot::check_link() {
    if (!device_.online) { disconnect(); throw std::runtime_error("Connection lost"); }
}
bool FakeRobot::is_calibrated() const noexcept {
    if (!config_.needs_calibration) return true;
    const auto gripper = calibration_.find("gripper");
    const auto shoulder = calibration_.find("shoulder_pan");
    return calibration_valid_ && calibration_.size() == 2 && gripper != calibration_.end() &&
        shoulder != calibration_.end() && gripper->second.id == 1 && shoulder->second.id == 2 &&
        gripper->second.drive_mode == 0 && shoulder->second.drive_mode == 0 &&
        gripper->second.unit == "rad" && shoulder->second.unit == "rad";
}
void FakeRobot::calibrate() {
    if (!config_.needs_calibration) return;
    if (!connection_) throw std::runtime_error("Calibration needs a connection");
    calibration_valid_ = false;
    try {
        check_link();
        ++device_.calibrations;
        MotorCalibrationMap measured{{"gripper", {1, 0, 0, -2, 2, "rad"}},
                                     {"shoulder_pan", {2, 0, 0, -2, 2, "rad"}}};
        if (device_.fail_calibration) throw std::runtime_error("Calibration failed");
        calibration_ = std::move(measured);
        calibration_valid_ = true;
    } catch (...) { disconnect(); throw; }
}
void FakeRobot::configure() {
    if (!connection_) throw std::runtime_error("Configuration needs a connection");
    try {
        check_link();
        if (!is_calibrated() || device_.fail_configuration) throw std::runtime_error("Cannot configure device safely");
        ++device_.configurations;
    } catch (...) { disconnect(); throw; }
}
FeatureMap FakeRobot::action_features() const {
    return {{"gripper.pos", {ScalarType::Float64, {}, "rad"}},
            {"shoulder_pan.pos", {ScalarType::Float64, {}, "rad"}}};
}
FeatureMap FakeRobot::observation_features() const {
    auto features = action_features();
    features.emplace("laptop", FeatureSpec{ScalarType::UInt8, {1, 1, 3}, ""});
    return features;
}
RobotObservation FakeRobot::get_observation() {
    require_connected();
    check_link();
    if (!device_.sample_available) throw std::runtime_error("Incomplete sample");
    return {{"gripper.pos", device_.position}, {"shoulder_pan.pos", device_.position},
            {"laptop", ImageFrame{ScalarType::UInt8, {1, 1, 3}, {std::byte{1}, std::byte{2}, std::byte{3}}}}};
}
RobotAction FakeRobot::send_action(const RobotAction& action) {
    require_connected();
    validate_action(action, action_features());
    check_link();
    if (!device_.position_available) throw std::runtime_error("No current position");
    RobotAction sent = action;
    for (auto& [name, value] : sent)
        value = ensure_safe_goal_position(std::get<double>(value), device_.position, {-2, 2, 0.1});
    try {
        int written = 0;
        for (const auto& [name, value] : sent) {
            if (written++ == 1 && device_.fail_second_write) throw std::runtime_error("Write failed");
            device_.sent[name] = value;
            ++device_.writes;
        }
    } catch (...) { disconnect(); throw; }
    return sent;
}
}
