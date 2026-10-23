#include "fake_teleoperator.hpp"
#include "safety.hpp"
#include <stdexcept>

namespace corobot::test {
void FakeTeleoperator::connect(bool auto_calibrate) {
    if (ready_) return;
    try {
        connection_ = std::make_unique<Connection>(device_);
        device_.events.push_back("open");
        device_.initialization_ready.push_back(is_connected());
        if (device_.fail_open) throw std::runtime_error("Cannot finish opening device");
        check_link();
        if (auto_calibrate && !is_calibrated()) calibrate();
        configure();
        ready_ = true;
    } catch (...) { disconnect(); throw; }
}
void FakeTeleoperator::disconnect() noexcept {
    ready_ = false;
    if (connection_) {
        ++device_.stops;
        // 模拟停机命令的失败返回值，仍须释放通信句柄，不能伪造物理停机成功。
        if (device_.fail_stop) ++device_.stop_failures;
        else device_.feedback_enabled = false;
        connection_.reset();
    }
}
void FakeTeleoperator::check_link() {
    if (!device_.online) { disconnect(); throw std::runtime_error("Connection lost"); }
}
bool FakeTeleoperator::is_calibrated() const noexcept {
    const auto gripper = calibration_.find("gripper");
    const auto shoulder = calibration_.find("shoulder_pan");
    // 文件格式有效不等于适用此主手，必须匹配实际电机集合、模式和单位。
    return calibration_valid_ && calibration_.size() == 2 && gripper != calibration_.end() &&
        shoulder != calibration_.end() && gripper->second.id == 1 && shoulder->second.id == 2 &&
        gripper->second.drive_mode == 0 && shoulder->second.drive_mode == 0 &&
        gripper->second.unit == "rad" && shoulder->second.unit == "rad";
}
void FakeTeleoperator::calibrate() {
    if (!connection_) throw std::runtime_error("Calibration needs an open channel");
    calibration_valid_ = false;
    try {
        check_link();
        device_.events.push_back("calibrate");
        device_.initialization_ready.push_back(is_connected());
        ++device_.calibrations;
        MotorCalibrationMap measured{{"gripper", {1, 0, 0, -2, 2, "rad"}},
                                     {"shoulder_pan", {2, 0, 0, -2, 2, "rad"}}};
        if (device_.fail_calibration) throw std::runtime_error("Calibration failed");
        calibration_ = std::move(measured);
        calibration_valid_ = true;
    } catch (...) { disconnect(); throw; }
}
void FakeTeleoperator::configure() {
    if (!connection_) throw std::runtime_error("Configuration needs an open channel");
    try {
        check_link();
        device_.events.push_back("configure");
        device_.initialization_ready.push_back(is_connected());
        // 主手允许自由拖动的前提由设备决定，跳过自动标定不能跳过此前提。
        if ((requires_calibration_ && !is_calibrated()) || device_.fail_configuration)
            throw std::runtime_error("Cannot configure device safely");
        device_.torque_enabled = false;
        ++device_.configurations;
    } catch (...) { disconnect(); throw; }
}
FeatureMap FakeTeleoperator::action_features() const {
    return {{"gripper.pos", {ScalarType::Float32, {}, "rad"}},
            {"shoulder_pan.pos", {ScalarType::Float64, {}, "rad"}}};
}
FeatureMap FakeTeleoperator::feedback_features() const {
    return {{"gripper.force", {ScalarType::Float64, {}, "N"}},
            {"handle.vibration", {ScalarType::Float32, {}, ""}}};
}
TeleoperatorAction FakeTeleoperator::get_action() {
    require_connected();
    check_link();
    ++device_.reads;
    if (!device_.sample_available) throw std::runtime_error("No current sample");
    try {
        validate_action(device_.sample, action_features());
    } catch (const std::invalid_argument& e) {
        throw std::runtime_error(std::string("Invalid device sample: ") + e.what());
    }
    return device_.sample;
}
void FakeTeleoperator::send_feedback(const TeleoperatorFeedback& feedback) {
    require_connected();
    validate_action(feedback, feedback_features());
    check_link();
    if (!device_.safe_reference) throw std::runtime_error("No safe feedback reference");
    auto targets = feedback;
    // 测试设备的夹爪力上限为 5 N、振动为 [0, 1]，仅示范适配器自有安全约束。
    targets.at("gripper.force") = clamp_command(std::get<double>(targets.at("gripper.force")), {-5, 5});
    targets.at("handle.vibration") = static_cast<float>(
        clamp_command(std::get<float>(targets.at("handle.vibration")), {0, 1}));
    try {
        int written = 0;
        for (const auto& [name, value] : targets) {
            if (written++ == 1 && device_.fail_second_write) throw std::runtime_error("Feedback write failed");
            device_.sent[name] = value;
            device_.feedback_enabled = true;
            ++device_.writes;
        }
    } catch (...) { disconnect(); throw; }
}

FeatureMap InputOnlyTeleoperator::action_features() const {
    return {{"key.pressed", {ScalarType::Float32, {}, ""}}};
}
void InputOnlyTeleoperator::connect(bool auto_calibrate) {
    if (ready_) return;
    opened_ = true;
    try {
        if (auto_calibrate && !is_calibrated()) calibrate();
        configure();
        ready_ = true;
    } catch (...) { disconnect(); throw; }
}
void InputOnlyTeleoperator::configure() {
    if (!opened_) throw std::runtime_error("Configuration needs an open channel");
}
TeleoperatorAction InputOnlyTeleoperator::get_action() {
    require_connected();
    return {{"key.pressed", 0.0f}};
}
void InputOnlyTeleoperator::send_feedback(const TeleoperatorFeedback& feedback) {
    require_connected();
    validate_action(feedback, feedback_features());
}
}
