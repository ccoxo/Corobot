// 初始化机器人身份，并委托内部共享函数读写标定。
#include "robot.hpp"
#include "../common/calibration.hpp"
#include <stdexcept>
#include <utility>

namespace corobot {
namespace fs = std::filesystem;

Robot::Robot(const RobotConfig& config, std::string type, bool hold)
    : config_(config), robot_type_(std::move(type)), supports_position_hold_(hold) {
    detail::check_device_name(robot_type_);
    detail::check_device_name(config_.id);
    if (config_.calibration_dir.empty()) config_.calibration_dir = "calibration";
    config_.calibration_dir = fs::absolute(config_.calibration_dir).lexically_normal();
    calibration_fpath_ = config_.calibration_dir / robot_type_ / (config_.id + ".json");
}

void Robot::require_connected() const {
    if (!is_connected()) throw std::runtime_error("Robot is not connected: " + id());
}

void Robot::load_calibration(const fs::path& fpath) {
    calibration_ = detail::load_motor_calibration(fpath.empty() ? calibration_fpath_ : fpath,
                                                "robot_type", robot_type_, id());
}

void Robot::save_calibration(const fs::path& fpath) const {
    detail::save_motor_calibration(fpath.empty() ? calibration_fpath_ : fpath,
                                   "robot_type", robot_type_, id(), calibration_);
}
}
