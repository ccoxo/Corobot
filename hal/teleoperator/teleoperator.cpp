#include "teleoperator.hpp"
#include "../common/calibration.hpp"
#include <stdexcept>
#include <utility>

namespace corobot {
namespace fs = std::filesystem;

Teleoperator::Teleoperator(const TeleoperatorConfig& config, std::string type)
    : config_(config), teleoperator_type_(std::move(type)) {
    detail::check_device_name(teleoperator_type_);
    detail::check_device_name(config_.id);
    if (config_.calibration_dir.empty()) config_.calibration_dir = "calibration/teleoperators";
    config_.calibration_dir = fs::absolute(config_.calibration_dir).lexically_normal();
    calibration_fpath_ = config_.calibration_dir / teleoperator_type_ / (config_.id + ".json");
}

void Teleoperator::require_connected() const {
    if (!is_connected()) throw std::runtime_error("Teleoperator is not connected: " + id());
}

void Teleoperator::load_calibration(const fs::path& fpath) {
    calibration_ = detail::load_motor_calibration(fpath.empty() ? calibration_fpath_ : fpath,
                                                "teleoperator_type", teleoperator_type_, id());
}

void Teleoperator::save_calibration(const fs::path& fpath) const {
    detail::save_motor_calibration(fpath.empty() ? calibration_fpath_ : fpath,
                                   "teleoperator_type", teleoperator_type_, id(), calibration_);
}
}
