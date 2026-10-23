#include "camera.hpp"
#include <cmath>
#include <utility>

namespace corobot {
Camera::Camera(const CameraConfig& config, std::string camera_type)
    : config_(config), camera_type_(std::move(camera_type)) {
    if (camera_type_.empty()) throw std::invalid_argument("Camera type must not be empty");
    if (config_.fps && (!std::isfinite(*config_.fps) || *config_.fps <= 0))
        throw std::invalid_argument("Camera fps must be finite and positive");
    if ((config_.width && *config_.width <= 0) || (config_.height && *config_.height <= 0))
        throw std::invalid_argument("Camera dimensions must be positive");
    if (config_.color_mode != ColorMode::RGB && config_.color_mode != ColorMode::BGR)
        throw std::invalid_argument("Invalid camera color mode");
    switch (config_.rotation) {
    case Rotation::None:
    case Rotation::Clockwise90:
    case Rotation::Clockwise180:
    case Rotation::Clockwise270:
        break;
    default:
        throw std::invalid_argument("Invalid camera rotation");
    }
}

void Camera::require_connected() const {
    if (!is_connected()) throw std::runtime_error("Camera is not connected: " + camera_type_);
}
}
