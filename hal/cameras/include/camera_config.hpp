#pragma once
#include <optional>

namespace corobot {
/// 指定彩色输出的通道顺序。
enum class ColorMode { RGB, BGR };

/// 指定输出相对采集图像的顺时针旋转角度，单位为度。
enum class Rotation { None = 0, Clockwise90 = 90, Clockwise180 = 180, Clockwise270 = 270 };

/// 保存相机请求配置；具体后端通过派生配置添加设备选择和深度参数。
/// 未指定的帧率或尺寸交由后端选择，已指定值必须满足；构造期间不得并发修改配置。
struct CameraConfig {
    /// 支持通过基础配置指针销毁专用配置。
    virtual ~CameraConfig() = default;
    std::optional<double> fps; // 请求帧率，单位 Hz，须为有限正数。
    std::optional<int> width; // 旋转前采集宽度，单位 px，须为正数。
    std::optional<int> height; // 旋转前采集高度，单位 px，须为正数。
    ColorMode color_mode = ColorMode::RGB;
    Rotation rotation = Rotation::None;
};
}
