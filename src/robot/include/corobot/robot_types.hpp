/* 机器人观测、动作及标定的数据类型；共享写入须由调用方同步。 */
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <variant>
#include <vector>

namespace corobot {
enum class ScalarType { Float32, Float64, UInt8, UInt16 };
using Scalar = std::variant<float, double>;

struct FeatureSpec {
    ScalarType dtype;
    std::vector<std::size_t> shape; /* 标量为空；图像按高度、宽度、通道数排列。 */
    std::string unit; /* 物理单位，如 rad 或 rad/s；不适用时为空。 */
};
using FeatureMap = std::map<std::string, FeatureSpec>;

/*
 * 图像拥有独立存储，避免返回数据依赖驱动缓冲区的生命周期。
 * 适配器须提供与 |dtype| 和 |shape| 一致的连续 HWC 字节数据。
 */
struct ImageFrame {
    ScalarType dtype;
    std::array<std::size_t, 3> shape;
    std::vector<std::byte> data;
};
using ObservationValue = std::variant<float, double, ImageFrame>;
using RobotObservation = std::map<std::string, ObservationValue>;
using RobotAction = std::map<std::string, Scalar>;

/* 零位偏置和活动范围使用 |unit| 指定的物理单位。 */
struct MotorCalibration {
    std::int32_t id;
    std::int32_t drive_mode;
    double homing_offset;
    double range_min;
    double range_max;
    std::string unit;
};
using MotorCalibrationMap = std::map<std::string, MotorCalibration>;
}
