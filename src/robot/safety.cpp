/* 实现动作入口校验及位置安全区间计算，保留限幅边界的数值精度。 */
#include "corobot/safety.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace corobot {
double clamp_command(double goal, ValueRange range) {
    if (!std::isfinite(goal) || !std::isfinite(range.min) || !std::isfinite(range.max) || range.min > range.max)
        throw std::runtime_error("Invalid command or safety range");
    return std::clamp(goal, range.min, range.max);
}
ValueRange safe_position_range(double current, PositionLimits limits) {
    if (!std::isfinite(current) || !std::isfinite(limits.max_delta) || limits.max_delta < 0)
        throw std::runtime_error("Invalid position reference or increment");
    clamp_command(current, {limits.min, limits.max});
    /* 使用扩展精度中间值，降低有限位置与步长相加减时溢出的风险。 */
    const auto low = std::max(static_cast<long double>(limits.min),
                             static_cast<long double>(current) - limits.max_delta);
    const auto high = std::min(static_cast<long double>(limits.max),
                              static_cast<long double>(current) + limits.max_delta);
    if (low > high) throw std::runtime_error("No feasible safe position");
    ValueRange range{static_cast<double>(low), static_cast<double>(high)};
    /* 向区间内部舍入，避免精度转换将可执行目标扩展到安全边界之外。 */
    if (static_cast<long double>(range.min) < low)
        range.min = std::nextafter(range.min, std::numeric_limits<double>::infinity());
    if (static_cast<long double>(range.max) > high)
        range.max = std::nextafter(range.max, -std::numeric_limits<double>::infinity());
    clamp_command(current, range);
    return range;
}
double ensure_safe_goal_position(double goal, double current, PositionLimits limits) {
    return clamp_command(goal, safe_position_range(current, limits));
}
void validate_action(const RobotAction& action, const FeatureMap& features) {
    if (action.size() != features.size()) throw std::invalid_argument("Action key set mismatch");
    for (const auto& [name, spec] : features) {
        const auto it = action.find(name);
        if (it == action.end()) throw std::invalid_argument("Missing action: " + name);
        const bool matches = spec.dtype == ScalarType::Float32 ? std::holds_alternative<float>(it->second)
                           : spec.dtype == ScalarType::Float64 && std::holds_alternative<double>(it->second);
        if (!spec.shape.empty() || !matches || !std::visit([](auto x) { return std::isfinite(x); }, it->second))
            throw std::invalid_argument("Invalid action type/value: " + name);
    }
}
}
