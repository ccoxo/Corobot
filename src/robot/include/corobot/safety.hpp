/* 动作结构校验与安全限幅接口；函数可重入，共享输入的写入须由调用方同步。 */
#pragma once
#include "corobot/robot_types.hpp"
namespace corobot {
struct ValueRange { double min; double max; };
/* 所有字段使用相同位置单位；|max_delta| 为非负的单步最大位移。 */
struct PositionLimits { double min; double max; double max_delta; };
/*
 * 返回物理位置范围与单步可达范围的闭区间交集。
 * |current| 和 |limits| 均须有限且使用相同位置单位，满足
 * |limits.min <= limits.max| 及 |limits.max_delta >= 0|。
 * 输入不合法或不存在可表示的安全位置时抛出 std::runtime_error。
 */
ValueRange safe_position_range(double current, PositionLimits limits);
/*
 * 将有限目标 |goal| 裁剪到闭区间 |range|，保持物理单位不变。
 * 目标与上下限须使用相同单位，且满足 |range.min <= range.max|；
 * 输入不有限或上下限顺序不合法时抛出 std::runtime_error。
 */
double clamp_command(double goal, ValueRange range);
/*
 * 将目标 |goal| 裁剪到物理位置范围与单步可达范围的交集。
 * |goal|、|current| 和 |limits| 均须有限且使用相同位置单位，满足
 * |limits.min <= limits.max| 及 |limits.max_delta >= 0|。
 * 输入不合法或不存在可表示的安全位置时抛出 std::runtime_error。
 */
double ensure_safe_goal_position(double goal, double current, PositionLimits limits);
/*
 * 在写入任何执行器之前校验完整动作 |action|。
 * 键须与 |features| 一致，通道须为匹配的浮点标量类型且数值有限；
 * 不符合时抛出 std::invalid_argument。物理单位由调用方保证一致。
 */
void validate_action(const RobotAction& action, const FeatureMap& features);
}
