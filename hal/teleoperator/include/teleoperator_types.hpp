// 复用机器人浮点字典，使主端动作可直接交给具有相同通道语义的从端。
#pragma once
#include "robot_types.hpp"

namespace corobot {
using TeleoperatorAction = RobotAction;
/// 反馈与动作仅有语义区别，具体通道和单位由各自特征描述约束。
using TeleoperatorFeedback = RobotAction;
}
