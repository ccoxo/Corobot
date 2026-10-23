#pragma once
#include "teleoperator_types.hpp"

namespace corobot {
/// 将主端动作处理为机器人目标动作；同一实例由调用方串行访问。
class Control {
public:
    /// 支持通过基类释放具体控制器。
    virtual ~Control() = default;
    /// 按子类声明的通道、类型和单位处理 |action_in|，按值返回完整有限的 |action_out|。
    /// 不修改输入或访问设备；例如 |auto action_out = control.process(action_in)|。
    /// 非法输入抛出 std::invalid_argument；处理失败传播异常，不返回旧动作或局部结果。
    virtual RobotAction process(const TeleoperatorAction& action_in) = 0;
};
}
