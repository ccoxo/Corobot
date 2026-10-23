#pragma once
#include "control.hpp"
#include "robot.hpp"
#include "teleoperator.hpp"

#include <functional>

namespace corobot::examples {
/// 保留本周期请求目标、远端确认目标和实测观测三种不同含义的数据。
struct CycleResult {
    RobotAction requested;
    RobotAction accepted;
    RobotObservation observation;
};

/// 引用外部设备并管理本次建立的连接；所有调用由调用方串行化。
class TeleoperationSession {
public:
    /// 显式注入推进操作；空函数抛出 invalid_argument，不提供隐式空推进。
    TeleoperationSession(Teleoperator& leader, Robot& follower, Control& control,
                         std::function<void()> advance);
    /// 按从端、主端顺序释放本次建立的连接。
    ~TeleoperationSession() noexcept;
    TeleoperationSession(const TeleoperationSession&) = delete;
    TeleoperationSession& operator=(const TeleoperationSession&) = delete;
    /// 连接主端和从端；失败清理本次连接并传播异常，重复启动无副作用。
    void start();
    /// 按采样、映射、动作确认、推进、观测顺序执行，失败停止会话并传播异常。
    /// 例如一次 |cycle()| 仅在推进成功后返回本周期观测。
    CycleResult cycle();
    /// 停止周期调度并断开本次连接，幂等且不抛异常。
    void stop() noexcept;
private:
    Teleoperator& leader_;
    Robot& follower_;
    Control& control_;
    std::function<void()> advance_;
    bool active_ = false;
    bool own_leader_ = false;
    bool own_follower_ = false;
};

/// 将控制周期（秒）换算为正整数物理步数；不兼容或溢出抛出 invalid_argument。
/// 例如 |control_steps(0.01, 0.001)| 返回 10，不静默舍入非整数比值。
std::uint32_t control_steps(double period, double timestep);
}
