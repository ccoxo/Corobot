/* 提供机器人契约测试使用的设备状态、故障开关及最小具体子类。 */
#pragma once
#include "corobot/robot.hpp"
#include <memory>

namespace corobot::test {
struct FakeConfig final : RobotConfig {
    bool needs_calibration = true;
};
struct Device {
    int resources = 0, stops = 0, calibrations = 0, configurations = 0, writes = 0;
    bool online = true, sample_available = true, position_available = true;
    bool fail_calibration = false, fail_configuration = false, fail_second_write = false;
    double position = 1.0;
    RobotAction sent;
};

/*
 * 用单个连接和两个位置通道演示 |Robot| 契约，支持设备故障注入。
 * 接口遵循基类契约，实例与引用的设备须串行访问。
 */
class FakeRobot final : public Robot {
public:
    using config_class = FakeConfig;
    /*
     * 基础配置遵循 |Robot| 构造契约；需要标定时加载已有文件，加载失败直接报错。
     * |device| 的生命周期须覆盖机器人实例，构造期间不建立设备连接。
     */
    FakeRobot(const FakeConfig& config, Device& device)
        : Robot(config, "fake_robot", true), config_(config), device_(device) {
        if (config_.needs_calibration && std::filesystem::is_regular_file(calibration_fpath()))
            load_calibration();
    }
    /* 在连接成员析构前安全断开。 */
    ~FakeRobot() noexcept override { disconnect(); }
    void connect(bool calibrate = true) override;
    void disconnect() noexcept override;
    bool is_connected() const noexcept override { return ready_; }
    bool is_calibrated() const noexcept override;
    void calibrate() override;
    void configure() override;
    RobotObservation get_observation() override;
    RobotAction send_action(const RobotAction& action) override;
    FeatureMap observation_features() const override;
    FeatureMap action_features() const override;

    /* 仅向测试开放持久化方法和标定表，便于验证文件内容及故障恢复。 */
    using Robot::load_calibration;
    using Robot::save_calibration;
    MotorCalibrationMap& table() { return calibration_; }
    /*
     * 生成夹爪和肩关节的双精度位置动作，目标均为 |position|，单位为弧度。
     * 目标合法性由动作入口校验。
     */
    static RobotAction action(double position = 1.5) {
        return {{"gripper.pos", position}, {"shoulder_pan.pos", position}};
    }
private:
    /* 通过 RAII 记录连接资源的获取和释放。 */
    struct Connection {
        explicit Connection(Device& device) : device(device) { ++device.resources; }
        ~Connection() { --device.resources; }
        Device& device;
    };
    void check_link();
    const FakeConfig config_;
    Device& device_;
    std::unique_ptr<Connection> connection_;
    bool ready_ = false, calibration_valid_ = true;
};
}
