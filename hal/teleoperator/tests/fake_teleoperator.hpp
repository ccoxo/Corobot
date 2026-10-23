// 提供主端契约测试的最小设备与适配器，不模拟真实总线或控制循环。
#pragma once
#include "teleoperator.hpp"
#include <memory>

namespace corobot::test {
struct FakeTeleoperatorConfig final : TeleoperatorConfig {
    bool requires_calibration = true;
    // 使用稳定测试身份，避免生命周期用例重复填写无关配置。
    FakeTeleoperatorConfig() { id = "leader_01"; }
};

struct TeleoperatorDevice {
    int resources = 0, releases = 0, stops = 0, stop_failures = 0;
    int calibrations = 0, configurations = 0, reads = 0, writes = 0;
    bool online = true, sample_available = true, safe_reference = true;
    bool fail_open = false, fail_calibration = false, fail_configuration = false;
    bool fail_stop = false, fail_second_write = false;
    bool torque_enabled = true, feedback_enabled = false;
    std::vector<std::string> events;
    std::vector<bool> initialization_ready;
    TeleoperatorAction sample{{"gripper.pos", 0.5f}, {"shoulder_pan.pos", 1.0}};
    TeleoperatorFeedback sent;
};

// 演示有标定和双通道反馈的主手契约，状态及故障均由测试设备提供。
// 实例及引用的设备须串行访问，设备的生命周期必须覆盖适配器。
class FakeTeleoperator final : public Teleoperator {
public:
    using config_class = FakeTeleoperatorConfig;
    // 保存 |device| 引用，|config.requires_calibration| 决定配置是否需要有效标定。
    // 构造不访问硬件或加载文件；例如构造后 |is_connected()| 返回 false。
    FakeTeleoperator(const FakeTeleoperatorConfig& config, TeleoperatorDevice& device)
        : Teleoperator(config, "fake_teleoperator"), device_(device),
          requires_calibration_(config.requires_calibration) {}
    // 在通信成员析构前完成安全断开。
    ~FakeTeleoperator() noexcept override { disconnect(); }
    // 获取通信资源，按需标定并关闭力矩；失败时清理并传播运行时异常。
    void connect(bool calibrate = true) override;
    // 尝试关闭反馈并释放资源；失败计数保留供测试验证，不抛异常。
    void disconnect() noexcept override;
    // 返回完成配置后的就绪状态。
    bool is_connected() const noexcept override { return ready_; }
    // 返回此次设备标定的有效性。
    bool is_calibrated() const noexcept override;
    // 在底层通信可用时记录零位；故障时使标定无效并清理连接。
    void calibrate() override;
    // 配置人工拖动模式；缺少必要标定或通信资源时抛出运行时异常。
    void configure() override;
    // 返回包含 float32 夹爪与 float64 肩关节位置的描述，单位为 rad。
    FeatureMap action_features() const override;
    // 返回 float64 力反馈（N）及 float32 无量纲振动强度的描述。
    FeatureMap feedback_features() const override;
    // 读取完整动作快照；缺失、无效或不可用的采样抛出运行时异常。
    TeleoperatorAction get_action() override;
    // 校验完整输入后限幅写入；非法输入抛出参数异常，硬件失败清理并抛出运行时异常。
    void send_feedback(const TeleoperatorFeedback& feedback) override;

    // 仅向契约测试开放显式持久化与标定表，生产适配器自行选择使用时机。
    using Teleoperator::load_calibration;
    using Teleoperator::save_calibration;
    // 返回内存表以注入设备不适配参数及验证失败保护。
    MotorCalibrationMap& table() { return calibration_; }

private:
    // 用析构计数验证失败路径也释放已取得的通信资源。
    struct Connection {
        // 获取测试资源计数，不执行真实通信。
        explicit Connection(TeleoperatorDevice& device) : device(device) { ++device.resources; }
        // 记录释放，便于识别泄漏及重复清理。
        ~Connection() { --device.resources; ++device.releases; }
        TeleoperatorDevice& device;
    };
    // 检查模拟物理链路；断链时清理并抛出 std::runtime_error。
    void check_link();
    TeleoperatorDevice& device_;
    const bool requires_calibration_;
    std::unique_ptr<Connection> connection_;
    bool ready_ = false, calibration_valid_ = true;
};

// 以单个浮点按键动作验证默认标定和空反馈能力；实例须串行访问。
class InputOnlyTeleoperator final : public Teleoperator {
public:
    using config_class = TeleoperatorConfig;
    // 构造离线输入设备，不执行硬件访问。
    explicit InputOnlyTeleoperator(const TeleoperatorConfig& config) : Teleoperator(config, "input_only") {}
    // 在成员销毁前断开输入通道。
    ~InputOnlyTeleoperator() noexcept override { disconnect(); }
    // 返回无量纲的 float32 按键动作描述。
    FeatureMap action_features() const override;
    // 返回空表，明确不支持反向反馈。
    FeatureMap feedback_features() const override { return {}; }
    // 返回输入通道的就绪状态。
    bool is_connected() const noexcept override { return ready_; }
    // 演示继承默认标定的连接流程，重复调用无副作用。
    void connect(bool calibrate = true) override;
    // 释放输入通道，重复调用无副作用。
    void disconnect() noexcept override { ready_ = false; opened_ = false; }
    // 无额外参数；缺少底层通道时抛出 std::runtime_error。
    void configure() override;
    // 返回未按下状态；未连接时抛出 std::runtime_error。
    TeleoperatorAction get_action() override;
    // 就绪时仅接受空反馈；非空参数抛出 std::invalid_argument。
    void send_feedback(const TeleoperatorFeedback& feedback) override;
private:
    bool opened_ = false, ready_ = false;
};
}
