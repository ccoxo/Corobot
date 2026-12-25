#pragma once

#include "camera.hpp"
#include "control.hpp"
#include "robot.hpp"
#include "teleoperator.hpp"

#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace corobot {
/// 描述单个待实例化组件的注册类型、实例标识及 JSON 对象格式的参数载荷。
struct ComponentSpec {
    std::string type;
    std::string id;
    std::string params_json = "{}";
};

/// 管理机器人、主端、相机/传感器及控制器的工厂注册表，使调度入口与具体实现解耦。
/// 同一实例的注册与查询调用须由调用方串行化；默认全局注册表在进程启动阶段完成静态登记。
class DeviceRegistry {
public:
    using RobotFactory = std::function<std::unique_ptr<Robot>(const ComponentSpec&)>;
    using TeleoperatorFactory = std::function<std::unique_ptr<Teleoperator>(const ComponentSpec&)>;
    using CameraFactory = std::function<std::unique_ptr<Camera>(const ComponentSpec&)>;
    using ControlFactory = std::function<std::unique_ptr<Control>(
        const ComponentSpec&, const FeatureMap& source_features, const FeatureMap& target_features)>;

    /// 注册机器人工厂；|type| 为空、重复注册或工厂为空时抛出 std::invalid_argument。
    void register_robot(const std::string& type, RobotFactory factory);
    /// 注册主端工厂；|type| 为空、重复注册或工厂为空时抛出 std::invalid_argument。
    void register_teleoperator(const std::string& type, TeleoperatorFactory factory);
    /// 注册相机/传感器工厂；|type| 为空、重复注册或工厂为空时抛出 std::invalid_argument。
    void register_camera(const std::string& type, CameraFactory factory);
    /// 注册控制器工厂；|type| 为空、重复注册或工厂为空时抛出 std::invalid_argument。
    void register_control(const std::string& type, ControlFactory factory);

    /// 按 |spec.type| 创建机器人；未知类型抛出 std::invalid_argument，工厂返回空抛出 std::runtime_error。
    std::unique_ptr<Robot> create_robot(const ComponentSpec& spec) const;
    /// 按 |spec.type| 创建主端；未知类型抛出 std::invalid_argument，工厂返回空抛出 std::runtime_error。
    std::unique_ptr<Teleoperator> create_teleoperator(const ComponentSpec& spec) const;
    /// 按 |spec.type| 创建相机/传感器；未知类型抛出 std::invalid_argument，工厂返回空抛出 std::runtime_error。
    std::unique_ptr<Camera> create_camera(const ComponentSpec& spec) const;
    /// 按 |spec.type| 及主从通道 Schema 创建控制器；未知类型抛出 std::invalid_argument。
    std::unique_ptr<Control> create_control(
        const ComponentSpec& spec, const FeatureMap& source_features, const FeatureMap& target_features) const;

    /// 返回按字典序排列的已注册类型名称列表。
    std::vector<std::string> robot_types() const;
    std::vector<std::string> teleoperator_types() const;
    std::vector<std::string> camera_types() const;
    std::vector<std::string> control_types() const;

private:
    std::map<std::string, RobotFactory> robots_;
    std::map<std::string, TeleoperatorFactory> teleoperators_;
    std::map<std::string, CameraFactory> cameras_;
    std::map<std::string, ControlFactory> controls_;
};

/// 向指定 |registry| 注册内置通用控制器（|identity| 与 |channel_mapper|）。
void register_builtin_controls(DeviceRegistry& registry);

/// 返回进程级默认注册表，首次访问时自动注册内置通用控制器。
DeviceRegistry& default_registry();

/// 供设备实现模块在静态初始化阶段向默认注册表登记工厂的 RAII 辅助对象。
struct AutoRegister {
    explicit AutoRegister(const std::function<void(DeviceRegistry&)>& registrar)
    {
        registrar(default_registry());
    }
};
}
