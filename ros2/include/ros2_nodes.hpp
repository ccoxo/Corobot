#pragma once

#include "camera.hpp"
#include "control.hpp"
#include "registry.hpp"
#include "robot.hpp"
#include "safety.hpp"
#include "teleoperator.hpp"

#include <rclcpp/node.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace corobot::ros2 {
/// 原生 ROS 2 机器人桥接节点：托管任意 |corobot::Robot| 驱动。
/// 发布 |joint_states|、订阅 |joint_commands|，并提供 |configure| 与 |calibrate| 服务。
class RobotBridgeNode final : public rclcpp::Node {
public:
    explicit RobotBridgeNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions(),
                             const DeviceRegistry& registry = default_registry(),
                             const std::string& node_name = "corobot_robot_bridge");
    ~RobotBridgeNode() noexcept override;

private:
    void on_command(sensor_msgs::msg::JointState::ConstSharedPtr msg);
    void publish_observation();

    std::unique_ptr<Robot> robot_;
    FeatureMap action_features_;
    std::vector<std::string> joint_names_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr state_pub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr command_sub_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr configure_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr calibrate_srv_;
    rclcpp::TimerBase::SharedPtr timer_;
};

/// 原生 ROS 2 主端桥接节点：托管任意 |corobot::Teleoperator|，发布 |joint_states|。
class TeleopBridgeNode final : public rclcpp::Node {
public:
    explicit TeleopBridgeNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions(),
                              const DeviceRegistry& registry = default_registry(),
                              const std::string& node_name = "corobot_teleop_bridge");
    ~TeleopBridgeNode() noexcept override;

private:
    void publish_action();

    std::unique_ptr<Teleoperator> teleop_;
    std::vector<std::string> joint_names_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr state_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

/// 原生 ROS 2 相机桥接节点：按独立帧率发布 |image_raw|，启用深度时同步发布 |depth/image_raw|。
class CameraBridgeNode final : public rclcpp::Node {
public:
    explicit CameraBridgeNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions(),
                              const DeviceRegistry& registry = default_registry(),
                              const std::string& node_name = "corobot_camera_bridge");
    ~CameraBridgeNode() noexcept override;

private:
    void publish_frames();

    std::unique_ptr<Camera> camera_;
    DepthCamera* depth_camera_ = nullptr;
    std::string frame_id_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr color_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr depth_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

/// 原生 ROS 2 主从控制节点：托管任意 |corobot::Control|，订阅主/从 |joint_states| 并发布限幅后的 |follower/joint_commands|。
class ControlNode final : public rclcpp::Node {
public:
    explicit ControlNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions(),
                         const DeviceRegistry& registry = default_registry(),
                         const std::string& node_name = "corobot_control_node");

    std::uint64_t published_cycles() const noexcept;
    std::vector<double> last_follower_positions() const;

private:
    void on_timer();

    std::vector<std::string> channels_;
    PositionLimits limits_{-3.15, 3.15, 0.05};
    std::chrono::milliseconds state_timeout_{5000};
    std::uint64_t max_cycles_ = 0;
    std::uint64_t published_cycles_ = 0;
    bool print_telemetry_ = false;
    bool have_leader_ = false;
    bool have_follower_ = false;
    std::vector<double> leader_pos_;
    std::vector<double> follower_pos_;
    std::chrono::steady_clock::time_point last_leader_{};
    std::chrono::steady_clock::time_point last_follower_{};
    std::chrono::steady_clock::time_point start_time_{};
    std::unique_ptr<Control> control_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr leader_sub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr follower_sub_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr command_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};
}
