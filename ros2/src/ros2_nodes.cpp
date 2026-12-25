#include "ros2_nodes.hpp"

#include <rclcpp/utilities.hpp>

#include <cmath>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <map>
#include <set>
#include <stdexcept>
#include <utility>

namespace corobot::ros2 {
namespace {
constexpr const char* kPos = ".pos";

std::chrono::nanoseconds period_from_hz(double hz)
{
    if (!std::isfinite(hz) || hz <= 0.0) throw std::invalid_argument("Rate must be finite and positive");
    return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(1.0 / hz));
}

ComponentSpec declare_driver_spec(rclcpp::Node& node, const std::string& default_suffix)
{
    const auto type = node.declare_parameter<std::string>("driver_type", "virtual");
    const auto id = node.declare_parameter<std::string>("driver_id", "");
    const auto params = node.declare_parameter<std::string>("driver_params_json", "{}");
    return {type, id.empty() ? type + "_" + default_suffix : id, params};
}

std::vector<std::string> pos_joint_names(const FeatureMap& features)
{
    std::vector<std::string> names;
    for (const auto& [key, _] : features) {
        if (key.size() > 4 && key.compare(key.size() - 4, 4, kPos) == 0) {
            names.push_back(key.substr(0, key.size() - 4));
        }
    }
    if (names.empty()) throw std::invalid_argument("Driver must expose at least one '<joint>.pos' channel");
    return names;
}

bool extract_positions(const sensor_msgs::msg::JointState& msg,
                       const std::vector<std::string>& names,
                       std::vector<double>& out)
{
    if (msg.name.size() != msg.position.size()) return false;
    std::map<std::string, std::size_t> by_name;
    for (std::size_t i = 0; i < msg.name.size(); ++i) {
        if (!by_name.emplace(msg.name[i], i).second) return false;
    }
    std::vector<double> values(names.size());
    for (std::size_t i = 0; i < names.size(); ++i) {
        const auto it = by_name.find(names[i]);
        if (it == by_name.end() || !std::isfinite(msg.position[it->second])) return false;
        values[i] = msg.position[it->second];
    }
    out = std::move(values);
    return true;
}

std::unique_ptr<sensor_msgs::msg::Image> to_image_msg(const ImageFrame& frame,
                                                      const rclcpp::Time& stamp,
                                                      const std::string& frame_id,
                                                      const std::string& encoding,
                                                      std::size_t bpp)
{
    auto msg = std::make_unique<sensor_msgs::msg::Image>();
    msg->header.stamp = stamp;
    msg->header.frame_id = frame_id;
    msg->height = static_cast<std::uint32_t>(frame.shape[0]);
    msg->width = static_cast<std::uint32_t>(frame.shape[1]);
    msg->encoding = encoding;
    msg->is_bigendian = 0U;
    msg->step = static_cast<std::uint32_t>(frame.shape[1] * bpp);
    msg->data.resize(frame.data.size());
    if (!frame.data.empty()) std::memcpy(msg->data.data(), frame.data.data(), frame.data.size());
    return msg;
}
}

RobotBridgeNode::RobotBridgeNode(const rclcpp::NodeOptions& options,
                                 const DeviceRegistry& registry,
                                 const std::string& node_name)
    : rclcpp::Node(node_name, options)
{
    robot_ = registry.create_robot(declare_driver_spec(*this, "robot"));
    const auto rate_hz = declare_parameter<double>("publish_rate_hz", 50.0);
    const auto calibrate = declare_parameter<bool>("calibrate_on_start", true);
    action_features_ = robot_->action_features();
    joint_names_ = pos_joint_names(action_features_);
    robot_->connect(calibrate);

    const rclcpp::QoS qos(rclcpp::KeepLast(8));
    state_pub_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", qos);
    command_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "joint_commands", qos,
        [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) { on_command(std::move(msg)); });
    auto make_trigger = [this](const char* name, auto fn) {
        return create_service<std_srvs::srv::Trigger>(
            name, [this, fn](const std_srvs::srv::Trigger::Request::SharedPtr,
                             std_srvs::srv::Trigger::Response::SharedPtr resp) {
                try {
                    fn();
                    resp->success = true;
                } catch (const std::exception& e) {
                    resp->success = false;
                    resp->message = e.what();
                }
            });
    };
    configure_srv_ = make_trigger("configure", [this] { robot_->configure(); });
    calibrate_srv_ = make_trigger("calibrate", [this] { robot_->calibrate(); });
    timer_ = create_wall_timer(period_from_hz(rate_hz), [this] { publish_observation(); });
}

RobotBridgeNode::~RobotBridgeNode() noexcept
{
    timer_.reset();
    command_sub_.reset();
    if (robot_) robot_->disconnect();
}

void RobotBridgeNode::on_command(sensor_msgs::msg::JointState::ConstSharedPtr msg)
{
    std::vector<double> values;
    if (!extract_positions(*msg, joint_names_, values)) return;
    RobotAction action;
    for (std::size_t i = 0; i < joint_names_.size(); ++i) {
        const auto key = joint_names_[i] + kPos;
        if (action_features_.at(key).dtype == ScalarType::Float32) {
            action.emplace(key, static_cast<float>(values[i]));
        } else {
            action.emplace(key, values[i]);
        }
    }
    try {
        (void)robot_->send_action(action);
    } catch (const std::exception& error) {
        RCLCPP_ERROR(get_logger(), "send_action failed: %s", error.what());
    }
}

void RobotBridgeNode::publish_observation()
{
    try {
        const auto obs = robot_->get_observation();
        auto msg = std::make_unique<sensor_msgs::msg::JointState>();
        msg->header.stamp = now();
        msg->name = joint_names_;
        msg->position.resize(joint_names_.size());
        msg->velocity.resize(joint_names_.size(), 0.0);
        bool has_vel = false;
        for (std::size_t i = 0; i < joint_names_.size(); ++i) {
            const auto& pos = obs.at(joint_names_[i] + kPos);
            msg->position[i] = std::holds_alternative<double>(pos)
                ? std::get<double>(pos) : static_cast<double>(std::get<float>(pos));
            if (const auto it = obs.find(joint_names_[i] + ".vel"); it != obs.end()) {
                has_vel = true;
                msg->velocity[i] = std::holds_alternative<double>(it->second)
                    ? std::get<double>(it->second) : static_cast<double>(std::get<float>(it->second));
            }
        }
        if (!has_vel) msg->velocity.clear();
        state_pub_->publish(std::move(msg));
    } catch (const std::exception& error) {
        RCLCPP_ERROR(get_logger(), "get_observation failed: %s", error.what());
    }
}

TeleopBridgeNode::TeleopBridgeNode(const rclcpp::NodeOptions& options,
                                   const DeviceRegistry& registry,
                                   const std::string& node_name)
    : rclcpp::Node(node_name, options)
{
    teleop_ = registry.create_teleoperator(declare_driver_spec(*this, "teleop"));
    const auto rate_hz = declare_parameter<double>("publish_rate_hz", 50.0);
    const auto calibrate = declare_parameter<bool>("calibrate_on_start", true);
    joint_names_ = pos_joint_names(teleop_->action_features());
    teleop_->connect(calibrate);
    state_pub_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", rclcpp::QoS(rclcpp::KeepLast(8)));
    timer_ = create_wall_timer(period_from_hz(rate_hz), [this] { publish_action(); });
}

TeleopBridgeNode::~TeleopBridgeNode() noexcept
{
    timer_.reset();
    if (teleop_) teleop_->disconnect();
}

void TeleopBridgeNode::publish_action()
{
    try {
        const auto action = teleop_->get_action();
        auto msg = std::make_unique<sensor_msgs::msg::JointState>();
        msg->header.stamp = now();
        msg->name = joint_names_;
        msg->position.resize(joint_names_.size());
        for (std::size_t i = 0; i < joint_names_.size(); ++i) {
            msg->position[i] = std::visit([](auto s) { return static_cast<double>(s); },
                                          action.at(joint_names_[i] + kPos));
        }
        state_pub_->publish(std::move(msg));
    } catch (const std::exception& error) {
        RCLCPP_ERROR(get_logger(), "get_action failed: %s", error.what());
    }
}

CameraBridgeNode::CameraBridgeNode(const rclcpp::NodeOptions& options,
                                   const DeviceRegistry& registry,
                                   const std::string& node_name)
    : rclcpp::Node(node_name, options)
{
    camera_ = registry.create_camera(declare_driver_spec(*this, "cam"));
    const auto rate_hz = declare_parameter<double>("publish_rate_hz", 30.0);
    const auto warmup = declare_parameter<bool>("warmup_on_start", true);
    frame_id_ = declare_parameter<std::string>("frame_id", "camera_link");
    camera_->connect(warmup);

    const rclcpp::QoS qos(rclcpp::KeepLast(4));
    color_pub_ = create_publisher<sensor_msgs::msg::Image>("image_raw", qos);
    if (auto* depth = dynamic_cast<DepthCamera*>(camera_.get()); depth && depth->use_depth()) {
        depth_camera_ = depth;
        depth_pub_ = create_publisher<sensor_msgs::msg::Image>("depth/image_raw", qos);
    }
    timer_ = create_wall_timer(period_from_hz(rate_hz), [this] { publish_frames(); });
}

CameraBridgeNode::~CameraBridgeNode() noexcept
{
    timer_.reset();
    if (camera_) camera_->disconnect();
}

void CameraBridgeNode::publish_frames()
{
    try {
        const auto stamp = now();
        const std::string encoding = camera_->color_mode() == ColorMode::RGB ? "rgb8" : "bgr8";
        color_pub_->publish(to_image_msg(camera_->read(), stamp, frame_id_, encoding, 3U));
        if (depth_camera_) {
            depth_pub_->publish(to_image_msg(depth_camera_->read_latest_depth(), stamp, frame_id_, "32FC1", sizeof(float)));
        }
    } catch (const std::exception& error) {
        RCLCPP_ERROR(get_logger(), "Camera capture failed: %s", error.what());
    }
}

ControlNode::ControlNode(const rclcpp::NodeOptions& options,
                         const DeviceRegistry& registry,
                         const std::string& node_name)
    : rclcpp::Node(node_name, options)
{
    const auto control_type = declare_parameter<std::string>("control_type", "identity");
    const auto control_params = declare_parameter<std::string>("control_params_json", "{}");
    channels_ = declare_parameter<std::vector<std::string>>("channels", {"joint_0", "joint_1"});
    const auto unit = declare_parameter<std::string>("unit", "rad");
    const auto rate_hz = declare_parameter<double>("rate_hz", 50.0);
    limits_ = {declare_parameter<double>("min_position", -3.15),
               declare_parameter<double>("max_position", 3.15),
               declare_parameter<double>("max_delta", 0.05)};
    const auto timeout_ms = declare_parameter<std::int64_t>("state_timeout_ms", 5000);
    const auto max_cycles = declare_parameter<std::int64_t>("max_cycles", 0);
    print_telemetry_ = declare_parameter<bool>("print_telemetry", false);

    if (channels_.empty() || (unit != "rad" && unit != "m") || timeout_ms <= 0 || max_cycles < 0 ||
        !std::isfinite(limits_.min) || !std::isfinite(limits_.max) || !std::isfinite(limits_.max_delta) ||
        limits_.min > limits_.max || limits_.max_delta < 0.0) {
        throw std::invalid_argument("Invalid ControlNode parameters");
    }
    std::set<std::string> unique;
    FeatureMap features;
    for (const auto& ch : channels_) {
        if (ch.empty() || !unique.insert(ch).second) throw std::invalid_argument("Invalid control channel: " + ch);
        features.emplace(ch + kPos, FeatureSpec{ScalarType::Float64, {}, unit});
    }

    state_timeout_ = std::chrono::milliseconds(timeout_ms);
    max_cycles_ = static_cast<std::uint64_t>(max_cycles);
    control_ = registry.create_control(ComponentSpec{control_type, "", control_params}, features, features);

    const rclcpp::QoS qos(rclcpp::KeepLast(8));
    leader_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "leader/joint_states", qos, [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) {
            if (extract_positions(*msg, channels_, leader_pos_)) {
                have_leader_ = true;
                last_leader_ = std::chrono::steady_clock::now();
            }
        });
    follower_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "follower/joint_states", qos, [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) {
            if (extract_positions(*msg, channels_, follower_pos_)) {
                have_follower_ = true;
                last_follower_ = std::chrono::steady_clock::now();
            }
        });
    command_pub_ = create_publisher<sensor_msgs::msg::JointState>("follower/joint_commands", qos);
    start_time_ = std::chrono::steady_clock::now();
    timer_ = create_wall_timer(period_from_hz(rate_hz), [this] { on_timer(); });
}

std::uint64_t ControlNode::published_cycles() const noexcept { return published_cycles_; }
std::vector<double> ControlNode::last_follower_positions() const { return follower_pos_; }

void ControlNode::on_timer()
{
    if (!have_leader_ || !have_follower_) return;
    const auto now_mono = std::chrono::steady_clock::now();
    if (now_mono - last_leader_ > state_timeout_ || now_mono - last_follower_ > state_timeout_) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Leader/follower JointState stale");
        return;
    }

    TeleoperatorAction action_in;
    for (std::size_t i = 0; i < channels_.size(); ++i) action_in.emplace(channels_[i] + kPos, leader_pos_[i]);
    const auto action_out = control_->process(action_in);

    auto cmd = std::make_unique<sensor_msgs::msg::JointState>();
    cmd->header.stamp = now();
    cmd->name = channels_;
    cmd->position.resize(channels_.size());
    for (std::size_t i = 0; i < channels_.size(); ++i) {
        cmd->position[i] = ensure_safe_goal_position(
            std::get<double>(action_out.at(channels_[i] + kPos)), follower_pos_[i], limits_);
    }
    if (print_telemetry_) {
        const double elapsed = std::chrono::duration<double>(now_mono - start_time_).count();
        std::cout << std::fixed << std::setprecision(4) << "cycle=" << published_cycles_ << " t=" << elapsed << 's';
        for (std::size_t i = 0; i < channels_.size(); ++i) std::cout << ' ' << channels_[i] << ".pos=" << follower_pos_[i];
        std::cout << '\n' << std::flush;
    }

    command_pub_->publish(std::move(cmd));
    ++published_cycles_;
    if (max_cycles_ > 0 && published_cycles_ >= max_cycles_) {
        std::cout << "Completed " << published_cycles_ << " cycles\n" << std::flush;
        rclcpp::shutdown(get_node_base_interface()->get_context(), "max_cycles reached");
    }
}
}
