#include "registry.hpp"
#include "ros2_nodes.hpp"
#include "virtual_devices.hpp"

#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/utilities.hpp>

#include <chrono>
#include <cmath>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
using namespace corobot;
using namespace corobot::ros2;
using namespace std::chrono_literals;

void check(bool ok, const char* msg) { if (!ok) throw std::runtime_error(msg); }

void run_tests()
{
    DeviceRegistry registry;
    register_builtin_controls(registry);
    register_virtual_devices(registry);

    auto ctx = std::make_shared<rclcpp::Context>();
    rclcpp::InitOptions init_opts;
    init_opts.shutdown_on_signal = false;
    init_opts.set_domain_id(91);
    ctx->init(0, nullptr, init_opts);

    auto opts = [&](const std::vector<std::string>& args) {
        rclcpp::NodeOptions o;
        o.context(ctx);
        o.use_intra_process_comms(true);
        if (!args.empty()) o.arguments(args);
        return o;
    };

    auto teleop_o = opts({"--ros-args", "-r", "joint_states:=/t/leader/joint_states"});
    teleop_o.append_parameter_override("publish_rate_hz", 100.0);
    teleop_o.append_parameter_override(
        "driver_params_json", std::string(R"({"channels":[{"name":"arm","unit":"rad","offset":0.25,"amplitude":0.0,"step":0.0}]})"));

    auto robot_o = opts({"--ros-args", "-r", "joint_states:=/t/follower/joint_states", "-r", "joint_commands:=/t/follower/joint_commands"});
    robot_o.append_parameter_override("publish_rate_hz", 100.0);
    robot_o.append_parameter_override(
        "driver_params_json", std::string(R"({"channels":[{"name":"arm","unit":"rad","min":-1.5,"max":1.5,"max_delta":0.2,"initial":0.0}]})"));

    auto cam_o = opts({});
    cam_o.append_parameter_override("publish_rate_hz", 50.0);
    cam_o.append_parameter_override("driver_params_json", std::string(R"({"width":16,"height":12,"use_depth":true})"));

    auto ctrl_o = opts({"--ros-args", "-r", "leader/joint_states:=/t/leader/joint_states",
                        "-r", "follower/joint_states:=/t/follower/joint_states",
                        "-r", "follower/joint_commands:=/t/follower/joint_commands"});
    ctrl_o.append_parameter_override("channels", std::vector<std::string>{"arm"});
    ctrl_o.append_parameter_override("rate_hz", 100.0);
    ctrl_o.append_parameter_override("max_delta", 0.05);

    auto teleop = std::make_shared<TeleopBridgeNode>(teleop_o, registry, "t_teleop");
    auto robot = std::make_shared<RobotBridgeNode>(robot_o, registry, "t_robot");
    auto cam = std::make_shared<CameraBridgeNode>(cam_o, registry, "t_cam");
    auto ctrl = std::make_shared<ControlNode>(ctrl_o, registry, "t_ctrl");
    auto obs = std::make_shared<rclcpp::Node>("t_obs", opts({}));

    int rgb_n = 0, depth_n = 0;
    double first_cmd = 0.0;
    bool got_cmd = false;
    const rclcpp::QoS qos(rclcpp::KeepLast(8));
    auto rgb_sub = obs->create_subscription<sensor_msgs::msg::Image>("image_raw", qos,
        [&](sensor_msgs::msg::Image::ConstSharedPtr m) {
            check(m->width == 16 && m->height == 12 && m->encoding == "rgb8", "Color mismatch");
            ++rgb_n;
        });
    auto depth_sub = obs->create_subscription<sensor_msgs::msg::Image>("depth/image_raw", qos,
        [&](sensor_msgs::msg::Image::ConstSharedPtr m) {
            check(m->width == 16 && m->height == 12 && m->encoding == "32FC1", "Depth mismatch");
            ++depth_n;
        });
    auto cmd_sub = obs->create_subscription<sensor_msgs::msg::JointState>("/t/follower/joint_commands", qos,
        [&](sensor_msgs::msg::JointState::ConstSharedPtr m) {
            if (!got_cmd && m->position.size() == 1) { first_cmd = m->position[0]; got_cmd = true; }
        });
    auto cfg_cli = obs->create_client<std_srvs::srv::Trigger>("configure");

    rclcpp::ExecutorOptions eo;
    eo.context = ctx;
    rclcpp::executors::SingleThreadedExecutor exec(eo);
    for (const auto& n : std::vector<rclcpp::Node::SharedPtr>{teleop, robot, cam, ctrl, obs}) exec.add_node(n);

    check(cfg_cli->wait_for_service(2s), "Configure service unavailable");
    auto fut = cfg_cli->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    bool srv_ok = false, done = false;
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (std::chrono::steady_clock::now() < deadline) {
        exec.spin_some(5ms);
        if (!srv_ok && fut.wait_for(0s) == std::future_status::ready) {
            check(fut.get()->success, "Configure service failed");
            srv_ok = true;
        }
        const auto pos = ctrl->last_follower_positions();
        if (srv_ok && ctrl->published_cycles() >= 8 && pos.size() == 1 &&
            std::abs(pos[0] - 0.25) < 1e-6 && rgb_n >= 2 && depth_n >= 2) {
            done = true;
            break;
        }
    }
    check(done && got_cmd && std::abs(first_cmd - 0.05) < 1e-9, "ROS 2 integration check failed");
    ctx->shutdown("done");
}
}

int main()
{
    try {
        run_tests();
        std::cout << "PASS ros2_nodes\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
