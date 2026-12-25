#include "registry.hpp"
#include "ros2_nodes.hpp"

#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/utilities.hpp>

#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>

namespace {
void print_list(const char* label, const std::vector<std::string>& items)
{
    std::cout << label << ':';
    if (items.empty()) std::cout << " (none)";
    for (const auto& item : items) std::cout << ' ' << item;
    std::cout << '\n';
}
}

/// 原生 ROS 2 节点统一入口，完整透传 |--ros-args| 参数与话题重映射。
int main(int argc, char** argv)
{
    using namespace corobot;
    using namespace corobot::ros2;
    try {
        const auto args = rclcpp::remove_ros_arguments(argc, argv);
        if (args.size() < 2 || args[1] == "-h" || args[1] == "--help") {
            std::cout << "Usage: " << (argc > 0 ? argv[0] : "corobot_ros2_node")
                      << " <list|control|robot|teleop|camera> [--ros-args ...]\n";
            return 0;
        }
        const std::string& mode = args[1];
        if (mode == "list") {
            const auto& reg = default_registry();
            print_list("robots", reg.robot_types());
            print_list("teleoperators", reg.teleoperator_types());
            print_list("cameras", reg.camera_types());
            print_list("controls", reg.control_types());
            return 0;
        }

        rclcpp::init(argc, argv);
        std::shared_ptr<rclcpp::Node> node;
        if (mode == "control") node = std::make_shared<ControlNode>();
        else if (mode == "robot") node = std::make_shared<RobotBridgeNode>();
        else if (mode == "teleop") node = std::make_shared<TeleopBridgeNode>();
        else if (mode == "camera") node = std::make_shared<CameraBridgeNode>();
        else {
            rclcpp::shutdown();
            throw std::invalid_argument("Unknown mode: " + mode);
        }
        rclcpp::executors::SingleThreadedExecutor executor;
        executor.add_node(node);
        executor.spin();
        if (rclcpp::ok()) rclcpp::shutdown();
        return 0;
    } catch (const std::exception& error) {
        if (rclcpp::ok()) rclcpp::shutdown();
        std::cerr << "Error: " << error.what() << '\n';
        return 1;
    }
}
