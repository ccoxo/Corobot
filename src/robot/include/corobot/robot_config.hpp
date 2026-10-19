#pragma once
#include <filesystem>
#include <string>

namespace corobot {
/*
 * 机器人基础配置，具体硬件可继承并扩展连接参数。
 * 构造机器人期间不得并发修改配置。
 */
struct RobotConfig {
    virtual ~RobotConfig() = default;
    std::string id; /* 实例标识，须为非空文件名组件。 */
    std::filesystem::path calibration_dir = "calibration"; /* 标定根目录，空路径采用默认值。 */
};
}
