#pragma once
#include "robot_types.hpp"
#include <stdexcept>
#include <string>

namespace corobot {
/// 描述当前后端发现的设备；标识不保证跨重启稳定或后续一定能打开。
struct CameraDeviceInfo {
    std::string camera_type; // 非空后端类型。
    std::string id; // 非空、后端内可用于选择设备的标识。
    std::string name; // 未知时为空。
};

/// 表示等不到未消费新帧或缓存帧已过期，单次超时不代表设备断链。
class CameraTimeout : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};
}
