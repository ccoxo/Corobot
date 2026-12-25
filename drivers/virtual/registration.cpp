#include "virtual_devices.hpp"

namespace {
// 静态初始化阶段自动向默认注册表登记内置虚拟设备，无需主入口包含具体设备头文件。
const corobot::AutoRegister kRegisterVirtualDevices(corobot::register_virtual_devices);
}
