#pragma once

#include "registry.hpp"

namespace corobot {
/// 向 |registry| 注册无硬件确定性虚拟设备（机器人、主端及支持可选深度的相机），注册名均为 |virtual|。
void register_virtual_devices(DeviceRegistry& registry);
}
