#pragma once
#include <filesystem>
#include <string>

namespace corobot {
/// 主端基础配置，具体设备可继承扩展；构造期间不得并发修改配置。
struct TeleoperatorConfig {
    /// 支持通过基础配置指针销毁具体配置。
    virtual ~TeleoperatorConfig() = default;
    std::string id; // 非空实例标识，须为安全文件名组件。
    /// 与 Robot 默认目录隔离，避免相同类型和 id 的主从端覆盖彼此标定。
    std::filesystem::path calibration_dir = "calibration/teleoperators";
};
}
