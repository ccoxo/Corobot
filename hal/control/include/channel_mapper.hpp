#pragma once
#include "control.hpp"

namespace corobot {
/// 明确声明单个通道的名称、单位及 |target = source * scale + offset| 换算。
struct ChannelMapping {
    std::string source;
    std::string target;
    std::string source_unit;
    std::string target_unit;
    double scale;
    double offset;
};

/// 在构造时验证完整的一对一浮点通道映射，离线执行类型及单位检查。
class ChannelMapper final : public Control {
public:
    /// 保存 Schema 并验证映射；未知键、重复/缺失目标、单位或参数错误抛出 invalid_argument。
    ChannelMapper(FeatureMap source, FeatureMap target, std::vector<ChannelMapping> mappings);
    /// 按声明单位将 |action_in| 转为完整 |action_out|；非法输入或转换溢出抛出 std::invalid_argument。
    /// 例如比例为 0.01、偏置为 0 时，将 50 cm 转为 0.5 m，输出类型由目标 Schema 决定。
    RobotAction process(const TeleoperatorAction& action_in) override;
private:
    FeatureMap source_;
    FeatureMap target_;
    std::vector<ChannelMapping> mappings_;
};
}
