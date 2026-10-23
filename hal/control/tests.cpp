#include "channel_mapper.hpp"
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <type_traits>

using namespace corobot;

static_assert(std::is_abstract_v<Control>);
static_assert(std::has_virtual_destructor_v<Control>);

// 保留 Release 构建中的测试断言，失败时直接报告契约。
void check(bool value, const char* message)
{
    if (!value) {
        throw std::runtime_error(message);
    }
}

// 验证指定异常类型；例如 rejects<invalid_argument>(非法映射) 必须捕获该异常。
template<class Error, class Function>
void rejects(Function function)
{
    try {
        function();
    } catch (const Error&) {
        return;
    }
    throw std::runtime_error("Expected exception was not raised");
}

// 用累计值验证处理接口允许子类保存状态，不依赖设备或调度器。
class AccumulatingControl final : public Control {
public:
    /// 累计测试输入；依次输入 1.0 和 2.0 时返回 1.0 和 3.0。
    RobotAction process(const TeleoperatorAction& action_in) override
    {
        total_ += std::get<double>(action_in.at("delta"));
        RobotAction action_out{{"position", total_}};
        return action_out;
    }
private:
    double total_ = 0;
};

// 验证经基类调用时可以更新状态，输入和已返回结果仍保持独立。
void control_tests()
{
    AccumulatingControl concrete;
    Control& control = concrete;
    TeleoperatorAction action_in{{"delta", 1.0}};
    const auto action_out = control.process(action_in);
    check(std::get<double>(action_in.at("delta")) == 1.0, "Input was modified");
    action_in.at("delta") = 2.0;
    check(std::get<double>(control.process(action_in).at("position")) == 3.0, "State was not retained");
    check(std::get<double>(action_out.at("position")) == 1.0, "Previous output was modified");
}

// 验证显式单位换算、类型转换及非法映射拒绝。
void mapping_tests()
{
    const FeatureMap source{{"degrees", {ScalarType::Float32, {}, "deg"}}};
    const FeatureMap target{{"position", {ScalarType::Float64, {}, "rad"}}};
    const std::vector<ChannelMapping> valid{{"degrees", "position", "deg", "rad", std::acos(-1.0) / 180, 0.1}};
    ChannelMapper mapper(source, target, valid);
    const TeleoperatorAction action_in{{"degrees", 180.0F}};
    const auto action_out = mapper.process(action_in);
    mapper.process({{"degrees", 0.0F}});
    check(action_in == TeleoperatorAction{{"degrees", 180.0F}}, "Mapping modified input");
    check(std::abs(std::get<double>(action_out.at("position")) - (std::acos(-1.0) + 0.1)) < 1e-12,
          "Mapping output did not retain its value");
    check(std::abs(std::get<double>(mapper.process({{"degrees", 180.0F}}).at("position")) -
                   (std::acos(-1.0) + 0.1)) < 1e-12, "Unit conversion failed");
    rejects<std::invalid_argument>([&] { mapper.process({{"degrees", 180.0}}); });
    rejects<std::invalid_argument>([&] { mapper.process({}); });
    rejects<std::invalid_argument>([&] { mapper.process({{"degrees", 1.0F}, {"extra", 2.0F}}); });
    rejects<std::invalid_argument>([&] { ChannelMapper invalid(source, target, {}); });
    auto invalid_source = source;
    invalid_source.emplace("unmapped_image", FeatureSpec{ScalarType::UInt8, {1, 1, 3}, ""});
    rejects<std::invalid_argument>([&] { ChannelMapper invalid(invalid_source, target, valid); });
    auto duplicate = valid;
    duplicate.push_back(valid.front());
    rejects<std::invalid_argument>([&] { ChannelMapper invalid(source, target, duplicate); });
    auto two_targets = target;
    two_targets.emplace("other", target.at("position"));
    duplicate.back().target = "other";
    rejects<std::invalid_argument>([&] { ChannelMapper invalid(source, two_targets, duplicate); });
    rejects<std::invalid_argument>([&] { ChannelMapper invalid(source, two_targets, valid); });
    auto two_sources = source;
    two_sources.emplace("other", source.at("degrees"));
    duplicate.back().source = "other";
    duplicate.back().target = "position";
    rejects<std::invalid_argument>([&] { ChannelMapper invalid(two_sources, target, duplicate); });
    for (int failure = 0; failure < 3; ++failure) {
        auto invalid = valid;
        if (failure == 0) invalid[0].source = "missing";
        if (failure == 1) invalid[0].source_unit = "";
        if (failure == 2) invalid[0].scale = std::numeric_limits<double>::infinity();
        rejects<std::invalid_argument>([&] { ChannelMapper rejected(source, target, invalid); });
    }
    const FeatureMap wide{{"wide", {ScalarType::Float64, {}, "m"}}};
    const FeatureMap narrow{{"narrow", {ScalarType::Float32, {}, "m"}}};
    ChannelMapper narrowing(wide, narrow, {{"wide", "narrow", "m", "m", 1, 0}});
    check(std::get<float>(narrowing.process({{"wide", 0.5}}).at("narrow")) == 0.5F, "Float narrowing failed");
    rejects<std::invalid_argument>([&] { narrowing.process({{"wide", std::numeric_limits<double>::max()}}); });
    ChannelMapper overflow(wide, wide, {{"wide", "wide", "m", "m", 2, 0}});
    rejects<std::invalid_argument>([&] { overflow.process({{"wide", std::numeric_limits<double>::max()}}); });
    rejects<std::invalid_argument>([&] { mapper.process({{"degrees", std::numeric_limits<float>::quiet_NaN()}}); });
    rejects<std::invalid_argument>([&] { mapper.process({{"degrees", std::numeric_limits<float>::infinity()}}); });
}

/// 执行无需仿真依赖的控制层契约验证。
int main()
{
    try {
        control_tests();
        mapping_tests();
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
