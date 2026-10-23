#include "channel_mapper.hpp"
#include "safety.hpp"

#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <utility>

namespace corobot {
ChannelMapper::ChannelMapper(FeatureMap source, FeatureMap target, std::vector<ChannelMapping> mappings)
    : source_(std::move(source)), target_(std::move(target)), mappings_(std::move(mappings))
{
    for (const auto* features : {&source_, &target_}) {
        for (const auto& [name, feature] : *features) {
            if (name.empty() || !feature.shape.empty() ||
                (feature.dtype != ScalarType::Float32 && feature.dtype != ScalarType::Float64)) {
                throw std::invalid_argument("Mapping requires named floating scalar channels");
            }
        }
    }
    std::set<std::string> sources;
    std::set<std::string> targets;
    for (const auto& mapping : mappings_) {
        const auto source_feature = source_.find(mapping.source);
        const auto target_feature = target_.find(mapping.target);
        if (source_feature == source_.end() || target_feature == target_.end() ||
            !sources.insert(mapping.source).second || !targets.insert(mapping.target).second ||
            !std::isfinite(mapping.scale) || !std::isfinite(mapping.offset)) {
            throw std::invalid_argument("Invalid or duplicate mapping channel");
        }
        if (mapping.source_unit.empty() || mapping.target_unit.empty() ||
            mapping.source_unit != source_feature->second.unit ||
            mapping.target_unit != target_feature->second.unit) {
            throw std::invalid_argument("Mapping units must match both schemas");
        }
    }
    if (targets.size() != target_.size() || targets.empty()) {
        throw std::invalid_argument("Mapping must cover every target channel");
    }
}

RobotAction ChannelMapper::process(const TeleoperatorAction& action_in)
{
    validate_action(action_in, source_);
    RobotAction action_out;
    for (const auto& mapping : mappings_) {
        const double value = std::visit([](auto scalar) { return static_cast<double>(scalar); },
                                       action_in.at(mapping.source));
        const double converted = value * mapping.scale + mapping.offset;
        if (!std::isfinite(converted)) {
            throw std::invalid_argument("Mapping produced a non-finite value");
        }
        if (target_.at(mapping.target).dtype == ScalarType::Float32) {
            if (std::abs(converted) > std::numeric_limits<float>::max()) {
                throw std::invalid_argument("Mapping overflows float32");
            }
            action_out.emplace(mapping.target, static_cast<float>(converted));
        } else {
            action_out.emplace(mapping.target, converted);
        }
    }
    return action_out;
}
}
