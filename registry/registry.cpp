#include "registry.hpp"
#include "channel_mapper.hpp"

#include <nlohmann/json.hpp>

#include <stdexcept>
#include <utility>
#include <vector>

namespace corobot {
namespace {
using Json = nlohmann::json;

Json parse_params_object(const std::string& params_json, const std::string& context)
{
    Json parsed;
    try {
        parsed = Json::parse(params_json.empty() ? "{}" : params_json);
    } catch (const std::exception& error) {
        throw std::invalid_argument("Invalid JSON params for " + context + ": " + error.what());
    }
    if (!parsed.is_object()) {
        throw std::invalid_argument("Params for " + context + " must be a JSON object");
    }
    return parsed;
}

std::unique_ptr<Control> create_identity_control(
    const ComponentSpec& spec, const FeatureMap& source, const FeatureMap& target)
{
    const auto params = parse_params_object(spec.params_json, "control 'identity'");
    if (!params.empty()) {
        throw std::invalid_argument("Control 'identity' does not accept parameters");
    }
    std::vector<ChannelMapping> mappings;
    mappings.reserve(target.size());
    for (const auto& [name, target_feature] : target) {
        const auto found = source.find(name);
        if (found == source.end()) {
            throw std::invalid_argument("Identity control missing source channel: " + name);
        }
        mappings.push_back({name, name, found->second.unit, target_feature.unit, 1.0, 0.0});
    }
    return std::make_unique<ChannelMapper>(source, target, std::move(mappings));
}

std::unique_ptr<Control> create_channel_mapper_control(
    const ComponentSpec& spec, const FeatureMap& source, const FeatureMap& target)
{
    const auto params = parse_params_object(spec.params_json, "control 'channel_mapper'");
    for (const auto& [key, _] : params.items()) {
        if (key != "mappings") {
            throw std::invalid_argument("Unknown channel_mapper parameter: " + key);
        }
    }
    if (!params.contains("mappings") || !params.at("mappings").is_array()) {
        throw std::invalid_argument("channel_mapper requires a 'mappings' array");
    }
    std::vector<ChannelMapping> mappings;
    for (const auto& item : params.at("mappings")) {
        if (!item.is_object()) {
            throw std::invalid_argument("Each channel_mapper entry must be an object");
        }
        for (const auto& [key, _] : item.items()) {
            if (key != "source" && key != "target" && key != "source_unit" &&
                key != "target_unit" && key != "scale" && key != "offset") {
                throw std::invalid_argument("Unknown channel_mapper mapping field: " + key);
            }
        }
        const auto source_name = item.at("source").get<std::string>();
        const auto target_name = item.at("target").get<std::string>();
        const auto source_unit = item.contains("source_unit")
            ? item.at("source_unit").get<std::string>()
            : (source.count(source_name) ? source.at(source_name).unit : std::string{});
        const auto target_unit = item.contains("target_unit")
            ? item.at("target_unit").get<std::string>()
            : (target.count(target_name) ? target.at(target_name).unit : std::string{});
        const double scale = item.value("scale", 1.0);
        const double offset = item.value("offset", 0.0);
        mappings.push_back({source_name, target_name, source_unit, target_unit, scale, offset});
    }
    return std::make_unique<ChannelMapper>(source, target, std::move(mappings));
}

template<class Map>
std::vector<std::string> map_keys(const Map& entries)
{
    std::vector<std::string> keys;
    keys.reserve(entries.size());
    for (const auto& [name, _] : entries) keys.push_back(name);
    return keys;
}
}

void DeviceRegistry::register_robot(const std::string& type, RobotFactory factory)
{
    if (type.empty() || !factory) throw std::invalid_argument("Robot type and factory must not be empty");
    if (!robots_.emplace(type, std::move(factory)).second) {
        throw std::invalid_argument("Duplicate robot type registration: " + type);
    }
}

void DeviceRegistry::register_teleoperator(const std::string& type, TeleoperatorFactory factory)
{
    if (type.empty() || !factory) throw std::invalid_argument("Teleoperator type and factory must not be empty");
    if (!teleoperators_.emplace(type, std::move(factory)).second) {
        throw std::invalid_argument("Duplicate teleoperator type registration: " + type);
    }
}

void DeviceRegistry::register_camera(const std::string& type, CameraFactory factory)
{
    if (type.empty() || !factory) throw std::invalid_argument("Camera type and factory must not be empty");
    if (!cameras_.emplace(type, std::move(factory)).second) {
        throw std::invalid_argument("Duplicate camera type registration: " + type);
    }
}

void DeviceRegistry::register_control(const std::string& type, ControlFactory factory)
{
    if (type.empty() || !factory) throw std::invalid_argument("Control type and factory must not be empty");
    if (!controls_.emplace(type, std::move(factory)).second) {
        throw std::invalid_argument("Duplicate control type registration: " + type);
    }
}

std::unique_ptr<Robot> DeviceRegistry::create_robot(const ComponentSpec& spec) const
{
    const auto found = robots_.find(spec.type);
    if (found == robots_.end()) throw std::invalid_argument("Unknown robot type: " + spec.type);
    auto instance = found->second(spec);
    if (!instance) throw std::runtime_error("Robot factory returned null for type: " + spec.type);
    return instance;
}

std::unique_ptr<Teleoperator> DeviceRegistry::create_teleoperator(const ComponentSpec& spec) const
{
    const auto found = teleoperators_.find(spec.type);
    if (found == teleoperators_.end()) throw std::invalid_argument("Unknown teleoperator type: " + spec.type);
    auto instance = found->second(spec);
    if (!instance) throw std::runtime_error("Teleoperator factory returned null for type: " + spec.type);
    return instance;
}

std::unique_ptr<Camera> DeviceRegistry::create_camera(const ComponentSpec& spec) const
{
    const auto found = cameras_.find(spec.type);
    if (found == cameras_.end()) throw std::invalid_argument("Unknown camera type: " + spec.type);
    auto instance = found->second(spec);
    if (!instance) throw std::runtime_error("Camera factory returned null for type: " + spec.type);
    return instance;
}

std::unique_ptr<Control> DeviceRegistry::create_control(
    const ComponentSpec& spec, const FeatureMap& source_features, const FeatureMap& target_features) const
{
    const auto found = controls_.find(spec.type);
    if (found == controls_.end()) throw std::invalid_argument("Unknown control type: " + spec.type);
    auto instance = found->second(spec, source_features, target_features);
    if (!instance) throw std::runtime_error("Control factory returned null for type: " + spec.type);
    return instance;
}

std::vector<std::string> DeviceRegistry::robot_types() const { return map_keys(robots_); }
std::vector<std::string> DeviceRegistry::teleoperator_types() const { return map_keys(teleoperators_); }
std::vector<std::string> DeviceRegistry::camera_types() const { return map_keys(cameras_); }
std::vector<std::string> DeviceRegistry::control_types() const { return map_keys(controls_); }

void register_builtin_controls(DeviceRegistry& registry)
{
    registry.register_control("identity", create_identity_control);
    registry.register_control("channel_mapper", create_channel_mapper_control);
}

DeviceRegistry& default_registry()
{
    static DeviceRegistry instance = [] {
        DeviceRegistry registry;
        register_builtin_controls(registry);
        return registry;
    }();
    return instance;
}
}
