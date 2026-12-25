#include "virtual_devices.hpp"

#include "camera.hpp"
#include "robot.hpp"
#include "safety.hpp"
#include "teleoperator.hpp"

#include <nlohmann/json.hpp>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace corobot {
namespace {
using Json = nlohmann::json;
using Clock = std::chrono::steady_clock;

Json parse_params(const ComponentSpec& spec, const std::string& label)
{
    Json parsed;
    try {
        parsed = Json::parse(spec.params_json.empty() ? "{}" : spec.params_json);
    } catch (const std::exception& error) {
        throw std::invalid_argument("Invalid JSON params for " + label + ": " + error.what());
    }
    if (!parsed.is_object()) {
        throw std::invalid_argument("Params for " + label + " must be a JSON object");
    }
    return parsed;
}

struct VirtualRobotChannel {
    std::string name;
    std::string unit = "rad";
    PositionLimits limits{-3.14, 3.14, 0.2};
    double initial = 0.0;
};

struct VirtualRobotConfig : RobotConfig {
    std::vector<VirtualRobotChannel> channels;
};

class VirtualRobot final : public Robot {
public:
    using config_class = VirtualRobotConfig;

    explicit VirtualRobot(const VirtualRobotConfig& config)
        : Robot(config, "virtual", true), channels_(config.channels)
    {
        if (channels_.empty()) {
            throw std::invalid_argument("VirtualRobot requires at least one channel");
        }
        std::set<std::string> names;
        for (const auto& ch : channels_) {
            if (ch.name.empty() || !names.insert(ch.name).second || ch.unit.empty() ||
                !std::isfinite(ch.limits.min) || !std::isfinite(ch.limits.max) ||
                !std::isfinite(ch.limits.max_delta) || !std::isfinite(ch.initial) ||
                ch.limits.min > ch.limits.max || ch.limits.max_delta < 0.0 ||
                ch.initial < ch.limits.min || ch.initial > ch.limits.max) {
                throw std::invalid_argument("Invalid VirtualRobot channel: " + ch.name);
            }
        }
        positions_.resize(channels_.size(), 0.0);
        velocities_.resize(channels_.size(), 0.0);
    }

    ~VirtualRobot() noexcept override { disconnect(); }

    FeatureMap observation_features() const override
    {
        auto features = action_features();
        for (const auto& ch : channels_) {
            features.emplace(ch.name + ".vel", FeatureSpec{ScalarType::Float64, {}, ch.unit + "/s"});
        }
        return features;
    }

    FeatureMap action_features() const override
    {
        FeatureMap features;
        for (const auto& ch : channels_) {
            features.emplace(ch.name + ".pos", FeatureSpec{ScalarType::Float64, {}, ch.unit});
        }
        return features;
    }

    bool is_connected() const noexcept override { return connected_; }

    void connect(bool) override
    {
        if (connected_) return;
        for (std::size_t i = 0; i < channels_.size(); ++i) {
            positions_[i] = channels_[i].initial;
            velocities_[i] = 0.0;
        }
        connected_ = true;
    }

    void configure() override
    {
        require_connected();
        std::fill(velocities_.begin(), velocities_.end(), 0.0);
    }

    RobotObservation get_observation() override
    {
        require_connected();
        RobotObservation obs;
        for (std::size_t i = 0; i < channels_.size(); ++i) {
            obs.emplace(channels_[i].name + ".pos", positions_[i]);
            obs.emplace(channels_[i].name + ".vel", velocities_[i]);
        }
        return obs;
    }

    RobotAction send_action(const RobotAction& action) override
    {
        require_connected();
        validate_action(action, action_features());
        RobotAction accepted;
        for (std::size_t i = 0; i < channels_.size(); ++i) {
            const auto key = channels_[i].name + ".pos";
            const double goal = std::get<double>(action.at(key));
            const double safe = ensure_safe_goal_position(goal, positions_[i], channels_[i].limits);
            velocities_[i] = safe - positions_[i];
            positions_[i] = safe;
            accepted.emplace(key, safe);
        }
        return accepted;
    }

    void disconnect() noexcept override { connected_ = false; }

private:
    std::vector<VirtualRobotChannel> channels_;
    std::vector<double> positions_;
    std::vector<double> velocities_;
    bool connected_ = false;
};

struct VirtualTeleopChannel {
    std::string name;
    std::string unit = "rad";
    double offset = 0.0;
    double amplitude = 0.25;
    double step = 0.1;
};

struct VirtualTeleoperatorConfig : TeleoperatorConfig {
    std::vector<VirtualTeleopChannel> channels;
};

class VirtualTeleoperator final : public Teleoperator {
public:
    using config_class = VirtualTeleoperatorConfig;

    explicit VirtualTeleoperator(const VirtualTeleoperatorConfig& config)
        : Teleoperator(config, "virtual"), channels_(config.channels)
    {
        if (channels_.empty()) {
            throw std::invalid_argument("VirtualTeleoperator requires at least one channel");
        }
        std::set<std::string> names;
        for (const auto& ch : channels_) {
            if (ch.name.empty() || !names.insert(ch.name).second || ch.unit.empty() ||
                !std::isfinite(ch.offset) || !std::isfinite(ch.amplitude) || !std::isfinite(ch.step)) {
                throw std::invalid_argument("Invalid VirtualTeleoperator channel: " + ch.name);
            }
        }
    }

    ~VirtualTeleoperator() noexcept override { disconnect(); }

    FeatureMap action_features() const override
    {
        FeatureMap features;
        for (const auto& ch : channels_) {
            features.emplace(ch.name + ".pos", FeatureSpec{ScalarType::Float64, {}, ch.unit});
        }
        return features;
    }

    FeatureMap feedback_features() const override { return {}; }
    bool is_connected() const noexcept override { return connected_; }

    void connect(bool) override
    {
        if (connected_) return;
        sample_index_ = 0;
        connected_ = true;
    }

    void disconnect() noexcept override { connected_ = false; }
    void configure() override { require_connected(); }

    TeleoperatorAction get_action() override
    {
        require_connected();
        TeleoperatorAction action;
        const double tick = static_cast<double>(sample_index_++);
        for (const auto& ch : channels_) {
            action.emplace(ch.name + ".pos", ch.offset + ch.amplitude * std::sin(tick * ch.step));
        }
        return action;
    }

    void send_feedback(const TeleoperatorFeedback& feedback) override
    {
        require_connected();
        if (!feedback.empty()) {
            throw std::invalid_argument("VirtualTeleoperator does not accept feedback channels");
        }
    }

private:
    std::vector<VirtualTeleopChannel> channels_;
    std::uint64_t sample_index_ = 0;
    bool connected_ = false;
};

struct VirtualCameraConfig : CameraConfig {
    std::string id = "virtual_cam";
    bool use_depth = false;
    float base_depth_m = 1.0F;
};

class VirtualCamera final : public Camera, public DepthCamera {
public:
    using config_class = VirtualCameraConfig;

    explicit VirtualCamera(const VirtualCameraConfig& config)
        : Camera(config, "virtual"),
          id_(config.id),
          use_depth_(config.use_depth),
          base_depth_m_(config.base_depth_m)
    {
        if (id_.empty()) throw std::invalid_argument("VirtualCamera id must not be empty");
        if (!std::isfinite(base_depth_m_) || base_depth_m_ < 0.0F) {
            throw std::invalid_argument("VirtualCamera base_depth_m must be finite and nonnegative");
        }
        const int raw_w = config.width.value_or(64);
        const int raw_h = config.height.value_or(48);
        const bool swapped = config.rotation == Rotation::Clockwise90 || config.rotation == Rotation::Clockwise270;
        out_width_ = static_cast<std::size_t>(swapped ? raw_h : raw_w);
        out_height_ = static_cast<std::size_t>(swapped ? raw_w : raw_h);
    }

    ~VirtualCamera() noexcept override { disconnect(); }

    std::vector<CameraDeviceInfo> find_cameras() const override
    {
        return {{"virtual", id_, "Virtual Camera " + id_}};
    }

    void connect(bool warmup = true) override
    {
        if (connected_) return;
        connected_ = true;
        frame_seq_ = 0;
        last_consumed_seq_ = 0;
        has_cache_ = false;
        has_depth_ = false;
        if (warmup) {
            produce_frame();
        }
    }

    bool is_connected() const noexcept override { return connected_; }

    ImageFrame read() override
    {
        require_connected();
        produce_frame();
        return color_cache_;
    }

    ImageFrame async_read(std::chrono::milliseconds timeout) override
    {
        require_connected();
        if (timeout.count() < 0) throw std::invalid_argument("Camera timeout must not be negative");
        if (frame_seq_ == last_consumed_seq_) {
            produce_frame();
        }
        last_consumed_seq_ = frame_seq_;
        return color_cache_;
    }

    ImageFrame read_latest(std::chrono::milliseconds max_age) override
    {
        require_connected();
        if (max_age.count() < 0) throw std::invalid_argument("Camera max_age must not be negative");
        if (!has_cache_) throw std::runtime_error("VirtualCamera has no cached frame");
        if (Clock::now() - cache_time_ > max_age) {
            throw CameraTimeout("VirtualCamera cached frame exceeded max_age");
        }
        return color_cache_;
    }

    bool use_depth() const noexcept override { return use_depth_; }

    ImageFrame read_latest_depth(std::chrono::milliseconds max_age) override
    {
        require_connected();
        if (!use_depth_) throw std::runtime_error("VirtualCamera depth is not enabled");
        if (max_age.count() < 0) throw std::invalid_argument("Depth max_age must not be negative");
        if (!has_depth_) throw std::runtime_error("VirtualCamera has no cached depth frame");
        if (Clock::now() - cache_time_ > max_age) {
            throw CameraTimeout("VirtualCamera cached depth frame exceeded max_age");
        }
        return depth_cache_;
    }

    void disconnect() noexcept override
    {
        connected_ = false;
        has_cache_ = false;
        has_depth_ = false;
        frame_seq_ = 0;
        last_consumed_seq_ = 0;
        color_cache_ = {};
        depth_cache_ = {};
    }

private:
    void produce_frame()
    {
        ++frame_seq_;
        const auto pattern = static_cast<std::byte>(frame_seq_ & 0xFFU);
        color_cache_.dtype = ScalarType::UInt8;
        color_cache_.shape = {out_height_, out_width_, 3U};
        color_cache_.data.assign(out_height_ * out_width_ * 3U, pattern);
        has_cache_ = true;
        cache_time_ = Clock::now();
        if (use_depth_) {
            depth_cache_.dtype = ScalarType::Float32;
            depth_cache_.shape = {out_height_, out_width_, 1U};
            const std::size_t pixels = out_height_ * out_width_;
            depth_cache_.data.resize(pixels * sizeof(float));
            const float value = base_depth_m_ + 0.01F * static_cast<float>(frame_seq_ % 100U);
            for (std::size_t i = 0; i < pixels; ++i) {
                std::memcpy(depth_cache_.data.data() + i * sizeof(float), &value, sizeof(float));
            }
            has_depth_ = true;
        }
    }

    std::string id_;
    bool use_depth_ = false;
    float base_depth_m_ = 1.0F;
    std::size_t out_width_ = 64;
    std::size_t out_height_ = 48;
    bool connected_ = false;
    std::uint64_t frame_seq_ = 0;
    std::uint64_t last_consumed_seq_ = 0;
    bool has_cache_ = false;
    bool has_depth_ = false;
    Clock::time_point cache_time_;
    ImageFrame color_cache_;
    ImageFrame depth_cache_;
};

std::unique_ptr<Robot> create_virtual_robot(const ComponentSpec& spec)
{
    const auto params = parse_params(spec, "virtual robot");
    for (const auto& [key, _] : params.items()) {
        if (key != "channels" && key != "calibration_dir") {
            throw std::invalid_argument("Unknown virtual robot parameter: " + key);
        }
    }
    VirtualRobotConfig config;
    config.id = spec.id.empty() ? "virtual_robot" : spec.id;
    if (params.contains("calibration_dir")) {
        config.calibration_dir = params.at("calibration_dir").get<std::string>();
    }
    if (params.contains("channels")) {
        if (!params.at("channels").is_array()) {
            throw std::invalid_argument("Virtual robot 'channels' must be an array");
        }
        for (const auto& item : params.at("channels")) {
            if (!item.is_object()) throw std::invalid_argument("Each channel must be an object");
            VirtualRobotChannel ch;
            ch.name = item.at("name").get<std::string>();
            ch.unit = item.value("unit", std::string("rad"));
            ch.limits.min = item.value("min", -3.14);
            ch.limits.max = item.value("max", 3.14);
            ch.limits.max_delta = item.value("max_delta", 0.2);
            ch.initial = item.value("initial", 0.0);
            config.channels.push_back(std::move(ch));
        }
    } else {
        config.channels = {
            {"joint_0", "rad", {-3.14, 3.14, 0.2}, 0.0},
            {"joint_1", "rad", {-3.14, 3.14, 0.2}, 0.0},
        };
    }
    return std::make_unique<VirtualRobot>(config);
}

std::unique_ptr<Teleoperator> create_virtual_teleoperator(const ComponentSpec& spec)
{
    const auto params = parse_params(spec, "virtual teleoperator");
    for (const auto& [key, _] : params.items()) {
        if (key != "channels" && key != "calibration_dir") {
            throw std::invalid_argument("Unknown virtual teleoperator parameter: " + key);
        }
    }
    VirtualTeleoperatorConfig config;
    config.id = spec.id.empty() ? "virtual_teleop" : spec.id;
    if (params.contains("calibration_dir")) {
        config.calibration_dir = params.at("calibration_dir").get<std::string>();
    }
    if (params.contains("channels")) {
        if (!params.at("channels").is_array()) {
            throw std::invalid_argument("Virtual teleoperator 'channels' must be an array");
        }
        for (const auto& item : params.at("channels")) {
            if (!item.is_object()) throw std::invalid_argument("Each channel must be an object");
            VirtualTeleopChannel ch;
            ch.name = item.at("name").get<std::string>();
            ch.unit = item.value("unit", std::string("rad"));
            ch.offset = item.value("offset", 0.0);
            ch.amplitude = item.value("amplitude", 0.25);
            ch.step = item.value("step", 0.1);
            config.channels.push_back(std::move(ch));
        }
    } else {
        config.channels = {
            {"joint_0", "rad", 0.0, 0.25, 0.1},
            {"joint_1", "rad", 0.0, -0.25, 0.1},
        };
    }
    return std::make_unique<VirtualTeleoperator>(config);
}

ColorMode parse_color_mode(const std::string& mode)
{
    if (mode == "RGB" || mode == "rgb") return ColorMode::RGB;
    if (mode == "BGR" || mode == "bgr") return ColorMode::BGR;
    throw std::invalid_argument("Invalid camera color_mode: " + mode);
}

Rotation parse_rotation(int degrees)
{
    switch (degrees) {
    case 0: return Rotation::None;
    case 90: return Rotation::Clockwise90;
    case 180: return Rotation::Clockwise180;
    case 270: return Rotation::Clockwise270;
    default: throw std::invalid_argument("Invalid camera rotation degrees");
    }
}

std::unique_ptr<Camera> create_virtual_camera(const ComponentSpec& spec)
{
    const auto params = parse_params(spec, "virtual camera");
    for (const auto& [key, _] : params.items()) {
        if (key != "width" && key != "height" && key != "fps" &&
            key != "color_mode" && key != "rotation" && key != "use_depth" && key != "base_depth_m") {
            throw std::invalid_argument("Unknown virtual camera parameter: " + key);
        }
    }
    VirtualCameraConfig config;
    config.id = spec.id.empty() ? "virtual_cam" : spec.id;
    if (params.contains("width")) config.width = params.at("width").get<int>();
    if (params.contains("height")) config.height = params.at("height").get<int>();
    if (params.contains("fps")) config.fps = params.at("fps").get<double>();
    if (params.contains("color_mode")) config.color_mode = parse_color_mode(params.at("color_mode").get<std::string>());
    if (params.contains("rotation")) config.rotation = parse_rotation(params.at("rotation").get<int>());
    if (params.contains("use_depth")) config.use_depth = params.at("use_depth").get<bool>();
    if (params.contains("base_depth_m")) config.base_depth_m = params.at("base_depth_m").get<float>();
    return std::make_unique<VirtualCamera>(config);
}
}

void register_virtual_devices(DeviceRegistry& registry)
{
    registry.register_robot("virtual", create_virtual_robot);
    registry.register_teleoperator("virtual", create_virtual_teleoperator);
    registry.register_camera("virtual", create_virtual_camera);
}
}
