/* 初始化机器人元数据，并实现标定 JSON 的加载和文件替换保存。 */
#include "corobot/robot.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <set>
#include <stdexcept>
#include <system_error>
#include <utility>
#ifdef _WIN32
#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif

namespace corobot {
namespace {
using Json = nlohmann::json;
namespace fs = std::filesystem;

void check_name(const std::string& name) {
    if (name.empty() || name == "." || name == ".." ||
        name.find_first_of("<>:\"/\\|?*") != std::string::npos ||
        name.back() == '.' || name.back() == ' ' ||
        std::any_of(name.begin(), name.end(), [](unsigned char c) { return c < 32; }))
        throw std::invalid_argument("Robot type/id must be a filename component");
}

std::int32_t read_integer(const Json& value) {
    if (!value.is_number_integer() || value < 0 || value > std::numeric_limits<std::int32_t>::max())
        throw std::runtime_error("Motor id/mode must be a nonnegative int32");
    return value.get<std::int32_t>();
}

void check_calibration(const MotorCalibrationMap& table) {
    std::set<std::int32_t> ids;
    for (const auto& [name, motor] : table) {
        if (name.empty() || motor.id < 0 || motor.drive_mode < 0 || motor.unit.empty() ||
            !ids.insert(motor.id).second || !std::isfinite(motor.homing_offset) ||
            !std::isfinite(motor.range_min) || !std::isfinite(motor.range_max) || motor.range_min >= motor.range_max)
            throw std::runtime_error("Invalid motor calibration: " + name);
    }
}
}

Robot::Robot(const RobotConfig& config, std::string type, bool hold)
    : config_(config), robot_type_(std::move(type)), supports_position_hold_(hold) {
    check_name(robot_type_);
    check_name(config_.id);
    if (config_.calibration_dir.empty()) config_.calibration_dir = "calibration";
    config_.calibration_dir = fs::absolute(config_.calibration_dir).lexically_normal();
    calibration_fpath_ = config_.calibration_dir / robot_type_ / (config_.id + ".json");
}

void Robot::require_connected() const {
    if (!is_connected()) throw std::runtime_error("Robot is not connected: " + id());
}

void Robot::load_calibration(const fs::path& fpath) {
    const auto& path = fpath.empty() ? calibration_fpath_ : fpath;
    try {
        std::ifstream input(path);
        if (!input) throw std::runtime_error("Cannot open file");
        /* 拒绝重复字段，避免同名电机的标定数据被静默覆盖。 */
        std::vector<std::set<std::string>> keys;
        const auto document = Json::parse(input, [&keys](int, Json::parse_event_t event, Json& value) {
            if (event == Json::parse_event_t::object_start) keys.emplace_back();
            if (event == Json::parse_event_t::key && !keys.back().insert(value.get<std::string>()).second)
                throw std::runtime_error("Duplicate calibration field");
            if (event == Json::parse_event_t::object_end) keys.pop_back();
            return true;
        });
        if (input.bad()) throw std::runtime_error("Cannot read file");
        if (read_integer(document.at("schema_version")) != 1 ||
            document.at("robot_type").get<std::string>() != robot_type_ ||
            document.at("id").get<std::string>() != id())
            throw std::runtime_error("Calibration version or robot identity mismatch");
        const auto& motors = document.at("motors");
        if (!motors.is_object()) throw std::runtime_error("motors must be an object");
        MotorCalibrationMap table;
        for (const auto& [name, value] : motors.items()) {
            table.emplace(name, MotorCalibration{read_integer(value.at("id")), read_integer(value.at("drive_mode")),
                value.at("homing_offset").get<double>(), value.at("range_min").get<double>(),
                value.at("range_max").get<double>(), value.at("unit").get<std::string>()});
        }
        check_calibration(table);
        calibration_ = std::move(table);
    } catch (const std::exception& e) {
        throw std::runtime_error("Load calibration '" + path.u8string() + "': " + e.what());
    }
}

void Robot::save_calibration(const fs::path& fpath) const {
    const auto path = fs::absolute(fpath.empty() ? calibration_fpath_ : fpath);
    auto staging = path;
    staging += ".tmp";
    const auto temporary = staging / "calibration.json";
    bool owns_staging = false;
    try {
        check_calibration(calibration_);
        Json motors = Json::object();
        for (const auto& [name, motor] : calibration_) {
            motors[name] = {{"id", motor.id}, {"drive_mode", motor.drive_mode},
                {"homing_offset", motor.homing_offset}, {"range_min", motor.range_min},
                {"range_max", motor.range_max}, {"unit", motor.unit}};
        }
        const Json document = {{"schema_version", 1}, {"robot_type", robot_type_}, {"id", id()}, {"motors", motors}};
        const auto text = document.dump(2) + "\n";
        fs::create_directories(path.parent_path());
        /* 独占创建暂存目录，避免覆盖另一次保存尚未提交的数据。 */
        owns_staging = fs::create_directory(staging);
        if (!owns_staging) throw std::runtime_error("Calibration staging directory already exists");
        std::ofstream output;
        output.exceptions(std::ios::failbit | std::ios::badbit);
        output.open(temporary, std::ios::binary);
        output << text;
        output.close();
#ifdef _WIN32
        if (!MoveFileExW(temporary.c_str(), path.c_str(), MOVEFILE_REPLACE_EXISTING))
            throw std::system_error(static_cast<int>(GetLastError()), std::system_category(), "replace calibration");
#else
        fs::rename(temporary, path);
#endif
    } catch (const std::exception& e) {
        if (owns_staging) {
            std::error_code ignored;
            fs::remove(temporary, ignored);
            fs::remove(staging, ignored);
        }
        throw std::runtime_error("Save calibration '" + path.u8string() + "': " + e.what());
    }
    std::error_code ignored;
    fs::remove(staging, ignored);
}
}
