// 共享主从设备的标定校验与原子文件替换，保持既有 Robot 格式。
#include "calibration.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <set>
#include <stdexcept>
#include <system_error>
#ifdef _WIN32
#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif

namespace corobot::detail {
namespace {
using Json = nlohmann::json;
namespace fs = std::filesystem;

// 拒绝小数及越界整数，避免 JSON 转换时截断电机身份或版本。
std::int32_t read_integer(const Json& value) {
    if (!value.is_number_integer() || value < 0 || value > std::numeric_limits<std::int32_t>::max())
        throw std::runtime_error("Motor id/mode must be a nonnegative int32");
    return value.get<std::int32_t>();
}

// 持久化边界统一检查电机身份、单位和有限行程，硬件适用性由适配器判断。
void check_calibration(const MotorCalibrationMap& table) {
    std::set<std::int32_t> ids;
    for (const auto& [name, motor] : table) {
        // 电机必须唯一且具有可解释的有限行程，任何一项不满足都拒绝整个表。
        if (name.empty() || motor.id < 0 || motor.drive_mode < 0 || motor.unit.empty() ||
            !ids.insert(motor.id).second || !std::isfinite(motor.homing_offset) ||
            !std::isfinite(motor.range_min) || !std::isfinite(motor.range_max) || motor.range_min >= motor.range_max)
            throw std::runtime_error("Invalid motor calibration: " + name);
    }
}
}

void check_device_name(const std::string& name) {
    if (name.empty() || name == "." || name == ".." ||
        name.find_first_of("<>:\"/\\|?*") != std::string::npos ||
        name.back() == '.' || name.back() == ' ' ||
        std::any_of(name.begin(), name.end(), [](unsigned char c) { return c < 32; }))
        throw std::invalid_argument("Device type/id must be a filename component");
}

MotorCalibrationMap load_motor_calibration(const fs::path& path, const char* type_key,
                                          const std::string& type, const std::string& id) {
    try {
        std::ifstream input(path);
        if (!input) throw std::runtime_error("Cannot open file");
        // 拒绝重复字段，避免同名电机的标定数据被静默覆盖。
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
            document.at(type_key).get<std::string>() != type ||
            document.at("id").get<std::string>() != id)
            throw std::runtime_error("Calibration version or device identity mismatch");
        const auto& motors = document.at("motors");
        if (!motors.is_object()) throw std::runtime_error("motors must be an object");
        MotorCalibrationMap table;
        for (const auto& [name, value] : motors.items()) {
            table.emplace(name, MotorCalibration{read_integer(value.at("id")), read_integer(value.at("drive_mode")),
                value.at("homing_offset").get<double>(), value.at("range_min").get<double>(),
                value.at("range_max").get<double>(), value.at("unit").get<std::string>()});
        }
        check_calibration(table);
        return table;
    } catch (const std::exception& e) {
        throw std::runtime_error("Load calibration '" + path.u8string() + "': " + e.what());
    }
}

void save_motor_calibration(const fs::path& fpath, const char* type_key,
                           const std::string& type, const std::string& id, const MotorCalibrationMap& table) {
    const auto path = fs::absolute(fpath);
    auto staging = path;
    staging += ".tmp";
    const auto temporary = staging / "calibration.json";
    bool owns_staging = false;
    try {
        check_calibration(table);
        Json motors = Json::object();
        for (const auto& [name, motor] : table) {
            motors[name] = {{"id", motor.id}, {"drive_mode", motor.drive_mode},
                {"homing_offset", motor.homing_offset}, {"range_min", motor.range_min},
                {"range_max", motor.range_max}, {"unit", motor.unit}};
        }
        const Json document = {{"schema_version", 1}, {type_key, type}, {"id", id}, {"motors", motors}};
        const auto text = document.dump(2) + "\n";
        fs::create_directories(path.parent_path());
        // 独占创建暂存目录，避免覆盖另一次保存尚未提交的数据。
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
