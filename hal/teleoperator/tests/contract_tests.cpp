// 验证主端公开契约及适配器责任，所有运行期检查在 Release 下仍有效。
#include "fake_teleoperator.hpp"
#include "robot.hpp"
#include <nlohmann/json.hpp>
#include <chrono>
#include <fstream>
#include <functional>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include <utility>
#ifdef _WIN32
#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif

using namespace corobot;
using namespace corobot::test;
namespace fs = std::filesystem;
using Json = nlohmann::json;

static_assert(std::is_same_v<TeleoperatorAction, RobotAction>);
static_assert(std::is_same_v<TeleoperatorFeedback, RobotAction>);
static_assert(std::is_invocable_r_v<RobotAction, decltype(&Robot::send_action), Robot&, const TeleoperatorAction&>);
static_assert(std::is_abstract_v<Teleoperator> && !std::is_abstract_v<FakeTeleoperator>);
static_assert(!std::is_abstract_v<InputOnlyTeleoperator>);
static_assert(std::is_same_v<FakeTeleoperator::config_class, FakeTeleoperatorConfig>);
static_assert(!std::is_constructible_v<FakeTeleoperator, const TeleoperatorConfig&, TeleoperatorDevice&>);
static_assert(std::has_virtual_destructor_v<Teleoperator> && std::is_nothrow_destructible_v<Teleoperator>);
static_assert(!std::is_copy_constructible_v<FakeTeleoperator> && !std::is_move_constructible_v<FakeTeleoperator>);
static_assert(!std::is_copy_assignable_v<FakeTeleoperator> && !std::is_move_assignable_v<FakeTeleoperator>);
static_assert(noexcept(std::declval<Teleoperator&>().disconnect()));
static_assert(noexcept(std::declval<const Teleoperator&>().is_connected()));
static_assert(noexcept(std::declval<const Teleoperator&>().is_calibrated()));
static_assert(std::is_same_v<decltype(std::declval<Teleoperator&>().send_feedback({})), void>);

namespace {
// 只遗漏反馈接口，验证其余接口齐全也不能绕过纯虚契约。
class MissingFeedback : public Teleoperator {
public:
    // 声明动作描述。
    FeatureMap action_features() const override;
    // 声明反馈描述。
    FeatureMap feedback_features() const override;
    // 声明连接状态。
    bool is_connected() const noexcept override;
    // 声明连接入口。
    void connect(bool calibrate = true) override;
    // 声明断开入口。
    void disconnect() noexcept override;
    // 声明配置入口。
    void configure() override;
    // 声明采样入口。
    TeleoperatorAction get_action() override;
};
static_assert(std::is_abstract_v<MissingFeedback>);

#define CHECK(...) do { if (!(__VA_ARGS__)) throw std::runtime_error( \
    std::string("line ") + std::to_string(__LINE__) + ": " #__VA_ARGS__); } while (false)

// 验证 |fn| 抛出指定异常，其他异常继续传播；如运行时错误检查不会接受参数错误。
template<class E = std::runtime_error, class F> void throws(F&& fn) {
    try { fn(); } catch (const E&) { return; }
    throw std::runtime_error("Expected exception");
}

// 比较完整特征描述；C++17 的 |FeatureSpec| 尚未提供相等运算符。
bool same_features(const FeatureMap& a, const FeatureMap& b) {
    if (a.size() != b.size()) return false;
    for (const auto& [name, spec] : a) {
        const auto it = b.find(name);
        if (it == b.end() || spec.dtype != it->second.dtype || spec.shape != it->second.shape ||
            spec.unit != it->second.unit) return false;
    }
    return true;
}

// 生成测试设备的合法完整反馈：夹爪力为 2 N、无量纲振动强度为 0.5。
TeleoperatorFeedback feedback() {
    return {{"gripper.force", 2.0}, {"handle.vibration", 0.5f}};
}

// 从合法双通道字典生成非法键集、精确类型及非有限值样本。
// |valid| 包含一个 float 和一个 double；返回样本均应在硬件写入前被拒绝。
std::vector<RobotAction> invalid_values(const RobotAction& valid) {
    std::vector<RobotAction> values{{}};
    auto missing = valid;
    missing.erase(missing.begin());
    values.push_back(missing);
    auto extra = valid;
    extra.emplace("unknown", 1.0);
    values.push_back(extra);
    missing.emplace("unknown", 1.0);
    values.push_back(missing);
    for (const auto& [name, value] : valid) {
        auto wrong_type = valid;
        if (std::holds_alternative<float>(value)) wrong_type.at(name) = 1.0;
        else wrong_type.at(name) = 1.0f;
        values.push_back(wrong_type);
        for (const double number : {std::numeric_limits<double>::quiet_NaN(),
                                   std::numeric_limits<double>::infinity(),
                                   -std::numeric_limits<double>::infinity()}) {
            auto invalid = valid;
            if (std::holds_alternative<float>(value)) invalid.at(name) = static_cast<float>(number);
            else invalid.at(name) = number;
            values.push_back(invalid);
        }
    }
    return values;
}

// 管理单个用例的标定目录，避免测试之间共享文件；实例须串行使用。
struct CalibrationFixture {
    fs::path parent = fs::current_path();
    fs::path path;
    FakeTeleoperatorConfig config;
    TeleoperatorDevice device;
    // 创建本次测试独占目录，主端构造仍不得创建其下的标定目录。
    CalibrationFixture() {
        static unsigned sequence = 0;
        path = parent / ("teleoperator-test-" +
            std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) +
            "-" + std::to_string(sequence++));
        if (!fs::create_directory(path)) throw std::runtime_error("Test directory exists");
        config.calibration_dir = path / "calibration";
    }
    // 只清理测试工作目录下由本实例创建的目录，清理失败不掩盖测试异常。
    ~CalibrationFixture() {
        std::error_code ignored;
        if (path.parent_path() == parent && path.filename().string().find("teleoperator-test-") == 0)
            fs::remove_all(path, ignored);
    }
};

// 按字节读取测试文件；无法打开或读取时传播运行时异常。
std::string read_file(const fs::path& path) {
    std::ifstream input(path, std::ios::binary);
    input.exceptions(std::ios::badbit);
    if (!input) throw std::runtime_error("Cannot read test file");
    return {std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
}

// 写入指定测试内容；无法打开、写入或关闭时抛出流异常。
void write_file(const fs::path& path, const std::string& content) {
    std::ofstream output;
    output.exceptions(std::ios::failbit | std::ios::badbit);
    output.open(path, std::ios::binary);
    output << content;
    output.close();
}

// 比较完整电机表，验证加载失败没有提交任一电机的部分数据。
bool same_calibration(const MotorCalibrationMap& a, const MotorCalibrationMap& b) {
    if (a.size() != b.size()) return false;
    for (const auto& [name, motor] : a) {
        const auto it = b.find(name);
        if (it == b.end()) return false;
        const auto& other = it->second;
        if (motor.id != other.id || motor.drive_mode != other.drive_mode ||
            motor.homing_offset != other.homing_offset || motor.range_min != other.range_min ||
            motor.range_max != other.range_max || motor.unit != other.unit) return false;
    }
    return true;
}

#ifdef _WIN32
// 占用真实文件以触发替换失败，RAII 保证断言失败时也关闭句柄。
struct LockedFile {
    HANDLE handle;
    // 打开只允许共享读取的文件，阻止删除或替换；失败抛出运行时异常。
    explicit LockedFile(const fs::path& path)
        : handle(CreateFileW(path.c_str(), GENERIC_READ, FILE_SHARE_READ, nullptr,
                             OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr)) {
        if (handle == INVALID_HANDLE_VALUE) throw std::runtime_error("Cannot lock file");
    }
    // 释放本次占用，让后续保存能正常替换目标。
    ~LockedFile() { CloseHandle(handle); }
    LockedFile(const LockedFile&) = delete;
    LockedFile& operator=(const LockedFile&) = delete;
};
#endif

struct Test { const char* suite; const char* name; std::function<void()> run; };
}

// 执行指定测试组或全部用例；用例失败返回 1，未知分组返回 2。
int main(int argc, char** argv) {
    const std::vector<Test> tests{
        {"types", "offline_schema_and_polymorphism", [] {
            TeleoperatorDevice device;
            FakeTeleoperator adapter(FakeTeleoperatorConfig{}, device);
            Teleoperator& base = adapter;
            const auto action = base.action_features();
            const auto reverse = base.feedback_features();
            CHECK(!base.is_connected() && !base.is_calibrated());
            CHECK(device.resources == 0 && device.events.empty() && device.reads == 0 && device.writes == 0);
            CHECK(action.at("shoulder_pan.pos").dtype == ScalarType::Float64);
            CHECK(action.at("gripper.pos").dtype == ScalarType::Float32);
            CHECK(action.at("shoulder_pan.pos").shape.empty() && action.at("shoulder_pan.pos").unit == "rad");
            CHECK(reverse.at("gripper.force").unit == "N" && reverse.at("handle.vibration").unit.empty());
            base.connect();
            CHECK(same_features(action, base.action_features()) && same_features(reverse, base.feedback_features()));
            base.disconnect();
            CHECK(same_features(action, base.action_features()) && same_features(reverse, base.feedback_features()));
            CHECK(device.reads == 0 && device.writes == 0);
        }},
        {"types", "default_calibration_and_empty_feedback_schema", [] {
            TeleoperatorConfig config; config.id = "keyboard_01";
            InputOnlyTeleoperator adapter(config);
            Teleoperator& base = adapter;
            CHECK(base.is_calibrated() && !base.is_connected());
            base.calibrate();
            CHECK(base.is_calibrated() && !base.is_connected());
            CHECK(base.feedback_features().empty());
            CHECK(base.action_features().at("key.pressed").dtype == ScalarType::Float32);
            base.connect();
            base.connect(false);
            CHECK(base.is_connected() && base.is_calibrated());
            CHECK(std::get<float>(base.get_action().at("key.pressed")) == 0.0f);
            base.configure();
            base.disconnect();
            base.disconnect();
            CHECK(!base.is_connected() && base.is_calibrated());
        }},
        {"lifecycle", "connection_order_and_idempotence", [] {
            TeleoperatorDevice device;
            FakeTeleoperator adapter(FakeTeleoperatorConfig{}, device);
            Teleoperator& base = adapter;
            base.connect();
            CHECK(device.events == std::vector<std::string>({"open", "calibrate", "configure"}));
            CHECK(device.initialization_ready == std::vector<bool>({false, false, false}));
            CHECK(base.is_connected() && base.is_calibrated() && !device.torque_enabled);
            base.connect(true);
            base.connect(false);
            CHECK(device.resources == 1 && device.events.size() == 3);
            CHECK(device.calibrations == 1 && device.configurations == 1);
            base.configure();
            CHECK(device.configurations == 2 && base.is_connected());
            base.disconnect();
            base.connect();
            CHECK(device.calibrations == 1 && device.configurations == 3);
            CHECK(device.events.back() == "configure" && base.is_connected());
        }},
        {"lifecycle", "skip_calibration", [] {
            TeleoperatorDevice required;
            FakeTeleoperator strict(FakeTeleoperatorConfig{}, required);
            throws([&] { strict.connect(false); });
            CHECK(required.calibrations == 0 && required.resources == 0 && !strict.is_connected());
            TeleoperatorDevice optional;
            FakeTeleoperatorConfig relaxed_config;
            relaxed_config.requires_calibration = false;
            FakeTeleoperator relaxed(relaxed_config, optional);
            relaxed.connect(false);
            CHECK(relaxed.is_connected() && !relaxed.is_calibrated() && optional.calibrations == 0);
            CHECK(optional.events == std::vector<std::string>({"open", "configure"}));
            relaxed.calibrate();
            CHECK(relaxed.is_calibrated() && optional.calibrations == 1);
        }},
        {"lifecycle", "explicit_calibration_and_configuration_preconditions", [] {
            TeleoperatorDevice device;
            FakeTeleoperator adapter(FakeTeleoperatorConfig{}, device);
            throws([&] { adapter.calibrate(); });
            throws([&] { adapter.configure(); });
            CHECK(!adapter.is_calibrated() && !adapter.is_connected() && device.events.empty());
            TeleoperatorConfig config; config.id = "keyboard_01";
            InputOnlyTeleoperator input(config);
            throws([&] { input.configure(); });
            CHECK(!input.is_connected());
        }},
        {"lifecycle", "initialization_failures_and_recovery", [] {
            for (auto fault : {&TeleoperatorDevice::fail_open, &TeleoperatorDevice::fail_calibration,
                               &TeleoperatorDevice::fail_configuration}) {
                TeleoperatorDevice device;
                device.*fault = true;
                FakeTeleoperator adapter(FakeTeleoperatorConfig{}, device);
                throws([&] { adapter.connect(); });
                CHECK(!adapter.is_connected() && device.resources == 0);
                CHECK(device.stops == 1 && device.releases == 1);
                if (fault == &TeleoperatorDevice::fail_calibration) CHECK(!adapter.is_calibrated());
                device.*fault = false;
                adapter.connect();
                CHECK(adapter.is_connected() && device.resources == 1);
            }
        }},
        {"lifecycle", "runtime_calibration_and_configuration_failure", [] {
            for (const bool calibration : {false, true}) {
                TeleoperatorDevice device;
                FakeTeleoperator adapter(FakeTeleoperatorConfig{}, device);
                adapter.connect();
                if (calibration) {
                    device.fail_calibration = true;
                    throws([&] { adapter.calibrate(); });
                    CHECK(!adapter.is_calibrated());
                } else {
                    device.fail_configuration = true;
                    throws([&] { adapter.configure(); });
                }
                CHECK(!adapter.is_connected() && device.resources == 0 && device.releases == 1);
            }
        }},
        {"lifecycle", "disconnected_rejection_has_priority", [] {
            TeleoperatorDevice device;
            FakeTeleoperator adapter(FakeTeleoperatorConfig{}, device);
            for (const bool reconnect : {false, true}) {
                if (reconnect) { adapter.connect(); adapter.disconnect(); }
                throws([&] { adapter.get_action(); });
                throws([&] { adapter.send_feedback({}); });
                throws([&] { adapter.send_feedback(feedback()); });
                CHECK(device.reads == 0 && device.writes == 0 && device.resources == 0);
            }
        }},
        {"lifecycle", "observed_link_loss", [] {
            TeleoperatorDevice device;
            FakeTeleoperator adapter(FakeTeleoperatorConfig{}, device);
            adapter.connect();
            device.online = false;
            CHECK(adapter.is_connected());
            throws([&] { adapter.get_action(); });
            CHECK(!adapter.is_connected() && device.resources == 0 && device.releases == 1);
            CHECK(device.reads == 0);
        }},
        {"lifecycle", "shutdown_failure_and_polymorphic_destruction", [] {
            for (const bool explicit_disconnect : {false, true}) {
                TeleoperatorDevice device;
                {
                    std::unique_ptr<Teleoperator> adapter = std::make_unique<FakeTeleoperator>(FakeTeleoperatorConfig{}, device);
                    adapter->connect();
                    adapter->send_feedback(feedback());
                    device.fail_stop = true;
                    if (explicit_disconnect) {
                        adapter->disconnect();
                        adapter->disconnect();
                        CHECK(!adapter->is_connected() && device.resources == 0);
                    }
                }
                CHECK(device.resources == 0 && device.releases == 1 && device.stops == 1);
                CHECK(device.stop_failures == 1 && device.feedback_enabled);
            }
            TeleoperatorDevice device;
            {
                FakeTeleoperator adapter(FakeTeleoperatorConfig{}, device);
                adapter.connect();
                adapter.send_feedback(feedback());
            }
            CHECK(!device.feedback_enabled && device.resources == 0 && device.stop_failures == 0);
        }},
        {"action", "complete_snapshot_and_owned_values", [] {
            TeleoperatorDevice device;
            FakeTeleoperator adapter(FakeTeleoperatorConfig{}, device);
            adapter.connect();
            const auto first = adapter.get_action();
            CHECK(first == device.sample && device.reads == 1);
            device.sample.at("shoulder_pan.pos") = 2.0;
            const auto second = adapter.get_action();
            CHECK(std::get<double>(second.at("shoulder_pan.pos")) == 2.0 && device.reads == 2);
            adapter.disconnect();
            CHECK(std::get<double>(first.at("shoulder_pan.pos")) == 1.0);
            CHECK(std::get<float>(first.at("gripper.pos")) == 0.5f);
        }},
        {"action", "invalid_or_unavailable_sample", [] {
            TeleoperatorDevice device;
            FakeTeleoperator adapter(FakeTeleoperatorConfig{}, device);
            adapter.connect();
            const auto valid = adapter.get_action();
            for (const auto& invalid : invalid_values(valid)) {
                device.sample = invalid;
                throws([&] { adapter.get_action(); });
            }
            device.sample = valid;
            device.sample_available = false;
            throws([&] { adapter.get_action(); });
            CHECK(adapter.is_connected() && device.writes == 0);
            device.sample_available = true;
            CHECK(adapter.get_action() == valid);
        }},
        {"feedback", "valid_feedback_and_hardware_limits", [] {
            TeleoperatorDevice device;
            FakeTeleoperator adapter(FakeTeleoperatorConfig{}, device);
            adapter.connect();
            const auto command = feedback();
            adapter.send_feedback(command);
            CHECK(device.sent == command && command == feedback() && device.writes == 2);
            const TeleoperatorFeedback excessive{{"gripper.force", 9.0}, {"handle.vibration", 2.0f}};
            adapter.send_feedback(excessive);
            CHECK(std::get<double>(device.sent.at("gripper.force")) == 5.0);
            CHECK(std::get<float>(device.sent.at("handle.vibration")) == 1.0f);
            CHECK(std::get<double>(excessive.at("gripper.force")) == 9.0 && device.writes == 4);
        }},
        {"feedback", "invalid_feedback_before_any_write", [] {
            TeleoperatorDevice device;
            FakeTeleoperator adapter(FakeTeleoperatorConfig{}, device);
            adapter.connect();
            for (const auto& invalid : invalid_values(feedback())) {
                throws<std::invalid_argument>([&] { adapter.send_feedback(invalid); });
                CHECK(device.writes == 0 && device.sent.empty() && adapter.is_connected());
            }
        }},
        {"feedback", "input_only_feedback_rules", [] {
            TeleoperatorConfig config; config.id = "keyboard_01";
            InputOnlyTeleoperator adapter(config);
            for (const bool reconnect : {false, true}) {
                if (reconnect) { adapter.connect(); adapter.disconnect(); }
                throws([&] { adapter.send_feedback({}); });
                throws([&] { adapter.send_feedback(feedback()); });
                throws([&] { adapter.get_action(); });
            }
            adapter.connect();
            adapter.send_feedback({});
            throws<std::invalid_argument>([&] { adapter.send_feedback(feedback()); });
            CHECK(adapter.is_connected());
        }},
        {"feedback", "unsafe_reference", [] {
            TeleoperatorDevice device;
            FakeTeleoperator adapter(FakeTeleoperatorConfig{}, device);
            adapter.connect();
            device.safe_reference = false;
            throws([&] { adapter.send_feedback(feedback()); });
            CHECK(device.writes == 0 && device.sent.empty());
        }},
        {"feedback", "link_loss_and_partial_write", [] {
            for (const bool partial : {false, true}) {
                TeleoperatorDevice device;
                FakeTeleoperator adapter(FakeTeleoperatorConfig{}, device);
                adapter.connect();
                if (partial) device.fail_second_write = true;
                else device.online = false;
                throws([&] { adapter.send_feedback(feedback()); });
                CHECK(!adapter.is_connected() && device.resources == 0 && device.releases == 1);
                CHECK(device.writes == (partial ? 1 : 0));
                if (partial) {
                    CHECK(device.sent.size() == 1 && std::get<double>(device.sent.at("gripper.force")) == 2.0);
                    CHECK(!device.feedback_enabled);
                } else CHECK(device.sent.empty());
            }
        }},
        {"calibration", "offline_identity_and_configuration_snapshot", [] {
            CalibrationFixture f;
            FakeTeleoperator adapter(f.config, f.device);
            CHECK(adapter.id() == "leader_01" && adapter.teleoperator_type() == "fake_teleoperator");
            CHECK(adapter.config().id == f.config.id && adapter.calibration_dir() == f.config.calibration_dir);
            const auto original_path = adapter.calibration_fpath();
            CHECK(original_path == f.config.calibration_dir / "fake_teleoperator" / "leader_01.json");
            CHECK(!fs::exists(f.config.calibration_dir) && f.device.resources == 0);
            f.config.id = "leader_02";
            FakeTeleoperator other(f.config, f.device);
            CHECK(other.calibration_fpath() != original_path && adapter.id() == "leader_01");
            f.config.calibration_dir = f.path / "changed";
            CHECK(adapter.calibration_fpath() == original_path);
            f.config.calibration_dir.clear();
            FakeTeleoperator default_root(f.config, f.device);
            CHECK(default_root.calibration_dir() == fs::absolute("calibration/teleoperators").lexically_normal());
            f.config.calibration_dir = fs::relative(f.path, fs::current_path()) / "a" / ".." / "relative";
            FakeTeleoperator relative(f.config, f.device);
            CHECK(relative.calibration_dir() == f.path / "relative");
            for (const auto* id : {"", ".", "..", "../escape", "a/b", "a\\b", "a:b", "a?", "a.", "a ", "a\n"}) {
                f.config.id = id;
                throws<std::invalid_argument>([&] { FakeTeleoperator invalid(f.config, f.device); });
            }
            CHECK(!fs::exists(f.path / "relative"));
        }},
        {"calibration", "lifecycle_never_forces_file_io", [] {
            CalibrationFixture f;
            FakeTeleoperator adapter(f.config, f.device);
            adapter.connect();
            CHECK(adapter.is_calibrated() && adapter.table().size() == 2);
            CHECK(!fs::exists(f.config.calibration_dir));
            adapter.disconnect();
            fs::create_directories(adapter.calibration_fpath().parent_path());
            write_file(adapter.calibration_fpath(), "invalid");
            FakeTeleoperator with_unused_file(f.config, f.device);
            CHECK(with_unused_file.table().empty());
            with_unused_file.connect();
            with_unused_file.calibrate();
            CHECK(read_file(adapter.calibration_fpath()) == "invalid");
            const auto table = with_unused_file.table();
            f.device.fail_calibration = true;
            throws([&] { with_unused_file.calibrate(); });
            CHECK(same_calibration(table, with_unused_file.table()) && !with_unused_file.is_calibrated());
            CHECK(read_file(adapter.calibration_fpath()) == "invalid");
            InputOnlyTeleoperator input(f.config);
            CHECK(!fs::exists(input.calibration_fpath()));
            input.calibrate(); input.connect(); input.disconnect();
            CHECK(!fs::exists(input.calibration_fpath().parent_path()));
            fs::create_directories(input.calibration_fpath().parent_path());
            write_file(input.calibration_fpath(), "invalid");
            InputOnlyTeleoperator unused(f.config);
            unused.connect(); unused.calibrate();
            CHECK(unused.is_calibrated() && read_file(unused.calibration_fpath()) == "invalid");
        }},
        {"calibration", "explicit_persistence_round_trip_and_hardware_applicability", [] {
            CalibrationFixture f;
            FakeTeleoperator adapter(f.config, f.device);
            adapter.load_calibration(COROBOT_EXAMPLE_TELEOPERATOR_CALIBRATION);
            CHECK(adapter.is_calibrated() && !adapter.is_connected() && f.device.resources == 0);
            const auto original_table = adapter.table();
            adapter.save_calibration();
            const auto path = adapter.calibration_fpath();
            const auto original_file = read_file(path);
            const auto document = Json::parse(original_file);
            CHECK(document.at("teleoperator_type") == "fake_teleoperator" && !document.contains("robot_type"));
            CHECK(document.at("schema_version") == 1 && document.at("id") == adapter.id());
            const auto explicit_path = f.path / "exports" / "explicit.json";
            adapter.save_calibration(explicit_path);
            CHECK(read_file(explicit_path) == original_file && adapter.calibration_fpath() == path);
            FakeTeleoperator loaded(f.config, f.device);
            CHECK(loaded.table().empty());
            loaded.load_calibration();
            CHECK(same_calibration(loaded.table(), original_table) && loaded.is_calibrated());
            CHECK(f.device.resources == 0 && f.device.events.empty());
            loaded.connect(); CHECK(f.device.calibrations == 0); loaded.disconnect();
            loaded.table().at("gripper").drive_mode = 7;
            loaded.save_calibration(explicit_path);
            loaded.load_calibration(explicit_path);
            CHECK(!loaded.is_calibrated());
            throws([&] { loaded.connect(false); });
            CHECK(f.device.resources == 0);
            loaded.load_calibration();
            CHECK(same_calibration(loaded.table(), original_table));
        }},
        {"calibration", "invalid_files_preserve_entire_table", [] {
            CalibrationFixture f;
            FakeTeleoperator adapter(f.config, f.device);
            adapter.load_calibration(COROBOT_EXAMPLE_TELEOPERATOR_CALIBRATION);
            const auto original_table = adapter.table();
            const auto original = Json::parse(read_file(COROBOT_EXAMPLE_TELEOPERATOR_CALIBRATION));
            const auto path = f.path / "invalid.json";
            const std::vector<std::function<void(Json&)>> corruptions{
                [](Json& j) { j["schema_version"] = 2; },
                [](Json& j) { j["schema_version"] = 1.5; },
                [](Json& j) { j["teleoperator_type"] = "other"; },
                [](Json& j) { j["id"] = "other"; },
                [](Json& j) { j["robot_type"] = j["teleoperator_type"]; j.erase("teleoperator_type"); },
                [](Json& j) { j["motors"] = Json::array(); },
                [](Json& j) { j["motors"]["gripper"]["id"] = 2; },
                [](Json& j) { j["motors"]["gripper"]["id"] = -1; },
                [](Json& j) { j["motors"]["gripper"]["id"] = 1.5; },
                [](Json& j) { j["motors"]["gripper"]["id"] = std::numeric_limits<std::uint64_t>::max(); },
                [](Json& j) { j["motors"]["gripper"]["drive_mode"] = -1; },
                [](Json& j) { j["motors"]["gripper"]["drive_mode"] = 0.5; },
                [](Json& j) { j["motors"]["gripper"]["drive_mode"] = std::numeric_limits<std::uint64_t>::max(); },
                [](Json& j) { j["motors"]["gripper"]["range_min"] = 2; },
                [](Json& j) { j["motors"]["gripper"]["range_max"] = -3; },
                [](Json& j) { j["motors"]["gripper"]["homing_offset"] = "bad"; },
                [](Json& j) { j["motors"]["gripper"]["range_min"] = nullptr; },
                [](Json& j) { j["motors"]["gripper"]["unit"] = ""; },
                [](Json& j) { j["motors"]["gripper"].erase("homing_offset"); },
                [](Json& j) { j["motors"][""] = j["motors"]["gripper"]; j["motors"].erase("gripper"); }
            };
            for (const auto& corrupt : corruptions) {
                auto document = original;
                corrupt(document);
                write_file(path, document.dump());
                throws([&] { adapter.load_calibration(path); });
                CHECK(same_calibration(adapter.table(), original_table));
            }
            const auto motor = original.at("motors").at("gripper").dump();
            const auto shoulder = original.at("motors").at("shoulder_pan").dump();
            const std::string identity = "{\"schema_version\":1,\"teleoperator_type\":\"fake_teleoperator\","
                                         "\"id\":\"leader_01\",\"motors\":";
            const std::vector<std::string> malformed{
                "{", "{\"x\":1e9999}",
                "{\"id\":\"leader_01\"," + original.dump().substr(1),
                identity + "{\"gripper\":" + motor + ",\"gripper\":" + motor +
                    ",\"shoulder_pan\":" + shoulder + "}}",
                identity + "{\"gripper\":{\"id\":1," + motor.substr(1) +
                    ",\"shoulder_pan\":" + shoulder + "}}"
            };
            for (const auto& content : malformed) {
                write_file(path, content);
                throws([&] { adapter.load_calibration(path); });
                CHECK(same_calibration(adapter.table(), original_table));
            }
            throws([&] { adapter.load_calibration(f.path / "missing.json"); });
            CHECK(same_calibration(adapter.table(), original_table) && f.device.resources == 0);
        }},
        {"calibration", "failed_save_preserves_file_and_foreign_staging", [] {
            CalibrationFixture f;
            FakeTeleoperator adapter(f.config, f.device);
            adapter.load_calibration(COROBOT_EXAMPLE_TELEOPERATOR_CALIBRATION);
            adapter.save_calibration();
            const auto path = adapter.calibration_fpath();
            const auto original = read_file(path);
            const auto table = adapter.table();
            for (const double invalid : {std::numeric_limits<double>::quiet_NaN(),
                                         std::numeric_limits<double>::infinity()}) {
                adapter.table().at("gripper").homing_offset = invalid;
                throws([&] { adapter.save_calibration(); });
                CHECK(read_file(path) == original);
            }
            adapter.table() = table;
            adapter.table().at("gripper").homing_offset = 0.25;
            auto staging = path; staging += ".tmp";
            fs::create_directory(staging);
            write_file(staging / "owner", "existing");
            throws([&] { adapter.save_calibration(); });
            CHECK(read_file(path) == original && read_file(staging / "owner") == "existing");
            fs::remove(staging / "owner"); fs::remove(staging);
#ifdef _WIN32
            {
                LockedFile lock(path);
                throws([&] { adapter.save_calibration(); });
                CHECK(read_file(path) == original && !fs::exists(staging));
            }
#endif
            const auto blocked = f.path / "blocked";
            write_file(blocked, "keep");
            throws([&] { adapter.save_calibration(blocked / "output.json"); });
            CHECK(read_file(blocked) == "keep" && read_file(path) == original);
            adapter.save_calibration();
            CHECK(read_file(path) != original && !fs::exists(staging));
            adapter.load_calibration();
            CHECK(adapter.table().at("gripper").homing_offset == 0.25);
        }}
    };
    int executed = 0;
    for (const auto& test : tests) {
        if (argc > 1 && test.suite != std::string(argv[1])) continue;
        try { test.run(); }
        catch (const std::exception& e) {
            std::cerr << test.suite << '/' << test.name << ": " << e.what() << '\n';
            return 1;
        }
        ++executed;
        std::cout << "PASS " << test.suite << '/' << test.name << '\n';
    }
    return executed == 0 ? 2 : 0;
}
