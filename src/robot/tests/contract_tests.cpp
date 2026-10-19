/* 验证机器人类型、生命周期、观测、动作安全及标定持久化契约。 */
#include "fake_robot.hpp"
#include "corobot/safety.hpp"
#include <nlohmann/json.hpp>
#include <chrono>
#include <cmath>
#include <fstream>
#include <functional>
#include <iostream>
#include <limits>
#include <type_traits>
#ifdef _WIN32
#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif

using namespace corobot;
using namespace corobot::test;
namespace fs = std::filesystem;
using Json = nlohmann::json;
static_assert(std::is_abstract_v<Robot> && !std::is_abstract_v<FakeRobot>);
static_assert(std::has_virtual_destructor_v<Robot> && std::is_nothrow_destructible_v<Robot>);
static_assert(!std::is_copy_constructible_v<FakeRobot> && !std::is_move_constructible_v<FakeRobot>);
static_assert(std::is_same_v<FakeRobot::config_class, FakeConfig>);
static_assert(!std::is_constructible_v<FakeRobot, RobotConfig, Device&>);
static_assert(noexcept(std::declval<Robot&>().disconnect()));
static_assert(noexcept(std::declval<const Robot&>().is_connected()));
static_assert(noexcept(std::declval<const Robot&>().is_calibrated()));

#define CHECK(...) do { if (!(__VA_ARGS__)) throw std::runtime_error( \
    std::string("line ") + std::to_string(__LINE__) + ": " #__VA_ARGS__); } while (false)
template<class E = std::runtime_error, class F> void throws(F&& fn) {
    try { fn(); } catch (const E&) { return; }
    throw std::runtime_error("Expected exception");
}
/*
 * 为单个测试管理独立标定目录和设备状态，退出时清理目录。
 * 同一进程中的测试须串行执行。
 */
struct Fixture {
    fs::path parent = fs::current_path();
    fs::path path;
    FakeConfig config;
    Device device;
    Fixture() {
        static unsigned sequence = 0;
        path = parent / ("corobot-test-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) +
                         "-" + std::to_string(sequence++));
        if (!fs::create_directory(path)) throw std::runtime_error("Test directory exists");
        config.id = "arm_01"; config.calibration_dir = path;
    }
    ~Fixture() {
        std::error_code ignored;
        if (path.parent_path() == parent && path.filename().string().find("corobot-test-") == 0)
            fs::remove_all(path, ignored);
    }
};
std::string read(const fs::path& path) {
    std::ifstream input(path); input.exceptions(std::ios::badbit);
    if (!input) throw std::runtime_error("Cannot read test file");
    return {std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
}
void write(const fs::path& path, const std::string& text) {
    std::ofstream output; output.exceptions(std::ios::failbit | std::ios::badbit);
    output.open(path); output << text; output.close();
}
/* 直接继承默认标定行为，验证无需标定的设备只实现核心硬件接口即可接入。 */
class NoCalibrationRobot final : public Robot {
public:
    using config_class = RobotConfig;
    explicit NoCalibrationRobot(const RobotConfig& config) : Robot(config, "no_calibration") {}
    void connect(bool calibrate = true) override {
        if (calibrate && !is_calibrated()) this->calibrate();
        configure();
        connected_ = true;
    }
    void disconnect() noexcept override { connected_ = false; }
    bool is_connected() const noexcept override { return connected_; }
    void configure() override {}
    FeatureMap observation_features() const override { return {}; }
    FeatureMap action_features() const override { return {}; }
    RobotObservation get_observation() override { require_connected(); return {}; }
    RobotAction send_action(const RobotAction& action) override {
        require_connected(); validate_action(action, action_features()); return action;
    }
private:
    bool connected_ = false;
};
static_assert(!std::is_abstract_v<NoCalibrationRobot>);

struct Test { const char* suite; const char* name; std::function<void()> run; };
int main(int argc, char** argv) {
    const std::vector<Test> tests{
        {"types", "offline_metadata_and_schema", [] {
            Fixture f; FakeRobot robot(f.config, f.device);
            CHECK(!fs::exists(robot.calibration_fpath().parent_path()));
            CHECK(robot.robot_type() == "fake_robot" && robot.id() == "arm_01" && robot.supports_position_hold());
            CHECK(robot.calibration_fpath() == f.path / "fake_robot" / "arm_01.json");
            CHECK(robot.observation_features().at("laptop").shape == std::vector<std::size_t>({1, 1, 3}));
            CHECK(robot.action_features().size() == 2 && f.device.resources == 0);
            f.config.id = "arm_02"; FakeRobot other(f.config, f.device);
            CHECK(other.calibration_fpath() != robot.calibration_fpath());
        }},
        {"types", "path_components", [] {
            Fixture f;
            for (auto id : {"", "..", "../escape", "a/b", "a\\b", "a:b"}) {
                f.config.id = id;
                throws<std::invalid_argument>([&] { FakeRobot robot(f.config, f.device); });
            }
        }},
        {"lifecycle", "connect_disconnect_and_raii", [] {
            Fixture f;
            {
                std::unique_ptr<Robot> robot = std::make_unique<FakeRobot>(f.config, f.device);
                throws([&] { robot->get_observation(); }); throws([&] { robot->send_action({}); });
                robot->connect(); robot->connect();
                CHECK(robot->is_connected() && f.device.resources == 1 && f.device.calibrations == 1);
                CHECK(f.device.configurations == 1);
                robot->configure(); CHECK(f.device.configurations == 2);
                robot->disconnect(); robot->disconnect();
                CHECK(f.device.resources == 0 && f.device.stops == 1);
                robot->connect(); CHECK(f.device.calibrations == 1);
            }
            CHECK(f.device.resources == 0 && f.device.stops == 2);
        }},
        {"lifecycle", "calibration_policy", [] {
            Fixture f; FakeRobot robot(f.config, f.device);
            throws([&] { robot.calibrate(); }); throws([&] { robot.configure(); });
            throws([&] { robot.connect(false); }); CHECK(f.device.calibrations == 0 && f.device.resources == 0);
            f.config.needs_calibration = false;
            FakeRobot natural(f.config, f.device); natural.calibrate(); natural.connect();
            CHECK(natural.is_calibrated() && f.device.calibrations == 0);
        }},
        {"lifecycle", "calibration_is_optional", [] {
            Fixture f;
            f.config.calibration_dir = f.path / "optional";
            NoCalibrationRobot robot(f.config);
            CHECK(!fs::exists(f.config.calibration_dir));
            robot.calibrate();
            CHECK(robot.is_calibrated());
            robot.connect();
            CHECK(robot.is_connected() && robot.get_observation().empty() && robot.send_action({}).empty());
            robot.disconnect();
            CHECK(!fs::exists(f.config.calibration_dir));

            fs::create_directories(robot.calibration_fpath().parent_path());
            write(robot.calibration_fpath(), "invalid");
            NoCalibrationRobot with_stale_file(f.config);
            with_stale_file.connect(false);
            CHECK(with_stale_file.is_connected() && read(robot.calibration_fpath()) == "invalid");

            f.config.needs_calibration = false;
            fs::create_directories(f.config.calibration_dir / "fake_robot");
            write(f.config.calibration_dir / "fake_robot" / "arm_01.json", "invalid");
            FakeRobot natural(f.config, f.device);
            natural.connect(false);
            CHECK(natural.is_connected() && natural.table().empty() && f.device.calibrations == 0);
            CHECK(natural.send_action(FakeRobot::action()) == f.device.sent);
        }},
        {"lifecycle", "failure_cleanup", [] {
            Fixture f; FakeRobot robot(f.config, f.device);
            f.device.fail_calibration = true; throws([&] { robot.connect(); });
            CHECK(robot.table().empty() && !robot.is_calibrated() && f.device.resources == 0);
            f.device.fail_calibration = false; f.device.fail_configuration = true;
            throws([&] { robot.connect(); }); CHECK(!robot.is_connected() && f.device.resources == 0);
            f.device.fail_configuration = false; robot.connect();
            f.device.fail_calibration = true; throws([&] { robot.calibrate(); });
            CHECK(!robot.table().empty() && !robot.is_calibrated() && !robot.is_connected());
            f.device.fail_calibration = false; robot.connect(); f.device.online = false;
            throws([&] { robot.get_observation(); }); CHECK(!robot.is_connected() && f.device.resources == 0);
        }},
        {"observation", "flat_snapshot_and_image_ownership", [] {
            Fixture f; RobotObservation held;
            {
                FakeRobot robot(f.config, f.device); robot.connect(); held = robot.get_observation();
                CHECK(held.size() == robot.observation_features().size());
                CHECK(std::get<double>(held.at("shoulder_pan.pos")) == 1);
                auto next = robot.get_observation(); std::get<ImageFrame>(next.at("laptop")).data[0] = std::byte{9};
                f.device.sample_available = false; throws([&] { robot.get_observation(); });
            }
            CHECK(std::get<ImageFrame>(held.at("laptop")).data[0] == std::byte{1});
            ImageFrame depth{ScalarType::Float32, {1, 1, 1}, std::vector<std::byte>(sizeof(float))};
            CHECK(depth.data.size() == sizeof(float));
        }},
        {"safety", "invalid_commands_do_not_write", [] {
            Fixture f; FakeRobot robot(f.config, f.device); robot.connect();
            for (int mode = 0; mode < 5; ++mode) {
                auto action = FakeRobot::action();
                if (mode == 0) action.erase("gripper.pos");
                if (mode == 1) action.emplace("unknown", 0.0);
                if (mode == 2) action.at("gripper.pos") = 1.0f;
                if (mode == 3) action.at("gripper.pos") = std::numeric_limits<double>::quiet_NaN();
                if (mode == 4) action.at("gripper.pos") = std::numeric_limits<double>::infinity();
                throws<std::invalid_argument>([&] { robot.send_action(action); });
            }
            CHECK(f.device.writes == 0 && robot.is_connected());
            validate_action({}, {});
            validate_action({{"velocity", 1.0f}}, {{"velocity", {ScalarType::Float32, {}, "rad/s"}}});
        }},
        {"safety", "limits_and_actual_targets", [] {
            CHECK(ensure_safe_goal_position(9, 1, {-2, 2, 0.125}) == 1.125);
            CHECK(ensure_safe_goal_position(-9, 1, {-2, 2, 0.125}) == 0.875);
            CHECK(ensure_safe_goal_position(9, 1, {-2, 2, 0}) == 1);
            CHECK(ensure_safe_goal_position(9, 1.9, {-2, 2, 1}) == 2);
            CHECK(clamp_command(-9, {-1, 1}) == -1);
            throws([] { ensure_safe_goal_position(1, 9, {-2, 2, 0.1}); });
            throws([] { ensure_safe_goal_position(1, 0, {-2, 2, -1}); });
            throws([] { ensure_safe_goal_position(1, std::numeric_limits<double>::quiet_NaN(), {-2, 2, 1}); });
            Fixture f; FakeRobot robot(f.config, f.device); robot.connect();
            const auto request = FakeRobot::action(); const auto sent = robot.send_action(request);
            CHECK(sent == f.device.sent && request == FakeRobot::action());
            CHECK(std::get<double>(sent.at("gripper.pos")) <= 1.1);
        }},
        {"safety", "unavailable_state_and_partial_write", [] {
            Fixture f; FakeRobot robot(f.config, f.device); robot.connect();
            f.device.position_available = false; throws([&] { robot.send_action(FakeRobot::action()); });
            CHECK(f.device.writes == 0);
            f.device.position_available = true; f.device.fail_second_write = true;
            throws([&] { robot.send_action(FakeRobot::action()); });
            CHECK(f.device.writes == 1 && !robot.is_connected() && f.device.resources == 0);
        }},
        {"calibration", "constructor_load_and_round_trip", [] {
            Fixture f; FakeRobot robot(f.config, f.device);
            robot.load_calibration(COROBOT_EXAMPLE_CALIBRATION); robot.save_calibration();
            const auto path = robot.calibration_fpath(); const auto original = read(path);
            FakeRobot loaded(f.config, f.device);
            CHECK(loaded.is_calibrated() && loaded.table().at("gripper").homing_offset == 0.5);
            CHECK(f.device.resources == 0);
            loaded.connect(); CHECK(f.device.calibrations == 0); loaded.disconnect();
            loaded.table().at("gripper").homing_offset = 0.25;
            loaded.save_calibration(); CHECK(read(path) != original);
            const auto alternate = f.path / "export.json"; loaded.save_calibration(alternate);
            CHECK(loaded.calibration_fpath() == path && read(alternate) == read(path));
            loaded.table().at("gripper").drive_mode = 7; loaded.save_calibration();
            FakeRobot mismatch(f.config, f.device);
            CHECK(!mismatch.is_calibrated()); throws([&] { mismatch.connect(false); });
        }},
        {"calibration", "malformed_data_preserves_table", [] {
            Fixture f; FakeRobot robot(f.config, f.device);
            robot.load_calibration(COROBOT_EXAMPLE_CALIBRATION);
            const auto original = Json::parse(read(COROBOT_EXAMPLE_CALIBRATION));
            const auto path = f.path / "invalid.json";
            for (int mode = 0; mode < 10; ++mode) {
                auto j = original;
                if (mode == 0) j["id"] = "other";
                if (mode == 1) j["schema_version"] = 2;
                if (mode == 2) j["motors"]["gripper"]["range_min"] = 10;
                if (mode == 3) j["motors"]["gripper"]["id"] = 2;
                if (mode == 4) j["motors"]["gripper"]["id"] = 1.5;
                if (mode == 5) j["motors"]["gripper"]["id"] = std::numeric_limits<std::uint64_t>::max();
                if (mode == 6) j["motors"]["gripper"].erase("homing_offset");
                if (mode == 7) j["motors"]["gripper"]["range_min"] = "invalid";
                if (mode == 8) j["motors"]["gripper"]["id"] = -1;
                if (mode == 9) j["schema_version"] = 1.5;
                write(path, j.dump()); throws([&] { robot.load_calibration(path); });
                CHECK(robot.table().at("gripper").homing_offset == 0.5 && robot.table().size() == 2);
            }
            for (const auto* text : {"{", "{\"id\":1,\"id\":2}", "{\"x\":1e9999}"}) {
                write(path, text); throws([&] { robot.load_calibration(path); });
            }
            throws([&] { robot.load_calibration(f.path / "missing"); });
            fs::create_directories(robot.calibration_fpath().parent_path());
            write(robot.calibration_fpath(), "invalid");
            throws([&] { FakeRobot broken(f.config, f.device); }); CHECK(f.device.resources == 0);
        }},
        {"calibration", "failed_save_preserves_file", [] {
            Fixture f; FakeRobot robot(f.config, f.device);
            robot.load_calibration(COROBOT_EXAMPLE_CALIBRATION); robot.save_calibration();
            const auto path = robot.calibration_fpath(); const auto original = read(path);
            robot.table().at("gripper").range_min = std::numeric_limits<double>::quiet_NaN();
            throws([&] { robot.save_calibration(); }); CHECK(read(path) == original);
            robot.load_calibration(); robot.table().at("gripper").homing_offset = 0.25;
            auto staging = path; staging += ".tmp";
            fs::create_directory(staging); write(staging / "owner", "existing");
            throws([&] { robot.save_calibration(); });
            CHECK(read(path) == original && read(staging / "owner") == "existing");
            fs::remove(staging / "owner"); fs::remove(staging);
#ifdef _WIN32
            HANDLE lock = CreateFileW(path.c_str(), GENERIC_READ, FILE_SHARE_READ, nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
            CHECK(lock != INVALID_HANDLE_VALUE);
            bool failed = false;
            try { robot.save_calibration(); } catch (const std::runtime_error&) { failed = true; }
            CloseHandle(lock);
            CHECK(failed && read(path) == original && !fs::exists(staging));
#endif
            robot.save_calibration(); CHECK(read(path) != original && !fs::exists(staging));
        }}
    };
    int count = 0, failed = 0;
    for (const auto& test : tests) {
        if (argc > 1 && std::string(argv[1]) != "all" && std::string(argv[1]) != test.suite) continue;
        ++count;
        try { test.run(); std::cout << "PASS " << test.name << '\n'; }
        catch (const std::exception& e) { ++failed; std::cerr << "FAIL " << test.name << ": " << e.what() << '\n'; }
    }
    std::cout << count - failed << '/' << count << " passed\n";
    return count > 0 && failed == 0 ? 0 : 1;
}
