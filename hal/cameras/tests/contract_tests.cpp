#include "fake_camera.hpp"
#include <algorithm>
#include <cstring>
#include <filesystem>
#include <functional>
#include <iostream>
#include <limits>
#include <memory>
#include <type_traits>

using namespace corobot;
using namespace corobot::test;
using namespace std::chrono_literals;

static_assert(std::is_abstract_v<Camera> && !std::is_abstract_v<FakeCamera>);
static_assert(std::is_abstract_v<DepthCamera> && !std::is_abstract_v<FakeDepthCamera>);
static_assert(std::has_virtual_destructor_v<Camera> && std::is_nothrow_destructible_v<Camera>);
static_assert(std::has_virtual_destructor_v<DepthCamera>);
static_assert(!std::is_copy_constructible_v<FakeCamera> && !std::is_move_constructible_v<FakeCamera>);
static_assert(!std::is_copy_assignable_v<FakeCamera> && !std::is_move_assignable_v<FakeCamera>);
static_assert(std::is_same_v<FakeCamera::config_class, FakeCameraConfig>);
static_assert(std::is_same_v<FakeDepthCamera::config_class, FakeDepthConfig>);
static_assert(!std::is_constructible_v<FakeCamera, const CameraConfig&, CameraDevice&>);
static_assert(!std::is_constructible_v<FakeDepthCamera, const FakeCameraConfig&, CameraDevice&>);
static_assert(std::is_base_of_v<std::runtime_error, CameraTimeout>);
static_assert(std::is_constructible_v<ObservationValue, ImageFrame>);
static_assert(noexcept(std::declval<const Camera&>().is_connected()));
static_assert(noexcept(std::declval<Camera&>().disconnect()));
static_assert(noexcept(std::declval<const DepthCamera&>().use_depth()));

// 各探针仅实现六个接口，独立验证第七个接口不能遗漏。
template<int Missing> class InterfaceProbe : public Camera {};
template<class Base> struct WithFind : Base {
    /// 声明测试用设备发现。
    std::vector<CameraDeviceInfo> find_cameras() const override;
};
template<class Base> struct WithConnect : Base {
    /// 声明测试用连接。
    void connect(bool) override;
};
template<class Base> struct WithState : Base {
    /// 声明测试用就绪查询。
    bool is_connected() const noexcept override;
};
template<class Base> struct WithRead : Base {
    /// 声明测试用同步读取。
    ImageFrame read() override;
};
template<class Base> struct WithAsync : Base {
    /// 声明测试用异步读取。
    ImageFrame async_read(Milliseconds) override;
};
template<class Base> struct WithLatest : Base {
    /// 声明测试用缓存查看。
    ImageFrame read_latest(Milliseconds) override;
};
template<class Base> struct WithDisconnect : Base {
    /// 声明测试用断开。
    void disconnect() noexcept override;
};
template<int Missing>
using P0 = std::conditional_t<Missing == 0, InterfaceProbe<Missing>, WithFind<InterfaceProbe<Missing>>>;
template<int Missing> using P1 = std::conditional_t<Missing == 1, P0<Missing>, WithConnect<P0<Missing>>>;
template<int Missing> using P2 = std::conditional_t<Missing == 2, P1<Missing>, WithState<P1<Missing>>>;
template<int Missing> using P3 = std::conditional_t<Missing == 3, P2<Missing>, WithRead<P2<Missing>>>;
template<int Missing> using P4 = std::conditional_t<Missing == 4, P3<Missing>, WithAsync<P3<Missing>>>;
template<int Missing> using P5 = std::conditional_t<Missing == 5, P4<Missing>, WithLatest<P4<Missing>>>;
template<int Missing> using Probe = std::conditional_t<Missing == 6, P5<Missing>, WithDisconnect<P5<Missing>>>;
static_assert(std::is_abstract_v<Probe<0>> && std::is_abstract_v<Probe<1>> &&
              std::is_abstract_v<Probe<2>> && std::is_abstract_v<Probe<3>> &&
              std::is_abstract_v<Probe<4>> && std::is_abstract_v<Probe<5>> &&
              std::is_abstract_v<Probe<6>> && !std::is_abstract_v<Probe<7>>);

namespace {
#define CHECK(...) do { if (!(__VA_ARGS__)) throw std::runtime_error( \
    std::string("line ") + std::to_string(__LINE__) + ": " #__VA_ARGS__); } while (false)

// 验证异常类别，错误类别不能被成功路径掩盖。
template<class E = std::runtime_error, class F> void throws(F&& fn) {
    try { fn(); } catch (const E&) { return; }
    throw std::runtime_error("Expected exception was not thrown");
}

// 建立小型 RGB 图，每像素红通道依次递增，绿蓝通道用于验证通道交换。
ImageFrame rgb(std::size_t h = 2, std::size_t w = 3, unsigned first = 1) {
    ImageFrame image{ScalarType::UInt8, {h, w, 3}, std::vector<std::byte>(h * w * 3)};
    for (std::size_t p = 0; p < h * w; ++p) {
        image.data[p * 3] = static_cast<std::byte>(first + static_cast<unsigned>(p));
        image.data[p * 3 + 1] = std::byte{50};
        image.data[p * 3 + 2] = std::byte{100};
    }
    return image;
}

// 按值构造深度测试帧，不把字节数组强转为可能未对齐的 float 指针。
ImageFrame metric(float value) {
    ImageFrame frame{ScalarType::Float32, {1, 1, 1}, std::vector<std::byte>(sizeof(float))};
    std::memcpy(frame.data.data(), &value, sizeof(value));
    return frame;
}

// 安全提取第 |index| 个深度像素，用于验证米制数值。
float depth_value(const ImageFrame& frame, std::size_t index = 0) {
    float value;
    std::memcpy(&value, frame.data.data() + index * sizeof(float), sizeof(value));
    return value;
}

// 提取红通道顺序，让旋转测试使用独立的预期像素排列。
std::vector<unsigned> red(const ImageFrame& image) {
    std::vector<unsigned> values;
    for (std::size_t i = 0; i < image.data.size(); i += 3)
        values.push_back(std::to_integer<unsigned>(image.data[i]));
    return values;
}

// 检查离线配置快照和构造无副作用，包括当前目录未产生文件。
void configuration() {
    CameraDevice device;
    FakeCameraConfig config;
    const auto entries = [] {
        std::vector<std::filesystem::path> paths;
        for (const auto& entry : std::filesystem::directory_iterator(std::filesystem::current_path()))
            paths.push_back(entry.path());
        std::sort(paths.begin(), paths.end());
        return paths;
    };
    const auto before = entries();
    FakeCamera defaults(config, device);
    CHECK(!defaults.fps() && !defaults.width() && !defaults.height());
    CHECK(defaults.color_mode() == ColorMode::RGB && defaults.rotation() == Rotation::None);
    config.fps = 30;
    config.width = 640;
    config.height = 480;
    config.color_mode = ColorMode::BGR;
    config.rotation = Rotation::Clockwise90;
    FakeCamera saved(config, device);
    config.fps = 60;
    config.width = 1;
    CHECK(saved.fps() == 30 && saved.width() == 640 && saved.height() == 480);
    CHECK(saved.config().color_mode == ColorMode::BGR && saved.rotation() == Rotation::Clockwise90);
    CHECK(saved.camera_type() == "fake" && !saved.is_connected());
    CHECK(device.opens == 0 && device.probes == 0 && device.captures == 0);
    CHECK(entries() == before);
}

// 覆盖公共配置所有非法输入和各字段独立可选的有效边界。
void invalid_configuration() {
    CameraDevice device;
    for (double fps : {0.0, -1.0, std::numeric_limits<double>::infinity(),
                       std::numeric_limits<double>::quiet_NaN()}) {
        FakeCameraConfig config;
        config.fps = fps;
        throws<std::invalid_argument>([&] { FakeCamera camera(config, device); });
    }
    for (int size : {0, -1}) {
        FakeCameraConfig config;
        config.width = size;
        throws<std::invalid_argument>([&] { FakeCamera camera(config, device); });
        config.width.reset();
        config.height = size;
        throws<std::invalid_argument>([&] { FakeCamera camera(config, device); });
    }
    FakeCameraConfig config;
    config.color_mode = static_cast<ColorMode>(99);
    throws<std::invalid_argument>([&] { FakeCamera camera(config, device); });
    config.color_mode = ColorMode::RGB;
    config.rotation = static_cast<Rotation>(45);
    throws<std::invalid_argument>([&] { FakeCamera camera(config, device); });
    config.rotation = Rotation::None;
    config.type.clear();
    throws<std::invalid_argument>([&] { FakeCamera camera(config, device); });
    config.type = "test/type";
    config.fps = 0.5;
    config.width = 1;
    FakeCamera valid(config, device);
    CHECK(valid.width() == 1 && !valid.height() && valid.fps() == 0.5);
    CHECK(device.opens == 0 && device.probes == 0);
}

// 发现失败与空列表具有不同结果，临时资源和既有缓存均保持正确。
void discovery() {
    CameraDevice device;
    FakeCamera camera({}, device);
    Camera& api = camera;
    const auto found = api.find_cameras();
    CHECK(found.size() == 2 && found[0].id == "0" && found[1].name.empty());
    CHECK(!api.is_connected() && device.probe_handles == 0);
    camera.connect(false);
    camera.publish({1, rgb()});
    device.devices.clear();
    CHECK(api.find_cameras().empty());
    device.discovery_failure = true;
    throws([&] { api.find_cameras(); });
    CHECK(device.probe_handles == 0 && device.handles == 1);
    CHECK(api.async_read(0ms).data == rgb().data);
    CHECK(api.read_latest().data == rgb().data && device.captures == 1);
}

// 验证预热首帧、重复连接及无预热空缓存的可观察行为。
void connection() {
    CameraDevice device;
    FakeCamera camera({}, device);
    Camera& api = camera;
    camera.enqueue({1, rgb()});
    api.connect();
    CHECK(device.stages == std::vector<std::string>({"open", "configure", "warmup", "ready"}));
    CHECK(api.is_connected() && api.async_read(0ms).data == rgb().data);
    api.connect(false);
    api.connect();
    CHECK(device.opens == 1 && device.captures == 1);
    throws<CameraTimeout>([&] { api.async_read(0ms); });
    api.disconnect();
    api.disconnect();
    CHECK(device.handles == 0 && device.closes == 1);
    api.connect(false);
    CHECK(api.is_connected());
    throws([&] { api.read_latest(); });
    camera.publish({0, rgb(2, 3, 20)});
    CHECK(red(api.async_read(0ms))[0] == 20);
}

// 验证打开、配置、首帧超时及非法首帧失败都回收已获取资源。
void connection_failures() {
    for (int fault = 0; fault < 4; ++fault) {
        CameraDevice device;
        device.open_failure = fault == 0;
        device.configure_failure = fault == 1;
        FakeCamera camera({}, device);
        if (fault == 3) {
            auto broken = rgb();
            broken.data.pop_back();
            camera.enqueue({1, std::move(broken)});
        }
        throws([&] { camera.connect(); });
        CHECK(!camera.is_connected() && device.handles == 0);
        CHECK(device.opens == device.closes);
        throws([&] { camera.read_latest(); });
    }
}

// 在读取入口检查连接优先级，并验证故障和析构结束工作线程。
void shutdown() {
    CameraDevice device;
    {
        auto camera = std::make_unique<FakeCamera>(FakeCameraConfig{}, device);
        Camera& api = *camera;
        throws([&] { api.read(); });
        throws([&] { api.async_read(-1ms); });
        throws([&] { api.read_latest(-1ms); });
        CHECK(device.captures == 0);
        api.connect(false);
        camera->start_producer({1, rgb()});
        CHECK(api.async_read(2s).data == rgb().data);
        CHECK(device.workers == 1);
        device.stop_failure = true;
        std::unique_ptr<Camera> owner = std::move(camera);
    }
    CHECK(device.handles == 0 && device.workers == 0 && device.stop_failures == 1);
    FakeCamera camera({}, device);
    camera.connect(false);
    camera.publish({1, rgb()});
    camera.fail_source();
    CHECK(!camera.is_connected());
    throws([&] { camera.read(); });
    CHECK(!camera.is_connected() && device.handles == 0);
    throws([&] { camera.read_latest(); });
}

// 后台错误唤醒正在等待的消费者，回收时不在工作线程中 join 自身。
void background_failure() {
    CameraDevice device;
    FakeCamera camera({}, device);
    camera.connect(false);
    camera.start_producer({1, rgb()}, true);
    throws([&] { camera.async_read(2s); });
    CHECK(!camera.is_connected() && device.workers == 0 && device.handles == 0);
}

// 同步读取执行新采集，缓存查看与异步消费都能随后访问该结果。
void synchronous_read() {
    CameraDevice device;
    FakeCamera camera({}, device);
    camera.connect(false);
    camera.publish({1, rgb()});
    camera.enqueue({2, rgb(2, 3, 20)});
    const auto frame = camera.read();
    CHECK(red(frame)[0] == 20 && device.captures == 2);
    CHECK(camera.read_latest().data == frame.data);
    CHECK(camera.async_read(0ms).data == frame.data);
    auto other = camera.read_latest();
    other.data[0] = std::byte{99};
    camera.publish({3, rgb(2, 3, 30)});
    camera.disconnect();
    CHECK(red(frame)[0] == 20);
}

// 用独立像素排列验证四种旋转与 RGB/BGR 转换。
void image_layout() {
    const std::vector<Rotation> rotations{Rotation::None, Rotation::Clockwise90,
                                         Rotation::Clockwise180, Rotation::Clockwise270};
    const std::vector<std::vector<unsigned>> expected{
        {1, 2, 3, 4, 5, 6}, {4, 1, 5, 2, 6, 3}, {6, 5, 4, 3, 2, 1}, {3, 6, 2, 5, 1, 4}};
    for (std::size_t i = 0; i < rotations.size(); ++i) {
        CameraDevice device;
        FakeCameraConfig config;
        config.width = 3;
        config.height = 2;
        config.rotation = rotations[i];
        FakeCamera camera(config, device);
        camera.enqueue({1, rgb()});
        camera.connect();
        const auto frame = camera.read_latest();
        CHECK(red(frame) == expected[i]);
        CHECK(frame.shape[0] == (i % 2 == 0 ? 2u : 3u));
        CHECK(frame.shape[1] == (i % 2 == 0 ? 3u : 2u));
        CHECK(frame.dtype == ScalarType::UInt8 && frame.data.size() == 18);
    }
    CameraDevice device;
    FakeCameraConfig config;
    config.width = 640;
    config.height = 480;
    config.color_mode = ColorMode::BGR;
    FakeCamera camera(config, device);
    camera.connect(false);
    camera.publish({1, rgb(480, 640)});
    const auto image = camera.read_latest();
    CHECK(image.shape == std::array<std::size_t, 3>{480, 640, 3});
    CHECK(image.data.size() == 921600 && image.data[0] == std::byte{100});
    CHECK(image.data[2] == std::byte{1});
    throws([&] { camera.publish({2, rgb()}); });
    CHECK(camera.read_latest().shape == image.shape);
}

// 非法驱动数据不能覆盖先前有效缓存，自动尺寸也须在同次连接保持稳定。
void invalid_frames() {
    CameraDevice device;
    FakeCamera camera({}, device);
    camera.connect(false);
    camera.publish({1, rgb()});
    std::vector<ImageFrame> invalid;
    auto frame = rgb();
    frame.data.pop_back();
    invalid.push_back(frame);
    frame = rgb(); frame.dtype = ScalarType::Float32; invalid.push_back(frame);
    frame = rgb(); frame.shape[2] = 1; invalid.push_back(frame);
    frame = rgb(); frame.shape[0] = 0; invalid.push_back(frame);
    frame = rgb(); frame.shape[0] = std::numeric_limits<std::size_t>::max(); invalid.push_back(frame);
    invalid.push_back(rgb(3, 3));
    for (const auto& bad : invalid) {
        throws([&] { camera.publish({2, bad}); });
        CHECK(camera.read_latest().data == rgb().data);
    }
}

// 消费只取最新未消费帧，查看和同步采集不替异步读取消费。
void consumption() {
    CameraDevice first_device, second_device;
    FakeCamera first({}, first_device), second({}, second_device);
    first.connect(false);
    second.connect(false);
    for (unsigned id = 1; id <= 4; ++id) first.publish({id, rgb(2, 3, id)});
    second.publish({1, rgb()});
    CHECK(red(first.read_latest())[0] == 4);
    CHECK(red(first.async_read(0ms))[0] == 4);
    throws<CameraTimeout>([&] { first.async_read(0ms); });
    CHECK(red(second.async_read(0ms))[0] == 1);
    first.advance(501ms);
    first.publish({4, rgb(2, 3, 4)});
    throws<CameraTimeout>([&] { first.async_read(0ms); });
    throws<CameraTimeout>([&] { first.read_latest(); });
    first.publish({5, rgb(2, 3, 5)});
    CHECK(red(first.async_read(0ms))[0] == 5);
}

// 超时和参数错误保留连接与消费状态，默认参数通过基类调用验证。
void timeouts() {
    CameraDevice device;
    FakeCamera camera({}, device);
    Camera& api = camera;
    api.connect(false);
    throws<std::invalid_argument>([&] { api.async_read(-1ms); });
    throws<CameraTimeout>([&] { api.async_read(0ms); });
    throws<CameraTimeout>([&] { api.async_read(1ms); });
    throws<CameraTimeout>([&] { api.async_read(); });
    CHECK(camera.last_timeout() == 200ms && api.is_connected());
    camera.start_producer({1, rgb()});
    CHECK(api.async_read(2s).data == rgb().data);
    api.disconnect();
    CHECK(device.workers == 0 && device.handles == 0);
}

// 用可控单调时间验证帧龄，不用真实睡眠凑出边界。
void freshness() {
    CameraDevice device;
    FakeCamera camera({}, device);
    Camera& api = camera;
    api.connect(false);
    throws([&] { api.read_latest(); });
    throws<std::invalid_argument>([&] { api.read_latest(-1ms); });
    camera.publish({1, rgb()});
    CHECK(api.read_latest(0ms).data == rgb().data);
    camera.advance(100ms);
    CHECK(api.read_latest().data == rgb().data && api.read_latest().data == rgb().data);
    camera.advance(400ms);
    CHECK(api.read_latest().data == rgb().data);
    camera.advance(1ms);
    throws<CameraTimeout>([&] { api.read_latest(); });
    CHECK(device.captures == 1 && api.is_connected());
    CHECK(api.async_read(0ms).data == rgb().data);
}

// 模拟 Robot 适配边界：固定离线形状并按需将 BGR 转为 RGB。
RobotObservation observation(Camera& camera, const FeatureSpec& spec) {
    auto frame = camera.read_latest();
    if (frame.dtype != spec.dtype ||
        std::vector<std::size_t>(frame.shape.begin(), frame.shape.end()) != spec.shape)
        throw std::runtime_error("Camera frame differs from offline schema");
    if (camera.color_mode() == ColorMode::BGR)
        for (std::size_t i = 0; i < frame.data.size(); i += 3)
            std::swap(frame.data[i], frame.data[i + 2]);
    return {{"desk", std::move(frame)}};
}

// 固定 Schema 的示例适配拒绝协商形状漂移，观测图像仍拥有独立存储。
void robot_observation() {
    for (auto mode : {ColorMode::RGB, ColorMode::BGR}) {
        CameraDevice device;
        FakeCameraConfig config;
        config.color_mode = mode;
        FakeCamera camera(config, device);
        const FeatureSpec spec{ScalarType::UInt8, {2, 3, 3}, ""};
        camera.connect(false);
        camera.publish({1, rgb()});
        const auto result = observation(camera, spec);
        CHECK(std::get<ImageFrame>(result.at("desk")).data == rgb().data);
        const FeatureSpec wrong{ScalarType::UInt8, {3, 3, 3}, ""};
        throws([&] { observation(camera, wrong); });
        CHECK(spec.shape == std::vector<std::size_t>({2, 3, 3}));
        camera.disconnect();
        CHECK(std::get<ImageFrame>(result.at("desk")).data == rgb().data);
    }
}

// 能力发现与启用状态独立，普通彩色相机不提供伪深度。
void depth_capability() {
    CameraDevice device;
    FakeCamera color({}, device);
    Camera& base = color;
    CHECK(dynamic_cast<DepthCamera*>(&base) == nullptr);
    FakeDepthCamera disabled({}, device);
    Camera& disabled_base = disabled;
    auto* depth = dynamic_cast<DepthCamera*>(&disabled_base);
    CHECK(depth != nullptr && !depth->use_depth());
    throws([&] { depth->read_latest_depth(-1ms); });
    disabled.connect(false);
    throws([&] { depth->read_latest_depth(-1ms); });
    throws([&] { depth->read_latest_depth(); });
    FakeDepthConfig config;
    config.depth = true;
    FakeDepthCamera enabled(config, device);
    config.depth = false;
    CHECK(enabled.use_depth());
    enabled.enqueue({1, rgb()});
    enabled.connect();
    throws([&] { enabled.read_latest_depth(); });
}

// 深度缓存以米计且与彩色消费隔离，边界、重连和所有权遵循同一约定。
void depth_cache() {
    CameraDevice device;
    FakeDepthConfig config;
    config.depth = true;
    FakeDepthCamera camera(config, device);
    DepthCamera& api = camera;
    camera.connect(false);
    camera.publish({1, rgb()});
    throws<std::invalid_argument>([&] { api.read_latest_depth(-1ms); });
    camera.publish_millimeters(1, 1, 2, {1500, 65535});
    const auto frame = api.read_latest_depth(0ms);
    CHECK(frame.shape == std::array<std::size_t, 3>{1, 2, 1});
    CHECK(frame.dtype == ScalarType::Float32 && frame.data.size() == 2 * sizeof(float));
    CHECK(depth_value(frame) == 1.5f && depth_value(frame, 1) == 0);
    camera.advance(500ms);
    CHECK(api.read_latest_depth().data == frame.data);
    CHECK(camera.async_read(0ms).data == rgb().data && device.captures == 1);
    camera.advance(1ms);
    camera.publish_millimeters(1, 1, 2, {1500, 65535});
    throws<CameraTimeout>([&] { api.read_latest_depth(); });
    camera.publish_millimeters(2, 1, 2, {2000, 1000});
    auto modified = api.read_latest_depth();
    modified.data[0] = std::byte{99};
    CHECK(depth_value(api.read_latest_depth()) == 2.0f);
    camera.disconnect();
    CHECK(depth_value(frame) == 1.5f);
    camera.connect(false);
    throws([&] { api.read_latest_depth(); });
    camera.publish_millimeters(1, 1, 2, {3000, 0});
    CHECK(depth_value(api.read_latest_depth()) == 3.0f);
}

// 验证深度旋转方向及无效数据不会污染缓存。
void depth_layout() {
    const std::vector<Rotation> rotations{Rotation::None, Rotation::Clockwise90,
                                         Rotation::Clockwise180, Rotation::Clockwise270};
    const std::vector<std::vector<float>> expected{
        {1, 2, 3, 4, 5, 6}, {4, 1, 5, 2, 6, 3}, {6, 5, 4, 3, 2, 1}, {3, 6, 2, 5, 1, 4}};
    for (std::size_t i = 0; i < rotations.size(); ++i) {
        CameraDevice device;
        FakeDepthConfig config;
        config.depth = true;
        config.rotation = rotations[i];
        FakeDepthCamera camera(config, device);
        camera.connect(false);
        camera.publish_millimeters(1, 2, 3, {1000, 2000, 3000, 4000, 5000, 6000});
        const auto frame = camera.read_latest_depth();
        CHECK(frame.shape[0] == (i % 2 == 0 ? 2u : 3u));
        for (std::size_t p = 0; p < 6; ++p) CHECK(depth_value(frame, p) == expected[i][p]);
    }
    CameraDevice device;
    FakeDepthConfig config;
    config.depth = true;
    FakeDepthCamera camera(config, device);
    camera.connect(false);
    camera.publish_depth({1, metric(1)});
    for (float value : {-1.0f, std::numeric_limits<float>::infinity(),
                        std::numeric_limits<float>::quiet_NaN()})
        throws([&] { camera.publish_depth({2, metric(value)}); });
    auto broken = metric(1); broken.data.pop_back();
    throws([&] { camera.publish_depth({2, broken}); });
    throws([&] { camera.publish_depth({2, rgb()}); });
    throws([&] { camera.publish_millimeters(2, 1, 2, {1000, 2000}); });
    CHECK(depth_value(camera.read_latest_depth()) == 1);
    camera.fail_source();
    CHECK(!camera.is_connected());
    throws([&] { camera.read_latest_depth(); });
}
}

// 按 CTest 套件运行用例，错误始终影响退出码，包括 Release 构建。
int main(int argc, char** argv) {
    const std::map<std::string, std::vector<std::pair<std::string, std::function<void()>>>> suites{
        {"types", {{"configuration", configuration}, {"invalid_configuration", invalid_configuration}}},
        {"lifecycle", {{"discovery", discovery}, {"connection", connection},
                       {"connection_failures", connection_failures}, {"shutdown", shutdown},
                       {"background_failure", background_failure}}},
        {"acquisition", {{"synchronous_read", synchronous_read}, {"image_layout", image_layout},
                         {"invalid_frames", invalid_frames}, {"consumption", consumption},
                         {"timeouts", timeouts}, {"freshness", freshness},
                         {"robot_observation", robot_observation}}},
        {"depth", {{"depth_capability", depth_capability}, {"depth_cache", depth_cache},
                   {"depth_layout", depth_layout}}}
    };
    try {
        if (argc != 2 || suites.count(argv[1]) == 0) throw std::invalid_argument("Expected suite name");
        for (const auto& [name, test] : suites.at(argv[1])) {
            test();
            std::cout << "PASS " << name << '\n';
        }
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
