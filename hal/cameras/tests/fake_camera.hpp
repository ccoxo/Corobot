#pragma once
#include "camera.hpp"
#include <atomic>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <thread>

namespace corobot::test {
using Milliseconds = std::chrono::milliseconds;

/// 测试专用配置；类型字段用于验证基类的空类型检查。
struct FakeCameraConfig : CameraConfig {
    std::string type = "fake";
};

/// 由测试拥有，生命周期长于相机；仅在公共调用或后台工作结束后检查计数。
struct CameraDevice {
    std::vector<CameraDeviceInfo> devices{{"fake", "0", "desk"}, {"fake", "1", ""}};
    bool discovery_failure = false;
    bool open_failure = false;
    bool configure_failure = false;
    bool stop_failure = false;
    int probes = 0;
    int probe_handles = 0;
    int opens = 0;
    int closes = 0;
    int handles = 0;
    int captures = 0;
    int stop_failures = 0;
    std::atomic<int> workers{0};
    std::vector<std::string> stages;
};

/// 单源样本标识用于区分重复投递与新采集；内容相同的不同源帧仍可为新帧。
struct SourceFrame {
    std::uint64_t id;
    ImageFrame image;
};

/// 仅供契约测试，公共调用串行化；注入接口和生产线程共享 |mutex_|。
/// 可控帧龄时钟与真实等待时钟分离，避免边界测试依赖系统调度。
class FakeCamera : public Camera {
public:
    using config_class = FakeCameraConfig;
    /// 保存配置与测试设备引用，不访问设备。
    FakeCamera(const FakeCameraConfig& config, CameraDevice& device);
    /// 在线程和缓存成员析构前清理。
    ~FakeCamera() noexcept override;
    /// 模拟发现，失败也释放临时探测资源。
    std::vector<CameraDeviceInfo> find_cameras() const override;
    /// 模拟配置和有限首帧预热，失败回滚；预热期限为测试专用的 5 ms。
    void connect(bool warmup = true) override;
    /// 查询原子就绪状态，供公共前置检查使用。
    bool is_connected() const noexcept override;
    /// 等待一次模拟设备采集并发布结果，故障时清理后报错。
    ImageFrame read() override;
    /// 按最新源序号消费，负期限非法，等待期限到达抛出 CameraTimeout。
    ImageFrame async_read(Milliseconds timeout = Milliseconds{200}) override;
    /// 仅查看缓存，用可控帧龄判断过期。
    ImageFrame read_latest(Milliseconds max_age = Milliseconds{500}) override;
    /// 唤醒并结束本实例生产线程，再清理缓存和设备。
    void disconnect() noexcept override;

    /// 注入待同步采集的 RGB 源帧；可唤醒正在等待的采集。
    void enqueue(SourceFrame frame);
    /// 模拟后台接收新帧；重复或倒序样本不刷新缓存身份与时间。
    void publish(SourceFrame frame);
    /// 推进测试帧龄时钟，不影响真实异步等待期限。
    void advance(Milliseconds elapsed);
    /// 启动一次生产者，在消费者进入等待后发布样本，并等待断开回收。
    void start_producer(SourceFrame frame, bool fail = false);
    /// 模拟检测到源失效，立即撤销就绪并清理，禁止再返回旧缓存。
    void fail_source();
    /// 返回本次等待参数，供验证经基类调用时的默认参数。
    Milliseconds last_timeout() const;

protected:
    struct CachedFrame {
        std::uint64_t id;
        Milliseconds received;
        ImageFrame image;
    };
    /// 查看已校验参数的缓存；空缓存报错，严格超龄抛出 CameraTimeout。
    ImageFrame peek(const std::optional<CachedFrame>& cache, Milliseconds max_age) const;
    mutable std::mutex mutex_;
    Milliseconds now_{0};

private:
    /// 在持锁且已知资源状态下转换并发布帧，非法布局不污染缓存。
    ImageFrame accept(SourceFrame frame);
    /// 发现源错误后解锁并回收工作线程，避免持锁等待线程退出。
    void check_source(std::unique_lock<std::mutex>& lock);
    CameraDevice& device_;
    std::atomic<bool> connected_{false};
    bool opened_ = false;
    bool stopping_ = false;
    bool source_failed_ = false;
    bool waiting_ = false;
    std::condition_variable changed_;
    std::deque<SourceFrame> pending_;
    std::optional<CachedFrame> latest_;
    std::optional<std::array<std::size_t, 3>> output_shape_;
    std::optional<std::uint64_t> consumed_;
    Milliseconds last_timeout_{0};
    std::thread producer_;
};

struct FakeDepthConfig : FakeCameraConfig {
    bool depth = false;
};

/// 复用彩色相机生命周期，仅增加独立的深度缓存能力。
class FakeDepthCamera : public FakeCamera, public DepthCamera {
public:
    using config_class = FakeDepthConfig;
    /// 保存固定深度启用配置。
    FakeDepthCamera(const FakeDepthConfig& config, CameraDevice& device);
    /// 在深度缓存成员析构前执行完整清理。
    ~FakeDepthCamera() noexcept override;
    /// 返回配置的深度启用状态。
    bool use_depth() const noexcept override;
    /// 检查连接、启用、参数及缓存，按值返回米制深度。
    ImageFrame read_latest_depth(Milliseconds max_age = Milliseconds{500}) override;
    /// 清空彩色与深度状态，重复调用无副作用。
    void disconnect() noexcept override;
    /// 注入米制深度帧，非法布局或数值不改变已有缓存。
    void publish_depth(SourceFrame frame);
    /// 模拟毫米深度转换；65535 是此模拟后端的无效值标记。
    void publish_millimeters(std::uint64_t id, std::size_t height, std::size_t width,
                             const std::vector<std::uint16_t>& values);

private:
    bool enabled_;
    std::optional<CachedFrame> depth_;
};
}
