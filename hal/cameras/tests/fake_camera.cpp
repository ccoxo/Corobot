#include "fake_camera.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <utility>

namespace corobot::test {
namespace {
// 在模拟驱动边界检查布局并返回像素字节数，拒绝乘法溢出或不完整数据。
std::size_t validate_layout(const ImageFrame& image, bool depth) {
    const auto h = image.shape[0], w = image.shape[1];
    const std::size_t pixel = depth ? sizeof(float) : 3;
    if (image.dtype != (depth ? ScalarType::Float32 : ScalarType::UInt8) ||
        image.shape[2] != (depth ? 1u : 3u) || h == 0 || w == 0 ||
        h > std::numeric_limits<std::size_t>::max() / pixel / w ||
        image.data.size() != h * w * pixel)
        throw std::runtime_error("Invalid source frame layout");
    return pixel;
}

// 将已校验的源图像旋转到公共输出方向，按像素复制以兼容字节存储的深度值。
ImageFrame rotate(ImageFrame image, Rotation rotation, std::size_t pixel) {
    if (rotation == Rotation::None) return image;
    const auto h = image.shape[0], w = image.shape[1];
    const bool swap = rotation != Rotation::Clockwise180;
    ImageFrame result{image.dtype, {swap ? w : h, swap ? h : w, image.shape[2]},
                      std::vector<std::byte>(image.data.size())};
    for (std::size_t y = 0; y < h; ++y) {
        for (std::size_t x = 0; x < w; ++x) {
            std::size_t ry = 0, rx = 0;
            switch (rotation) {
            case Rotation::Clockwise90: ry = x; rx = h - 1 - y; break;
            case Rotation::Clockwise180: ry = h - 1 - y; rx = w - 1 - x; break;
            case Rotation::Clockwise270: ry = w - 1 - x; rx = y; break;
            default: throw std::logic_error("Unexpected validated rotation");
            }
            std::memcpy(result.data.data() + (ry * result.shape[1] + rx) * pixel,
                        image.data.data() + (y * w + x) * pixel, pixel);
        }
    }
    return result;
}

// 等待/帧龄参数的公共边界校验，必须在连接与能力检查之后调用。
void check_duration(Milliseconds duration) {
    if (duration.count() < 0) throw std::invalid_argument("Negative camera duration");
}
}

FakeCamera::FakeCamera(const FakeCameraConfig& config, CameraDevice& device)
    : Camera(config, config.type), device_(device) {}

FakeCamera::~FakeCamera() noexcept { disconnect(); }

std::vector<CameraDeviceInfo> FakeCamera::find_cameras() const {
    std::lock_guard<std::mutex> lock(mutex_);
    ++device_.probes;
    ++device_.probe_handles;
    struct Probe {
        int& handles;
        ~Probe() { --handles; }
    } probe{device_.probe_handles};
    if (device_.discovery_failure) throw std::runtime_error("Discovery failed");
    return device_.devices;
}

void FakeCamera::connect(bool warmup) {
    if (is_connected()) return;
    std::unique_lock<std::mutex> lock(mutex_);
    stopping_ = false;
    source_failed_ = false;
    try {
        device_.stages.push_back("open");
        if (device_.open_failure) throw std::runtime_error("Open failed");
        opened_ = true;
        ++device_.opens;
        ++device_.handles;
        device_.stages.push_back("configure");
        if (device_.configure_failure) throw std::runtime_error("Configure failed");
        if (warmup) {
            device_.stages.push_back("warmup");
            // 模拟器用有限的 5 ms 期限证明回滚，真实后端需声明自己的预热期限。
            if (!changed_.wait_for(lock, Milliseconds{5},
                                   [&] { return !pending_.empty() || source_failed_; }))
                throw CameraTimeout("Warmup timed out");
            if (source_failed_) throw std::runtime_error("Source failed during warmup");
            auto frame = std::move(pending_.front());
            pending_.pop_front();
            ++device_.captures;
            accept(std::move(frame));
        }
        device_.stages.push_back("ready");
        connected_ = true;
    } catch (...) {
        lock.unlock();
        disconnect();
        throw;
    }
}

bool FakeCamera::is_connected() const noexcept { return connected_.load(); }

void FakeCamera::check_source(std::unique_lock<std::mutex>& lock) {
    if (!source_failed_) return;
    lock.unlock();
    disconnect();
    throw std::runtime_error("Capture source failed");
}

ImageFrame FakeCamera::accept(SourceFrame frame) {
    const auto pixel = validate_layout(frame.image, false);
    if ((width() && frame.image.shape[1] != static_cast<std::size_t>(*width())) ||
        (height() && frame.image.shape[0] != static_cast<std::size_t>(*height())))
        throw std::runtime_error("Source dimensions differ from configuration");
    if (color_mode() == ColorMode::BGR) {
        for (std::size_t i = 0; i < frame.image.data.size(); i += 3)
            std::swap(frame.image.data[i], frame.image.data[i + 2]);
    }
    auto output = rotate(std::move(frame.image), rotation(), pixel);
    if (output_shape_ && *output_shape_ != output.shape)
        throw std::runtime_error("Source dimensions changed within connection");
    if (!latest_ || frame.id > latest_->id) {
        latest_ = CachedFrame{frame.id, now_, output};
        output_shape_ = output.shape;
        changed_.notify_all();
    }
    return output;
}

ImageFrame FakeCamera::read() {
    require_connected();
    std::unique_lock<std::mutex> lock(mutex_);
    changed_.wait(lock, [&] { return !pending_.empty() || source_failed_; });
    check_source(lock);
    auto frame = std::move(pending_.front());
    pending_.pop_front();
    ++device_.captures;
    return accept(std::move(frame));
}

ImageFrame FakeCamera::async_read(Milliseconds timeout) {
    require_connected();
    check_duration(timeout);
    std::unique_lock<std::mutex> lock(mutex_);
    last_timeout_ = timeout;
    const auto ready = [&] {
        return source_failed_ || (latest_ && (!consumed_ || latest_->id > *consumed_));
    };
    if (!ready() && timeout.count() > 0) {
        waiting_ = true;
        changed_.notify_all();
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        changed_.wait_until(lock, deadline, ready);
        waiting_ = false;
    }
    check_source(lock);
    if (!latest_ || (consumed_ && latest_->id <= *consumed_))
        throw CameraTimeout("No unconsumed frame");
    auto output = latest_->image;
    consumed_ = latest_->id;
    return output;
}

ImageFrame FakeCamera::peek(const std::optional<CachedFrame>& cache, Milliseconds max_age) const {
    if (!cache) throw std::runtime_error("No cached frame");
    if (now_ - cache->received > max_age) throw CameraTimeout("Cached frame expired");
    return cache->image;
}

ImageFrame FakeCamera::read_latest(Milliseconds max_age) {
    require_connected();
    check_duration(max_age);
    std::unique_lock<std::mutex> lock(mutex_);
    check_source(lock);
    return peek(latest_, max_age);
}

void FakeCamera::disconnect() noexcept {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        connected_ = false;
        stopping_ = true;
        changed_.notify_all();
    }
    if (producer_.joinable()) producer_.join();
    std::lock_guard<std::mutex> lock(mutex_);
    if (opened_) {
        if (device_.stop_failure) ++device_.stop_failures;
        --device_.handles;
        ++device_.closes;
        opened_ = false;
    }
    latest_.reset();
    output_shape_.reset();
    pending_.clear();
    consumed_.reset();
    source_failed_ = false;
    waiting_ = false;
}

void FakeCamera::enqueue(SourceFrame frame) {
    std::lock_guard<std::mutex> lock(mutex_);
    pending_.push_back(std::move(frame));
    changed_.notify_all();
}

void FakeCamera::publish(SourceFrame frame) {
    require_connected();
    std::lock_guard<std::mutex> lock(mutex_);
    ++device_.captures;
    accept(std::move(frame));
}

void FakeCamera::advance(Milliseconds elapsed) {
    check_duration(elapsed);
    std::lock_guard<std::mutex> lock(mutex_);
    now_ += elapsed;
}

void FakeCamera::start_producer(SourceFrame frame, bool fail) {
    require_connected();
    if (producer_.joinable()) throw std::logic_error("Producer already started");
    producer_ = std::thread([this, frame = std::move(frame), fail]() mutable {
        ++device_.workers;
        std::unique_lock<std::mutex> lock(mutex_);
        changed_.wait(lock, [&] { return waiting_ || stopping_; });
        if (!stopping_) {
            try {
                if (fail) throw std::runtime_error("Injected capture failure");
                ++device_.captures;
                accept(std::move(frame));
            } catch (...) {
                source_failed_ = true;
                connected_ = false;
                changed_.notify_all();
            }
            changed_.wait(lock, [&] { return stopping_; });
        }
        --device_.workers;
    });
}

void FakeCamera::fail_source() {
    disconnect();
}

Milliseconds FakeCamera::last_timeout() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return last_timeout_;
}

FakeDepthCamera::FakeDepthCamera(const FakeDepthConfig& config, CameraDevice& device)
    : FakeCamera(config, device), enabled_(config.depth) {}

FakeDepthCamera::~FakeDepthCamera() noexcept { disconnect(); }
bool FakeDepthCamera::use_depth() const noexcept { return enabled_; }

ImageFrame FakeDepthCamera::read_latest_depth(Milliseconds max_age) {
    require_connected();
    if (!enabled_) throw std::runtime_error("Depth is disabled");
    check_duration(max_age);
    std::lock_guard<std::mutex> lock(mutex_);
    return peek(depth_, max_age);
}

void FakeDepthCamera::disconnect() noexcept {
    FakeCamera::disconnect();
    std::lock_guard<std::mutex> lock(mutex_);
    depth_.reset();
}

void FakeDepthCamera::publish_depth(SourceFrame frame) {
    require_connected();
    if (!enabled_) throw std::runtime_error("Depth is disabled");
    const auto pixel = validate_layout(frame.image, true);
    for (std::size_t i = 0; i < frame.image.data.size(); i += sizeof(float)) {
        float value;
        std::memcpy(&value, frame.image.data.data() + i, sizeof(value));
        if (!std::isfinite(value) || value < 0) throw std::runtime_error("Invalid metric depth");
    }
    auto output = rotate(std::move(frame.image), rotation(), pixel);
    std::lock_guard<std::mutex> lock(mutex_);
    if (depth_ && output.shape != depth_->image.shape)
        throw std::runtime_error("Depth dimensions changed within connection");
    if (!depth_ || frame.id > depth_->id)
        depth_ = CachedFrame{frame.id, now_, std::move(output)};
}

void FakeDepthCamera::publish_millimeters(std::uint64_t id, std::size_t height,
                                        std::size_t width,
                                        const std::vector<std::uint16_t>& values) {
    ImageFrame image{ScalarType::Float32, {height, width, 1},
                     std::vector<std::byte>(values.size() * sizeof(float))};
    for (std::size_t i = 0; i < values.size(); ++i) {
        // 模拟后端保留 65535 表示无效测量，公共接口统一使用 0。
        const float meters = values[i] == 65535 ? 0.0f : static_cast<float>(values[i]) / 1000.0f;
        std::memcpy(image.data.data() + i * sizeof(float), &meters, sizeof(float));
    }
    publish_depth({id, std::move(image)});
}
}
