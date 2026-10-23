#pragma once
#include "camera_config.hpp"
#include "camera_types.hpp"
#include <chrono>

namespace corobot {
/// 统一设备发现、连接和三种彩色图像读取方式；所有相机适配器继承此类。
/// 子类用 |config_class| 绑定专用配置并负责句柄、采集、缓存和故障清理。
/// 调用方串行化同一实例的公共调用；子类自行同步后台生产者，不承诺硬实时。
class Camera {
public:
    /// 子类须在硬件成员析构前结束采集并释放资源；基类不调用派生类虚方法。
    virtual ~Camera() noexcept = default;
    Camera(const Camera&) = delete;
    Camera& operator=(const Camera&) = delete;
    Camera(Camera&&) = delete;
    Camera& operator=(Camera&&) = delete;

    /// 枚举本后端设备，无设备时返回空表；枚举失败抛出 std::runtime_error。
    /// 离线可调用，不要求配置中的设备存在；不改变实例连接、缓存或消费位置。
    /// 临时探测句柄须释放；无法无干扰地探测时报告错误。例如离线发现两个 id。
    virtual std::vector<CameraDeviceInfo> find_cameras() const = 0;
    /// 打开设备、满足请求配置并建立采集状态；全部成功后才报告就绪。
    /// |warmup| 为 true 时在后端声明的有限期限内取得有效彩色首帧并保留为未消费缓存；
    /// false 跳过首帧等待，例如 |connect(false)| 成功后缓存仍可为空。
    /// 已连接时无副作用；初始化失败清理全部资源及缓存，抛出 std::runtime_error。
    virtual void connect(bool warmup = true) = 0;
    /// 返回当前已知的在线就绪状态，不承诺检测尚未观察到的物理故障。
    virtual bool is_connected() const noexcept = 0;
    /// 同步采集一帧并更新缓存，不推进异步消费位置；不直接返回已有缓存。
    /// 返回拥有独立存储的 UInt8 HWC3 图像，按配置转换颜色和旋转，90/270 度交换宽高。
    /// 例如采集 640×480 且不旋转，返回形状为 (480,640,3)，共 921600 字节。
    /// 已指定尺寸须满足，同次连接的输出形状稳定；无参数调用不承诺统一等待上限。
    /// 未连接、采集失败或布局非法时抛出 std::runtime_error；断链须撤销就绪并清理。
    virtual ImageFrame read() = 0;
    /// 返回快照时最新未消费帧；允许跳过中间帧，成功后才推进本实例消费位置。
    /// 没有未消费帧时以单调时钟等待至固定截止时间；零期限仅检查一次，负值非法。
    /// 例如上次消费 10，随后产生 11、12、13，则返回 13；未消费不隐含帧龄限制。
    /// 数据布局和所有权同 |read()|，查看或复制同一源帧不能将其重新标为新帧。
    /// 未连接优先抛出 std::runtime_error，负期限抛出 std::invalid_argument，
    /// 等待超时抛出 CameraTimeout；超时不推进消费位置，也不单独改变连接状态。
    /// 默认 200 ms 沿用参考接口，可由调用方覆盖，未经本项目硬件时延验证。
    virtual ImageFrame async_read(
        std::chrono::milliseconds timeout = std::chrono::milliseconds{200}) = 0;
    /// 立即查看最新彩色缓存，不采集、不等新帧、不消费；允许重复返回同一新鲜帧。
    /// 帧龄从主机首次接收该源帧起按单调时间计算；不是曝光时间，查看不会刷新它。
    /// 例如帧龄恰为 500 ms 且上限为 500 ms 时仍有效；严格超限抛出 CameraTimeout。
    /// 未连接优先抛出 std::runtime_error；负上限抛出 std::invalid_argument；
    /// 无缓存抛出 std::runtime_error。返回布局和独立所有权同 |read()|。
    /// 默认 500 ms 沿用参考接口，调用方应按业务时效覆盖；非等待不代表无锁或零拷贝。
    virtual ImageFrame read_latest(
        std::chrono::milliseconds max_age = std::chrono::milliseconds{500}) = 0;
    /// 停止采集、结束本实例后台工作、释放资源并清空缓存及消费位置。
    /// 幂等且不抛异常，单项清理失败不阻止其余清理；重连不得返回旧连接的帧。
    virtual void disconnect() noexcept = 0;

    /// 返回保存的公共配置快照，不含派生配置字段，连接不改写它。
    const CameraConfig& config() const noexcept { return config_; }
    /// 返回构造时固定的非空后端类型。
    const std::string& camera_type() const noexcept { return camera_type_; }
    /// 返回请求帧率，单位 Hz；空值不是已测得的实际帧率。
    std::optional<double> fps() const noexcept { return config_.fps; }
    /// 返回请求的旋转前采集宽度，单位 px；未指定时以帧形状为准。
    std::optional<int> width() const noexcept { return config_.width; }
    /// 返回请求的旋转前采集高度，单位 px；未指定时以帧形状为准。
    std::optional<int> height() const noexcept { return config_.height; }
    /// 返回彩色输出的通道顺序；接入 Robot 的 RGB 观测前须保证为 RGB。
    ColorMode color_mode() const noexcept { return config_.color_mode; }
    /// 返回输出图像的顺时针旋转方式。
    Rotation rotation() const noexcept { return config_.rotation; }

protected:
    /// 保存并校验公共配置与类型，不发现设备、连接、启动采集或读写文件。
    /// 例如 |fps = 30| 表示请求 30 Hz，构造后修改原配置不影响此快照。
    /// 非有限/非正帧率、非正尺寸、非法枚举或空类型抛出 std::invalid_argument。
    Camera(const CameraConfig& config, std::string camera_type);
    /// 验证读取入口的就绪条件；未连接抛出 std::runtime_error，不访问硬件。
    void require_connected() const;

private:
    CameraConfig config_;
    std::string camera_type_;
};

/// 供同时继承 Camera 的深度相机实现；不持有另一份连接或配置状态。
/// 可通过 |dynamic_cast<DepthCamera*>(&camera)| 查询能力，空结果表示不支持。
class DepthCamera {
public:
    /// 支持经能力接口销毁具体相机，资源清理由具体相机完成。
    virtual ~DepthCamera() noexcept = default;
    /// 离线返回配置是否启用深度；能力存在不代表启用，实例存活期间不切换。
    virtual bool use_depth() const noexcept = 0;
    /// 查看深度缓存，不采集、不等待、不影响彩色缓存或异步消费位置。
    /// 返回拥有独立存储的 Float32 HWC1 米制图像，有限非负值，0 表示无有效测量。
    /// 例如源值 1500 mm 转换为 1.5 m；按相机配置旋转，深度尺寸可不同于彩色。
    /// 同次连接形状须稳定；没有彩深像素配准或同步曝光保证，彩色预热不保证深度就绪。
    /// 依次检查连接、启用、参数、缓存：未连接/未启用/无缓存或非法帧抛出
    /// std::runtime_error，负上限抛出 std::invalid_argument，严格超龄抛出 CameraTimeout。
    /// 帧龄从首次接收起按单调时间计算，等于上限有效；默认 500 ms 可由调用方覆盖。
    virtual ImageFrame read_latest_depth(
        std::chrono::milliseconds max_age = std::chrono::milliseconds{500}) = 0;
};
}
