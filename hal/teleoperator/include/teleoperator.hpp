#pragma once
#include "teleoperator_config.hpp"
#include "teleoperator_types.hpp"

namespace corobot {
/// 统一主手、遥控器和键盘的动作输入与反向反馈契约。
/// 所有主端适配器继承此类并独占硬件资源，同一实例的调用须由调用方串行化。
/// 构造只保存身份和路径；标定文件读写仅由子类显式调用辅助方法触发。
/// 子类用 |config_class| 绑定配置类型；接口不承诺硬实时采样。
class Teleoperator {
public:
    /// 子类须在硬件成员析构前安全断开；基类析构不调用派生类虚方法。
    virtual ~Teleoperator() noexcept = default;
    Teleoperator(const Teleoperator&) = delete;
    Teleoperator& operator=(const Teleoperator&) = delete;
    Teleoperator(Teleoperator&&) = delete;
    Teleoperator& operator=(Teleoperator&&) = delete;

    /// 返回动作通道的稳定描述，离线及连接期间均不访问硬件。
    /// 通道使用 float32/float64 标量、空形状和声明单位，例如位置为 rad。
    /// 如 |action_features().at("shoulder_pan.pos").unit| 可返回 "rad"。
    virtual FeatureMap action_features() const = 0;
    /// 返回反馈通道的稳定描述，离线及连接期间均不访问硬件。
    /// 通道遵循动作的浮点标量约定；无反馈能力时返回空表。
    virtual FeatureMap feedback_features() const = 0;
    /// 返回当前已知的在线就绪状态，不保证检测尚未观察到的物理故障。
    virtual bool is_connected() const noexcept = 0;
    /// 默认无需标定并返回 true；需要标定的子类重写以报告实际有效性。
    virtual bool is_calibrated() const noexcept { return true; }
    /// 获取通信资源，按需标定并配置，全部完成后才报告就绪；重复连接无副作用。
    /// |calibrate| 为 true 且尚未标定时执行标定；false 仅跳过自动标定，
    /// 仍须满足硬件的安全配置条件。例如 |connect(false)| 不调用标定流程。
    /// 获取资源、标定或配置失败时安全清理并抛出 std::runtime_error。
    virtual void connect(bool calibrate = true) = 0;
    /// 尝试硬件安全停机并释放全部通信资源，幂等且不抛异常。
    /// 单项停机失败不阻断其他清理；未连接状态不代表物理停机已确认成功。
    virtual void disconnect() noexcept = 0;
    /// 默认无操作；需要标定的子类验证并整体更新 |calibration_|，不隐式保存文件。
    /// 子类依赖底层通信资源而非整体就绪状态，便于连接期间执行标定。
    /// 缺少必要资源或标定失败时抛出 std::runtime_error，不报告标定成功；
    /// 若失败影响当前就绪性，则清理并使连接失效。
    virtual void calibrate() {}
    /// 设置硬件运行模式及参数，例如关闭主手电机力矩以便人工拖动。
    /// 要求底层通信资源可用，可在连接期间或就绪后调用；无额外配置时可为空操作。
    /// 必要资源或标定条件不满足、配置写入失败时，清理并抛出 std::runtime_error。
    virtual void configure() = 0;
    /// 轮询当前状态并按值返回与 |action_features()| 完全匹配的完整动作。
    /// 数值须有限且使用声明单位；例如位置通道返回 {"shoulder_pan.pos", 1.0}。
    /// 未连接、采样失败、缺少必要数据或类型错误时抛出 std::runtime_error，
    /// 不返回局部数据或旧动作；观察到断链时使连接失效并安全清理。
    virtual TeleoperatorAction get_action() = 0;
    /// 先检查就绪，再校验完整 |feedback|，按硬件安全约束发送反向反馈。
    /// 键和浮点类型须精确匹配 |feedback_features()|，数值有限并使用声明单位；
    /// 不合法时在任何写入前抛出 std::invalid_argument，不修改输入或连接状态。
    /// 无反馈设备连接后仅接受空表，如 |send_feedback({})| 无操作并正常返回。
    /// 未连接、无法确定安全输出或写入失败时抛出 std::runtime_error；断链或写入
    /// 结果不确定时安全清理并使连接失效，不承诺撤销部分写入。成功不表示已到达目标。
    virtual void send_feedback(const TeleoperatorFeedback& feedback) = 0;

    /// 返回构造时固定的主端类型标识。
    const std::string& teleoperator_type() const noexcept { return teleoperator_type_; }
    /// 返回构造时保存的实例标识。
    const std::string& id() const noexcept { return config_.id; }
    /// 返回保存的基础配置，不含子类扩展字段。
    const TeleoperatorConfig& config() const noexcept { return config_; }
    /// 返回构造时固定的规范化绝对标定根目录。
    const std::filesystem::path& calibration_dir() const noexcept { return config_.calibration_dir; }
    /// 返回按主端类型与实例标识区分的默认 JSON 文件路径。
    const std::filesystem::path& calibration_fpath() const noexcept { return calibration_fpath_; }

protected:
    /// 保存基础配置、类型及默认路径，不创建目录、加载文件或打开硬件。
    /// |config.id| 和 |teleoperator_type| 须为非空安全文件名组件，否则抛出
    /// std::invalid_argument；空根目录采用 calibration/teleoperators。
    /// 如类型为 leader、id 为 left，默认文件位于根目录下 leader/left.json。
    /// 无法解析根目录绝对路径时抛出 std::filesystem::filesystem_error。
    Teleoperator(const TeleoperatorConfig& config, std::string teleoperator_type);
    /// 检查数据入口的就绪条件；未连接时抛出 std::runtime_error，不访问硬件。
    void require_connected() const;
    /// 从 |fpath| 加载完整标定表，空路径使用 |calibration_fpath()|。
    /// 如子类调用 |load_calibration()|，只更新内存，不打开硬件或改变就绪状态。
    /// 缺失文件、格式、版本、身份或参数校验失败抛出 std::runtime_error，保留原表。
    /// 加载成功不代表标定适用当前硬件，子类须自行判断。
    void load_calibration(const std::filesystem::path& fpath = {});
    /// 将完整标定表安全保存到 |fpath|，空路径使用 |calibration_fpath()|。
    /// 如 |save_calibration("export.json")| 仅覆盖本次路径，不改变实例默认路径。
    /// 通过临时文件替换保证提交前失败不破坏旧文件；数据无效、暂存目录占用或
    /// 文件操作失败抛出 std::runtime_error，绝对路径解析失败抛出 filesystem_error。
    void save_calibration(const std::filesystem::path& fpath = {}) const;

    /// 子类解释标定参数的单位与硬件适用性，不使用标定的设备可保留空表。
    MotorCalibrationMap calibration_;

private:
    TeleoperatorConfig config_;
    std::string teleoperator_type_;
    std::filesystem::path calibration_fpath_;
};
}
