#pragma once
#include "corobot/robot_config.hpp"
#include "corobot/robot_types.hpp"

namespace corobot {
/*
 * 物理机器人的抽象接口，统一连接、观测、动作和标定契约。
 * 构造时只初始化元数据，标定及其文件读写由子类按需使用。子类声明 |config_class|
 * 类型别名，并传入固定的机器人类型名称。同一实例的调用须由调用方串行化。
 */
class Robot {
public:
    /* 子类须在自身硬件成员析构前完成断开和安全停机。 */
    virtual ~Robot() noexcept = default;
    Robot(const Robot&) = delete;
    Robot& operator=(const Robot&) = delete;
    Robot(Robot&&) = delete;
    Robot& operator=(Robot&&) = delete;

    /* 无需连接硬件，返回与 |get_observation()| 的键、标量类型和图像形状一致的描述。 */
    virtual FeatureMap observation_features() const = 0;
    /* 无需连接硬件，返回 |send_action()| 接受的通道名称、标量类型和物理单位。 */
    virtual FeatureMap action_features() const = 0;
    /* 连接有效时返回真；为假时，观测和动作接口必须抛出 std::runtime_error。 */
    virtual bool is_connected() const noexcept = 0;
    /*
     * 建立硬件连接并完成配置。|calibrate| 为真且标定无效时，先标定再配置。
     * 连接、标定或配置失败时，释放已获取的资源并抛出 std::runtime_error。
     */
    virtual void connect(bool calibrate = true) = 0;
    /* 默认无需标定并返回真；需要标定的子类重写以报告实际有效性。 */
    virtual bool is_calibrated() const noexcept { return true; }
    /*
     * 默认无操作，需要标定的子类按需重写，更新 |calibration_|，不隐式保存文件。
     * 子类执行物理标定时，所需连接不可用或标定失败须抛出 std::runtime_error。
     */
    virtual void calibrate() {}
    /*
     * 设置控制模式、PID 参数及硬件保护限值，要求底层连接有效。
     * 是否依赖标定由具体硬件决定；所需条件不满足或写入失败时抛出 std::runtime_error。
     */
    virtual void configure() = 0;
    /*
     * 采集符合 |observation_features()| 的完整扁平观测，图像拥有独立存储。
     * 同步采样由具体硬件保证；未连接、采样失败或数据不完整时抛出 std::runtime_error。
     */
    virtual RobotObservation get_observation() = 0;
    /*
     * 校验并限幅后下发 |action|，返回实际成功下发的目标值，包含限幅或硬件量化结果。
     * 动作的键和类型须符合 |action_features()|，数值须有限，物理单位由该描述指定；
     * 不符合要求时抛出 std::invalid_argument。
     * 未连接、无法确定安全目标或写入失败时抛出 std::runtime_error，不得报告成功。
     */
    virtual RobotAction send_action(const RobotAction& action) = 0;
    /* 安全停机并释放硬件资源；允许重复调用，不抛出异常。 */
    virtual void disconnect() noexcept = 0;

    const std::string& robot_type() const noexcept { return robot_type_; }
    const std::string& id() const noexcept { return config_.id; }
    /* 返回构造时保存的基础配置，不含子类扩展字段。 */
    const RobotConfig& config() const noexcept { return config_; }
    /* 支持无新指令时维持最后目标位置（含夹爪）则返回真。 */
    bool supports_position_hold() const noexcept { return supports_position_hold_; }
    /* 返回规范化后的标定根目录绝对路径。 */
    const std::filesystem::path& calibration_dir() const noexcept { return config_.calibration_dir; }
    /* 返回根目录下按机器人类型和实例标识区分的默认 JSON 文件路径。 */
    const std::filesystem::path& calibration_fpath() const noexcept { return calibration_fpath_; }

protected:
    /*
     * 初始化元数据和默认标定路径，不创建目录、读取标定文件或连接硬件。
     * |config.id| 和 |robot_type| 须为非空文件名组件，否则抛出 std::invalid_argument；
     * |config.calibration_dir| 为空时使用默认目录。
     * |supports_position_hold| 表示是否支持无新指令时维持最后目标位置。
     * 无法解析标定根目录的绝对路径时抛出 std::filesystem::filesystem_error。
     */
    Robot(const RobotConfig& config, std::string robot_type, bool supports_position_hold = false);
    /* 检查连接，供观测和动作接口入口调用；未连接时抛出 std::runtime_error。 */
    void require_connected() const;
    /*
     * 从 |fpath| 加载标定数据；路径为空时使用 |calibration_fpath()|。
     * 文件读取或格式、版本、身份、参数校验失败时抛出 std::runtime_error，保留原标定表。
     */
    void load_calibration(const std::filesystem::path& fpath = {});
    /*
     * 将标定数据保存至 |fpath|；路径为空时使用 |calibration_fpath()|。
     * 通过临时文件替换保证提交前失败不破坏原文件。
     * 无法解析输出绝对路径时抛出 std::filesystem::filesystem_error；
     * 数据无效、暂存目录被占用、文件写入或替换失败时抛出 std::runtime_error。
     */
    void save_calibration(const std::filesystem::path& fpath = {}) const;

    /* 子类负责解释标定参数的物理含义，并判断它们是否适用于当前硬件。 */
    MotorCalibrationMap calibration_;

private:
    RobotConfig config_;
    std::string robot_type_;
    bool supports_position_hold_;
    std::filesystem::path calibration_fpath_;
};
}
