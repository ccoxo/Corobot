// 供 Robot 和 Teleoperator 共用的内部持久化函数，不属于公共设备接口。
#pragma once
#include "robot_types.hpp"
#include <filesystem>

namespace corobot::detail {
// 校验非空文件名组件 |name|，不允许路径分隔符；非法值抛出 std::invalid_argument。
void check_device_name(const std::string& name);
// 读取并校验完整标定表，不触发硬件操作；失败抛出 std::runtime_error。
// |path| 是输入文件；|type_key| 由内部调用者固定为 robot_type 或 teleoperator_type，
// |type|、|id| 是必须匹配的设备身份；返回值中的单位由各电机记录声明。
// 如加载身份匹配且 motors 为空的文件，返回空表；调用者仅在成功返回后提交结果。
MotorCalibrationMap load_motor_calibration(const std::filesystem::path& path, const char* type_key,
                                          const std::string& type, const std::string& id);
// 校验 |table| 并通过同文件系统的临时文件替换保存到 |path|，不先删除旧文件。
// |type_key|、|type|、|id| 与加载函数含义一致；例如空表保存为 motors 空对象。
// 解析绝对路径失败抛出 std::filesystem::filesystem_error；参数或文件操作失败抛出
// std::runtime_error，替换前保留旧文件并仅清理本次取得的暂存资源。
void save_motor_calibration(const std::filesystem::path& path, const char* type_key,
                           const std::string& type, const std::string& id, const MotorCalibrationMap& table);
}
