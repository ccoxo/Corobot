#pragma once

#include "dds_config.hpp"
#include <fastdds/dds/topic/TypeSupport.hpp>
#include <memory>

namespace eprosima::fastdds::dds {
class DataReader;
class DataWriter;
}

namespace corobot {
/// 管理独立的 DDS 本地资源；同一实例的应用调用须串行化。
/// 协议子类绑定类型与方向，设备通过组合使用；本地打开不表示远端设备就绪。
/// 子类可重写生命周期及端点操作；复用默认资源时须调用相应基类实现。
class DdsBase {
public:
    /// 释放本实例资源，不调用派生业务逻辑，不发送停止消息。
    virtual ~DdsBase() noexcept;
    DdsBase(const DdsBase&) = delete;
    DdsBase& operator=(const DdsBase&) = delete;
    DdsBase(DdsBase&&) = delete;
    DdsBase& operator=(DdsBase&&) = delete;

    /// 创建本地端点，无远端也可成功；重复打开无副作用。
    /// 创建或绑定失败时回滚并传播异常，随后允许显式重试 |open()|。
    virtual void open();
    /// 幂等释放资源；关闭前调用方须归还所有 loan，不再使用借用端点。
    /// SDK 清理意外失败时终止进程，避免遗留实体引用已释放的类型支持。
    /// 派生类新增的资源须由派生类析构负责清理；基类析构仅释放基类资源。
    virtual void close() noexcept;
    /// 查询全部本地端点是否创建成功，不执行发现或业务握手。
    bool is_open() const noexcept;
    /// 返回构造时的只读配置快照，引用有效期与对象一致。
    const DdsConfig& config() const noexcept;

protected:
    /// 保存并离线校验配置快照；非法字段抛出 std::invalid_argument。
    explicit DdsBase(const DdsConfig& config);
    /// 在 |open()| 内为每个配置 role 恰好绑定一个端点；异常触发整体回滚。
    virtual void create_endpoints() = 0;
    /// 为 |role| 绑定 Writer，并保留类型所有权直到参与者释放。
    /// 仅可在 |create_endpoints()| 中调用；未知/重复 role 或类型冲突抛出异常。
    virtual void create_writer(const std::string& role, eprosima::fastdds::dds::TypeSupport type);
    /// 为 |role| 绑定 Reader；前置条件及类型所有权与 |create_writer()| 相同。
    virtual void create_reader(const std::string& role, eprosima::fastdds::dds::TypeSupport type);
    /// 借用已打开的 Writer；引用只在本次打开期间有效，关闭或 role 不匹配抛出异常。
    virtual eprosima::fastdds::dds::DataWriter& writer(const std::string& role) const;
    /// 借用已打开的 Reader；引用只在本次打开期间有效，关闭或 role 不匹配抛出异常。
    virtual eprosima::fastdds::dds::DataReader& reader(const std::string& role) const;

private:
    struct Impl;
    const DdsConfig config_;
    std::unique_ptr<Impl> impl_;
};
}
