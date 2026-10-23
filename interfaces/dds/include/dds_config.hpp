#pragma once

#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

namespace corobot {
/// 选择 UDPv4、同机共享内存或两者组合；与端点 data sharing 无关。
enum class DdsTransport { UdpV4, SharedMemory, UdpV4AndSharedMemory };
/// 选择端点的可靠性。
enum class DdsReliability { Reliable, BestEffort };
/// 选择端点的持久性。
enum class DdsDurability { Volatile, TransientLocal };

/// 限定 KEEP_LAST 单实例队列；|max_blocking_time| 仅应用于 Writer。
struct DdsEndpointQos {
    DdsReliability reliability = DdsReliability::Reliable;
    DdsDurability durability = DdsDurability::Volatile;
    std::int32_t history_depth = 8;
    std::chrono::milliseconds max_blocking_time{0};
};

/// 将本地唯一的逻辑 |role| 映射到线上 Topic；类型及方向由协议确定。
struct DdsEndpointConfig {
    std::string role;
    std::string topic_name;
    DdsEndpointQos qos;
};

/// 保存通信部署参数；端点表必须非空，项目支持 Domain 0 至 232。
struct DdsConfig {
    unsigned int domain_id = 0;
    std::string participant_name = "corobot";
    DdsTransport transport = DdsTransport::UdpV4;
    std::chrono::milliseconds discovery_announcement_period{250};
    std::vector<DdsEndpointConfig> endpoints;
};

/// 离线校验配置，不创建 DDS 资源；非法字段抛出 std::invalid_argument。
/// 例如 |validate_dds_config(DdsConfig{})| 拒绝空端点表。
void validate_dds_config(const DdsConfig& config);
}
