#pragma once

#include <linux/can.h>

#include <cstddef>
#include <cstdint>

#include "can.hpp"

namespace LibXR::LinuxCANDetail
{

#ifdef CANXL_MTU
/// Linux 6.18+ vcan/vxcan 默认 CANXL_MTU / Default virtual CAN MTU on Linux 6.18+.
inline constexpr int LINK_CANXL_MTU = static_cast<int>(CANXL_MTU);
#else
/// Linux 6.18+ vcan/vxcan 默认 CANXL_MTU / Default virtual CAN MTU on Linux 6.18+.
inline constexpr int LINK_CANXL_MTU = 2060;
#endif

/// 内核 CAN_CTRLMODE_XL 控制位 / Kernel CAN_CTRLMODE_XL bitmask.
inline constexpr uint32_t LINK_CAN_CTRLMODE_XL = 0x1000U;

/// rtnetlink 查询得到的链路快照 / Link snapshot parsed from RTM_GETLINK.
struct LinkSnapshot
{
  bool is_virtual_can = false;    ///< vcan / vxcan 虚拟链路 / Virtual CAN link.
  bool is_real_can = false;       ///< IFLA_INFO_KIND == "can" / Physical CAN link.
  bool has_ctrlmode = false;      ///< 是否上报了控制模式 / Whether ctrlmode is present.
  uint32_t ctrlmode_flags = 0U;   ///< 当前启用的控制位 / Active CAN_CTRLMODE_* flags.
  CAN::ErrorState error_state{};  ///< TEC/REC 与错误状态 / TEC/REC and error state.
};

/// 将 Linux errno 映射为 LibXR ErrorCode / Map Linux errno to LibXR ErrorCode.
ErrorCode MapSocketErrno(int error) noexcept;

/// 读取网卡当前 MTU / Read interface MTU via SIOCGIFMTU.
ErrorCode ReadLinkMtu(const char* interface_name, int& mtu) noexcept;

/// 校验配置合法性（在触碰网卡前执行） / Validate configuration before touching the link.
ErrorCode ValidateCanConfiguration(const FDCAN::Configuration& config,
                                   bool apply_fd) noexcept;

/// 解析单条 RTM_NEWLINK 报文（同步供无硬件单测使用） / Parse an RTM_NEWLINK reply.
ErrorCode ParseLinkSnapshot(const uint8_t* data, size_t size,
                            LinkSnapshot& snapshot) noexcept;

/// 根据链路快照与 MTU 判定是否允许打开及是否支持 FD / Evaluate link MTU & snapshot.
ErrorCode EvaluateLinkFdSupport(const LinkSnapshot& snapshot, int mtu,
                                bool& out_mtu_supports_fd) noexcept;

/// 按 ifindex 查询链路并判定是否允许打开及是否支持 FD / Query link and resolve FD
/// support.
ErrorCode ResolveLinkFdSupport(unsigned int ifindex, int mtu, bool& out_mtu_supports_fd);

/// 查询接口的 CAN 错误状态（TEC/REC/bus-off） / Query CAN error state via rtnetlink.
ErrorCode QueryCanErrorState(const char* interface_name, CAN::ErrorState& state);

/// 通过 rtnetlink 应用位时序/控制模式/MTU 并拉起接口 / Reconfigure link via rtnetlink.
ErrorCode ConfigureCanLink(const char* interface_name, const FDCAN::Configuration& config,
                           bool apply_fd);

}  // namespace LibXR::LinuxCANDetail
