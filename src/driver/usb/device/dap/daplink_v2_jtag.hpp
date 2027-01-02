#pragma once

#include <atomic>
#include <cstdint>

#include "daplink_v2_def.hpp"
#include "daplink_v2_framing.hpp"
#include "debug/jtag_dp.hpp"
#include "libxr_def.hpp"

namespace LibXR::USB::Detail
{

/// 未启用 JTAG 时的空占位类型（配合 [[no_unique_address]] 实现零开销） /
/// Empty stub used when JTAG is disabled at compile time (zero RAM/Flash overhead)
struct DapLinkV2JtagDisabled
{
  /// @brief 返回 false（编译期禁用 JTAG）/ Always false when JTAG is disabled
  constexpr bool IsPresent() const { return false; }
  /// @brief 空操作（编译期禁用 JTAG）/ No-op stub
  constexpr void SetJtag(LibXR::Debug::Jtag*, uint32_t) {}
  /// @brief 空操作（编译期禁用 JTAG）/ No-op stub
  constexpr void ResetChainState() {}
  /// @brief 空操作（编译期禁用 JTAG）/ No-op stub
  constexpr void Close() {}
  /// @brief 空操作（编译期禁用 JTAG）/ No-op stub
  constexpr void SetClockHz(uint32_t) {}
  /// @brief 空操作（编译期禁用 JTAG）/ No-op stub
  constexpr void ResetTap() {}
  /// @brief 返回 NOT_SUPPORT / Stub returning NOT_SUPPORT
  constexpr ErrorCode RunSwjSequence(uint32_t, const uint8_t*)
  {
    return ErrorCode::NOT_SUPPORT;
  }
  /// @brief 返回 NOT_SUPPORT / Stub returning NOT_SUPPORT
  constexpr ErrorCode HandleSequence(const uint8_t*, uint16_t, uint8_t*, uint16_t,
                                     uint16_t&)
  {
    return ErrorCode::NOT_SUPPORT;
  }
  /// @brief 返回 NOT_SUPPORT / Stub returning NOT_SUPPORT
  constexpr ErrorCode HandleConfigure(const uint8_t*, uint16_t, uint8_t*, uint16_t,
                                      uint16_t&)
  {
    return ErrorCode::NOT_SUPPORT;
  }
  /// @brief 返回 NOT_SUPPORT / Stub returning NOT_SUPPORT
  constexpr ErrorCode HandleIdCode(DapLinkV2Def::DebugPort, const uint8_t*, uint16_t,
                                   uint8_t*, uint16_t, uint16_t&)
  {
    return ErrorCode::NOT_SUPPORT;
  }
  /// @brief 返回 NOT_SUPPORT / Stub returning NOT_SUPPORT
  constexpr ErrorCode HandleWriteAbort(const std::atomic<uint32_t>&, const uint8_t*,
                                       uint16_t, uint8_t*, uint16_t, uint16_t&)
  {
    return ErrorCode::NOT_SUPPORT;
  }
  /// @brief 返回 NOT_SUPPORT / Stub returning NOT_SUPPORT
  constexpr ErrorCode HandleTransfer(const DapLinkV2Def::TransferConfig&,
                                     const std::atomic<uint32_t>&, uint32_t&,
                                     const uint8_t*, uint16_t, uint8_t*, uint16_t,
                                     uint16_t&)
  {
    return ErrorCode::NOT_SUPPORT;
  }
  /// @brief 返回 NOT_SUPPORT / Stub returning NOT_SUPPORT
  constexpr ErrorCode HandleTransferBlock(const DapLinkV2Def::TransferConfig&,
                                          const std::atomic<uint32_t>&, const uint8_t*,
                                          uint16_t, uint8_t*, uint16_t, uint16_t&)
  {
    return ErrorCode::NOT_SUPPORT;
  }
};

/**
 * @brief CMSIS-DAP v2 JTAG 后端协议执行器 / CMSIS-DAP v2 JTAG backend protocol handler
 */
class DapLinkV2Jtag
{
 public:
  /// @brief 支持的扫描链最大 TAP 数 / Maximum TAP devices in scan chain
  static constexpr uint8_t MAX_DEVICES = 16u;

  /// @brief 返回是否已绑定有效 JTAG 实例 / Return whether a JTAG driver is attached
  bool IsPresent() const { return jtag_ != nullptr; }
  /// @brief 绑定 JTAG 驱动并初始化链状态与时钟 / Attach JTAG driver and configure clock
  void SetJtag(LibXR::Debug::Jtag* jtag, uint32_t clock_hz);
  /// @brief 复位 JTAG 链配置状态 / Reset JTAG scan chain state
  void ResetChainState();
  /// @brief 若已绑定则关闭 JTAG / Close JTAG driver if present
  void Close();
  /// @brief 若已绑定则设置 JTAG 时钟 / Set JTAG clock frequency if present
  void SetClockHz(uint32_t hz);
  /// @brief 若已绑定则复位 TAP 状态机 / Reset JTAG TAP controller if present
  void ResetTap();

  /// @brief 按 TMS 位流执行 SWJ_Sequence / Run SWJ_Sequence on TMS line in JTAG mode
  ErrorCode RunSwjSequence(uint32_t bit_count, const uint8_t* data);
  /// @brief 处理 DAP_JTAG_Sequence 请求 / Handle DAP_JTAG_Sequence command
  ErrorCode HandleSequence(const uint8_t* req, uint16_t req_len, uint8_t* resp,
                           uint16_t resp_cap, uint16_t& out_len);
  /// @brief 处理 DAP_JTAG_Configure 请求 / Handle DAP_JTAG_Configure command
  ErrorCode HandleConfigure(const uint8_t* req, uint16_t req_len, uint8_t* resp,
                            uint16_t resp_cap, uint16_t& out_len);
  /// @brief 处理 DAP_JTAG_IDCODE 请求 / Handle DAP_JTAG_IDCODE command
  ErrorCode HandleIdCode(DapLinkV2Def::DebugPort debug_port, const uint8_t* req,
                         uint16_t req_len, uint8_t* resp, uint16_t resp_cap,
                         uint16_t& out_len);
  /// @brief 处理 JTAG 模式 DAP_WriteABORT 请求 / Handle JTAG-mode DAP_WriteABORT
  ErrorCode HandleWriteAbort(const std::atomic<uint32_t>& abort_state, const uint8_t* req,
                             uint16_t req_len, uint8_t* resp, uint16_t resp_cap,
                             uint16_t& out_len);
  /// @brief 处理 JTAG 模式 DAP_Transfer 请求 / Handle JTAG-mode DAP_Transfer
  ErrorCode HandleTransfer(const DapLinkV2Def::TransferConfig& transfer_cfg,
                           const std::atomic<uint32_t>& abort_state, uint32_t& match_mask,
                           const uint8_t* req, uint16_t req_len, uint8_t* resp,
                           uint16_t resp_cap, uint16_t& out_len);
  /// @brief 处理 JTAG 模式 DAP_TransferBlock 请求 / Handle JTAG-mode DAP_TransferBlock
  ErrorCode HandleTransferBlock(const DapLinkV2Def::TransferConfig& transfer_cfg,
                                const std::atomic<uint32_t>& abort_state,
                                const uint8_t* req, uint16_t req_len, uint8_t* resp,
                                uint16_t resp_cap, uint16_t& out_len);

 private:
  LibXR::Debug::Jtag* jtag_ = nullptr;
  LibXR::Debug::JtagProtocol::ChainConfig jtag_chain_{};
  uint8_t jtag_ir_len_[MAX_DEVICES] = {};
};

}  // namespace LibXR::USB::Detail
