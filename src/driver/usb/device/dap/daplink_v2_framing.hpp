#pragma once

#include <cstddef>
#include <cstdint>

#include "daplink_v2_def.hpp"
#include "gpio.hpp"
#include "libxr_def.hpp"

namespace LibXR::USB::Detail
{

/// @brief DAP_Info 返回的字符串表；空指针项返回空字符串 / Strings returned by DAP_Info;
///        a null entry yields an empty string
struct DapLinkV2InfoStrings
{
  const char* vendor = nullptr;          ///< 厂商字符串 / Vendor string
  const char* product = nullptr;         ///< 产品字符串 / Product string
  const char* serial = nullptr;          ///< 序列号字符串 / Serial string
  const char* firmware_ver = nullptr;    ///< 固件版本 / Firmware version
  const char* device_vendor = nullptr;   ///< 设备厂商 / Device vendor
  const char* device_name = nullptr;     ///< 设备名称 / Device name
  const char* board_vendor = nullptr;    ///< 板卡厂商 / Board vendor
  const char* board_name = nullptr;      ///< 板卡名称 / Board name
  const char* product_fw_ver = nullptr;  ///< 产品固件版本 / Product FW version
};

/// @brief 外部命令拦截钩子函数类型 / Custom command handler hook callback signature
using DapCommandHookFun = bool (*)(void* ctx, const uint8_t* req, uint16_t req_len,
                                   uint8_t* resp, uint16_t resp_cap, uint16_t& out_len);
/// @brief 厂商命令长度解析钩子函数类型 / Vendor command length parser hook signature
using DapCommandLengthHookFun = bool (*)(void* ctx, const uint8_t* req, uint16_t avail,
                                         uint16_t& len);
/// @brief 标准命令执行完成观察钩子函数类型 / Post-dispatch standard command
///        completion observer callback signature
using DapCommandPostHookFun = void (*)(void* ctx, const uint8_t* req, uint16_t req_len,
                                       const uint8_t* resp, uint16_t out_len);
/// @brief USB 会话复位闸门回调类型 / USB session reset gate callback signature
using DapSessionResetGateFun = bool (*)(void* ctx);

static constexpr uint8_t DAP_OK_STATUS = 0x00u;     ///< DAP_OK
static constexpr uint8_t DAP_ERROR_STATUS = 0xFFu;  ///< DAP_ERROR

/// @brief 将强类型 DAP 枚举转换为字节值 / Convert typed DAP enum to underlying uint8_t
template <typename E>
constexpr uint8_t DapToU8(E e)
{
  return static_cast<uint8_t>(e);
}

/// @brief 判断命令号是否属于厂商自定义区间 / Return whether id falls in vendor range
///        [0x80, 0x9F]
constexpr bool IsVendorDapCommand(uint8_t id) { return id >= 0x80u && id <= 0x9Fu; }

/// @brief 小端序读取 16 位无符号整数 / Read little-endian uint16_t
inline uint16_t LoadU16Le(const uint8_t* p)
{
  return static_cast<uint16_t>(static_cast<uint16_t>(p[0]) |
                               static_cast<uint16_t>(static_cast<uint16_t>(p[1]) << 8u));
}

/// @brief 小端序写入 16 位无符号整数 / Write little-endian uint16_t
inline void StoreU16Le(uint8_t* p, uint16_t v)
{
  p[0] = static_cast<uint8_t>(v & 0xFFu);
  p[1] = static_cast<uint8_t>((v >> 8u) & 0xFFu);
}

/// @brief 小端序读取 32 位无符号整数 / Read little-endian uint32_t
inline uint32_t LoadU32Le(const uint8_t* p)
{
  return static_cast<uint32_t>(
      static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8u) |
      (static_cast<uint32_t>(p[2]) << 16u) | (static_cast<uint32_t>(p[3]) << 24u));
}

/// @brief 小端序写入 32 位无符号整数 / Write little-endian uint32_t
inline void StoreU32Le(uint8_t* p, uint32_t v)
{
  p[0] = static_cast<uint8_t>(v & 0xFFu);
  p[1] = static_cast<uint8_t>((v >> 8u) & 0xFFu);
  p[2] = static_cast<uint8_t>((v >> 16u) & 0xFFu);
  p[3] = static_cast<uint8_t>((v >> 24u) & 0xFFu);
}

/// @brief 构造单字节未知命令（0xFF）响应 / Build single-byte unknown command response
inline ErrorCode BuildUnknownCmdResponse(uint8_t* resp, uint16_t cap, uint16_t& out_len)
{
  if (!resp || cap < 1u)
  {
    out_len = 0u;
    return ErrorCode::NOT_FOUND;
  }
  resp[0] = 0xFFu;
  out_len = 1u;
  return ErrorCode::OK;
}

/// @brief 构造不支持命令响应（与未知命令同为 0xFF）/ Build unsupported command response
inline ErrorCode BuildNotSupportResponse(uint8_t* resp, uint16_t resp_cap,
                                         uint16_t& out_len)
{
  return BuildUnknownCmdResponse(resp, resp_cap, out_len);
}

/// @brief 构造两字节 [命令号, 状态码] 标准响应 / Build two-byte [cmd, status] response
inline ErrorCode BuildCmdStatusResponse(uint8_t cmd, uint8_t status, uint8_t* resp,
                                        uint16_t cap, uint16_t& out_len)
{
  if (!resp || cap < 2u)
  {
    out_len = 0u;
    return ErrorCode::NOT_FOUND;
  }
  resp[0] = cmd;
  resp[1] = status;
  out_len = 2u;
  return ErrorCode::OK;
}

/// @brief 命令长度预扫描结果 / Command boundary scan result
enum class DapCommandScan : uint8_t
{
  COMPLETE,   ///< 长度已知且已收齐 / Length known and fully received
  NEED_MORE,  ///< 命令已识别但还没收齐 / Recognised but not fully received
  UNKNOWN,    ///< 无法由内容确定长度 / Length cannot be derived from the content
};

/// @brief SWJ 引脚电平影子与可选 nRESET 句柄 / SWJ pin shadow state and optional
///        nRESET handle
struct DapSwjPinState
{
  LibXR::GPIO* nreset_gpio = nullptr;  ///< 可选 nRESET 引脚 / Optional nRESET GPIO
  /// @brief SWJ 影子寄存器 / SWJ pin shadow bits
  uint8_t shadow = static_cast<uint8_t>(DapLinkV2Def::DAP_SWJ_SWDIO_TMS |
                                        DapLinkV2Def::DAP_SWJ_NRESET);
};

/**
 * @brief CMSIS-DAP v2 通用成帧、信息查询与基础系统命令处理器 / CMSIS-DAP v2 framing,
 *        info queries, and core non-SWD/JTAG command handler
 */
class DapLinkV2Framing
{
 public:
  /// @brief 设置 DAP_Info 字符串表 / Set DAP_Info string table
  void SetInfoStrings(const DapLinkV2InfoStrings& info) { info_ = info; }

  /// @brief 注册命令钩子、厂商长度钩子与标准命令完成钩子 / Register command,
  ///        vendor-length, and post-dispatch completion hooks
  void SetCommandHook(DapCommandHookFun hook, void* ctx,
                      DapCommandLengthHookFun length_hook,
                      DapCommandPostHookFun post_hook = nullptr)
  {
    command_hook_ = hook;
    command_hook_ctx_ = ctx;
    command_length_hook_ = length_hook;
    command_post_hook_ = post_hook;
  }

  /// @brief 尝试执行已注册的命令钩子 / Invoke registered command hook if installed
  bool TryCommandHook(const uint8_t* req, uint16_t req_len, uint8_t* resp,
                      uint16_t resp_cap, uint16_t& out_len) const
  {
    return command_hook_ != nullptr &&
           command_hook_(command_hook_ctx_, req, req_len, resp, resp_cap, out_len);
  }

  /// @brief 标准命令分发完成后通知完成钩子 / Notify post-dispatch observer after
  ///        standard command execution
  void NotifyCommandPostHook(const uint8_t* req, uint16_t req_len, const uint8_t* resp,
                             uint16_t out_len) const
  {
    if (command_post_hook_ != nullptr)
    {
      command_post_hook_(command_hook_ctx_, req, req_len, resp, out_len);
    }
  }

  /// @brief 解析批命令流中单条命令长度 / Parse length of one command inside a batch
  bool ParseQueuedCommandLength(const uint8_t* req, uint16_t avail,
                                uint16_t& cmd_len) const;
  /// @brief 从收到的数据扫描命令完整长度 / Scan received buffer for complete command
  ///        length
  DapCommandScan ScanCommand(const uint8_t* req, uint16_t avail, uint16_t& length) const;
  /// @brief 校验 DAP_ExecuteCommands / DAP_QueueCommands 批次边界 / Validate inline batch
  ///        command boundaries
  bool ValidateInlineCommands(const uint8_t* req, uint16_t req_len) const;

  /// @brief 处理 DAP_Info 请求 / Handle DAP_Info query
  ErrorCode HandleInfo(bool jtag_active, uint8_t packet_count, uint16_t dap_packet_size,
                       const uint8_t* req, uint16_t req_len, uint8_t* resp,
                       uint16_t resp_cap, uint16_t& out_len) const;

  /// @brief 处理 DAP_HostStatus 请求 / Handle DAP_HostStatus command
  static ErrorCode HandleHostStatus(const uint8_t* req, uint16_t req_len, uint8_t* resp,
                                    uint16_t resp_cap, uint16_t& out_len);
  /// @brief 处理 DAP_Delay 延时请求 / Handle DAP_Delay command
  static ErrorCode HandleDelay(const uint8_t* req, uint16_t req_len, uint8_t* resp,
                               uint16_t resp_cap, uint16_t& out_len);
  /// @brief 处理 DAP_SWD_Configure 请求 / Handle DAP_SWD_Configure command
  static ErrorCode HandleSWDConfigure(DapLinkV2Def::SwdConfig& swd_cfg,
                                      const uint8_t* req, uint16_t req_len, uint8_t* resp,
                                      uint16_t resp_cap, uint16_t& out_len);
  /// @brief 重置 SWJ 引脚影子与 nRESET 电平状态 / Reset SWJ pin shadow and nRESET state
  static void ResetSwjShadow(DapSwjPinState& pins);
  /// @brief 执行 SWJ_Sequence 后更新 SWJ 引脚影子 / Update SWJ pin shadow after
  ///        SWJ_Sequence
  static void UpdateSwjShadowAfterSeq(DapSwjPinState& pins, uint32_t bit_count,
                                      const uint8_t* data);
  /// @brief 驱动可选 nRESET GPIO 并同步影子 / Drive optional nRESET GPIO and update
  ///        shadow
  static void DriveReset(DapSwjPinState& pins, bool release);
  /// @brief 读取当前 SWJ 引脚状态（含 nRESET 影子）/ Read current SWJ pin state
  static uint8_t ReadSwjPins(const DapSwjPinState& pins);
  /// @brief 处理 DAP_ResetTarget 请求 / Handle DAP_ResetTarget command
  static ErrorCode HandleResetTarget(DapSwjPinState& pins, uint8_t* resp,
                                     uint16_t resp_cap, uint16_t& out_len);
  /// @brief 处理 DAP_SWJ_Pins 请求 / Handle DAP_SWJ_Pins command
  static ErrorCode HandleSWJPins(DapSwjPinState& pins, const uint8_t* req,
                                 uint16_t req_len, uint8_t* resp, uint16_t resp_cap,
                                 uint16_t& out_len);

 private:
  /// @brief 按三态解析单条非批命令的长度 / Parse one non-batch command length in 3 states
  DapCommandScan ScanSingleCommand(const uint8_t* req, uint16_t avail,
                                   uint16_t& cmd_len) const;
  /// @brief 按三态解析批命令容器及全部子命令边界 / Scan batch command container and
  /// children
  DapCommandScan ScanCommandBatch(const uint8_t* req, uint16_t avail,
                                  uint16_t& total_len) const;

  static ErrorCode BuildInfoStringResponse(uint8_t cmd, const char* str, uint8_t* resp,
                                           uint16_t resp_cap, uint16_t& out_len);
  static ErrorCode BuildInfoU8Response(uint8_t cmd, uint8_t val, uint8_t* resp,
                                       uint16_t resp_cap, uint16_t& out_len);
  static ErrorCode BuildInfoU16Response(uint8_t cmd, uint16_t val, uint8_t* resp,
                                        uint16_t resp_cap, uint16_t& out_len);
  static ErrorCode BuildInfoU32Response(uint8_t cmd, uint32_t val, uint8_t* resp,
                                        uint16_t resp_cap, uint16_t& out_len);

  DapCommandHookFun command_hook_ = nullptr;
  DapCommandLengthHookFun command_length_hook_ = nullptr;
  DapCommandPostHookFun command_post_hook_ = nullptr;
  void* command_hook_ctx_ = nullptr;
  DapLinkV2InfoStrings info_{"XRobot", "DAPLinkV2", "00000001", "2.0.0", "XRUSB",
                             "XRDAP",  "XRobot",    "DAP_DEMO", "0.1.0"};
};

}  // namespace LibXR::USB::Detail
