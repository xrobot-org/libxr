#pragma once

#include "hardware_id.hpp"

namespace LibXR
{

/**
 * @brief 先楫 HPMicro 系列硬件唯一 ID 实现 / HPMicro hardware unique ID implementation
 *
 * @note  通过 `hpm_otp_table.h` 的 `OTP_TABLE_UUID_OFFSET` 与 `otp_read_from_shadow()`
 * 读取 128-bit OTP UUID，兼容分离 `HPM_OTPSHW` 与统一 `HPM_OTP`，且不经 BootROM。 Reads
 * the 128-bit OTP UUID via `OTP_TABLE_UUID_OFFSET` and `otp_read_from_shadow()`, avoiding
 * BootROM dependencies.
 */
class HPMHardwareID : public HardwareID
{
 public:
  /**
   * @brief 读取当前 HPM 芯片 OTP UUID / Read HPM OTP UUID
   */
  HPMHardwareID() noexcept;

  /**
   * @brief 使用自定义字节序列构造（测试或注入用） / Construct with custom bytes (for
   * testing/injection)
   * @param custom_id 自定义只读字节视图 / Custom raw data view
   */
  explicit HPMHardwareID(ConstRawData custom_id) noexcept : HardwareID(custom_id) {}
};

}  // namespace LibXR
