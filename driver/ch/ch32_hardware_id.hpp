#pragma once

#include "hardware_id.hpp"

namespace LibXR
{

/**
 * @brief WCH CH32 系列硬件唯一 ID 实现 / WCH CH32 hardware unique ID implementation
 *
 * @note  在具备 `OB_BASE` 的 CH32 器件上读取 96-bit `ESIG_UNIID`（自动适配 `CH32M030`
 *        的 `0x1FFFF3A8` 与其余系列的 `0x1FFFF7E8`）；不具备 `OB_BASE` 时安全置为空标识。
 *        Reads the 96-bit `ESIG_UNIID` on CH32 devices defining `OB_BASE` (`0x1FFFF3A8`
 * on `CH32M030`, `0x1FFFF7E8` otherwise); resets to empty if unavailable.
 */
class CH32HardwareID : public HardwareID
{
 public:
  /**
   * @brief 读取当前 CH32 芯片硬件唯一 ID / Read the CH32 unique device identifier
   */
  CH32HardwareID() noexcept;

  /**
   * @brief 使用自定义字节序列构造（测试或注入用） / Construct with custom bytes (for
   * testing/injection)
   * @param custom_id 自定义只读字节视图 / Custom raw data view
   */
  explicit CH32HardwareID(ConstRawData custom_id) noexcept : HardwareID(custom_id) {}
};

}  // namespace LibXR
