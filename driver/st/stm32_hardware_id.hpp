#pragma once

#include "hardware_id.hpp"

namespace LibXR
{

/**
 * @brief STM32 全系列硬件唯一 ID 实现 / STM32 hardware unique ID implementation
 *
 * @note  在 STM32H5/C5/G5 等启用 `ICACHE` 且 `UID_BASE == 0x08FFF800`
 * 的芯片上，构造期间会 临时关闭中断并尝试旁路 `ICACHE` 后以 32-bit 对齐读取 UID；若
 * `ICACHE` 被 TrustZone `GTZC` 锁定导致无法关闭，则会安全中止读取并置为空标识（`Empty()
 * == true`），不会 触发 BusFault。在 STM32H7R/S（`0x08FFF800` 且带 Cortex-M7
 * D-Cache）上，若已启用 D-Cache 但尚未启用 MPU 将 `0x08FFF000–0x08FFFFFF` 配置为
 * Non-cacheable，同样会 安全中止并返回空标识以防触发双位 ECC BusFault。 On STM32H5/C5/G5
 * devices with `ICACHE` and `UID_BASE == 0x08FFF800`, construction briefly masks
 * interrupts and disables `ICACHE` around 32-bit UID reads; if `ICACHE` is locked by
 * TrustZone `GTZC`, reading aborts safely leaving the ID empty rather than faulting. On
 * STM32H7R/S (`0x08FFF800` with Cortex-M7 D-Cache), if D-Cache is enabled without MPU
 * enabled to mark `0x08FFF000–0x08FFFFFF` Non-cacheable, reading also aborts safely
 * returning empty.
 */
class STM32HardwareID : public HardwareID
{
 public:
  /**
   * @brief 读取当前芯片硬件唯一 ID / Read the STM32 unique device identifier
   */
  STM32HardwareID() noexcept;

  /**
   * @brief 使用自定义字节序列构造（测试或注入用） / Construct with custom bytes (for
   * testing/injection)
   * @param custom_id 自定义只读字节视图 / Custom raw data view
   */
  explicit STM32HardwareID(ConstRawData custom_id) noexcept : HardwareID(custom_id) {}
};

}  // namespace LibXR
