#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C"
{
#endif

  /**
   * @brief 在 NMI 处理函数中处理 Flash 双位 ECC 错误 /
   *        Handle Flash double ECC error in NMI_Handler.
   * @return 双位 ECC 错误已置位并清除返回 `true`，其他原因返回 `false` /
   *         `true` if double ECC error was set and cleared, else `false`.
   * @note G0/G4/L4/L5/WB/WL/U0/U3/U5/WBA/H5 读到硬件上报的双位 ECC 错误单元会触发 NMI
   *       （据 ST AN4894，擦写中断不保证必然触发 ECC，仅读出无错不能证明事务原子性）。在
   *       `NMI_Handler` 中调用本函数可清除单/双位 ECC 标志（H5 并失效 ICACHE）并返回
   *       `true` 继续执行，返回后应用仍须校验记录完整性；无此 NMI 的系列恒返回 `false`。
   *       On NMI-ECC families, hardware-reported double-bit ECC errors raise NMI
   *       (per ST AN4894, interrupted erase/write is not guaranteed to trigger ECC, so a
   *       clean read alone does not prove atomicity); call in `NMI_Handler` to clear ECC
   *       flags (and invalidate ICACHE on H5) and return `true` to resume; application
   *       code must still validate record integrity after return (`false` if no NMI):
   * @code
   * void NMI_Handler(void)
   * {
   *   if (libxr_stm32_flash_ecc_nmi())
   *   {
   *     return;
   *   }
   *   ...
   * }
   * @endcode
   */
  bool libxr_stm32_flash_ecc_nmi(void);

#ifdef __cplusplus
}
#endif
