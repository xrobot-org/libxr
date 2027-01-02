#pragma once

#include "main.h"

namespace LibXR
{

/**
 * @brief 确认链接器对 `HAL_PCD_IRQHandler` 的 `--wrap` 已生效 / Verify that linker
 *        `--wrap=HAL_PCD_IRQHandler` is active
 * @note 核验包装编译单元自身对 `HAL_PCD_IRQHandler` 的最终链接地址；若开启 LTO 且未将
 *       `stm32*_hal_pcd.c` 排除在 LTO 之外，CubeMX 调用方仍可能被直接绑定。
 *       Checks the linked address seen by the wrapper unit; if LTO is enabled without
 *       excluding `stm32*_hal_pcd.c`, CubeMX callers may still bind directly.
 */
void STM32USBRequireWrap();

#if defined(HAL_PCD_MODULE_ENABLED)
/**
 * @brief 最近一次传入 `HAL_PCD_Init` 的句柄 / Latest handle passed to `HAL_PCD_Init`
 * @pre 传入 `HAL_PCD_Init` 的非空句柄须在后续 `HAL_PCD_Init`、USB 设备构造及 F1/F3
 *      运行期连接回调期间保持有效（如 CubeMX 全局
 * `hpcd_*`），不可传入随后销毁的局部对象。 Any non-null handle passed to `HAL_PCD_Init`
 * must remain valid across subsequent `HAL_PCD_Init` calls, USB device construction, and
 * F1/F3 runtime connection callbacks (e.g. CubeMX global `hpcd_*`); never pass a
 * short-lived local object.
 */
PCD_HandleTypeDef* STM32USBInitHandle();

namespace Detail
{
/**
 * @brief 调用 `HAL_PCD_MspInit` 并按需返回持久句柄 / Invoke `HAL_PCD_MspInit` and
 *        optionally return a persistent handle
 * @pre 已通过 `HAL_PCD_Init` 登记的句柄须满足 `STM32USBInitHandle()` 的持久寿命要求。
 *      Any handle registered via `HAL_PCD_Init` must satisfy the lifetime precondition
 *      of `STM32USBInitHandle()`.
 */
PCD_HandleTypeDef* STM32USBMspInit(PCD_TypeDef& instance, bool keep_handle = false);
}  // namespace Detail
#endif

}  // namespace LibXR
