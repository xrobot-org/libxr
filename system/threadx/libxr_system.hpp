#pragma once

#include <stdint.h>

#include "tx_api.h"

namespace LibXR
{
typedef TX_MUTEX libxr_mutex_handle;
typedef TX_SEMAPHORE libxr_semaphore_handle;
typedef TX_THREAD* libxr_thread_handle;

namespace Detail
{
/**
 * @brief 将有限毫秒等待向上换算为 ThreadX tick / Round a finite millisecond wait up to
 *        ticks.
 * @note 超出范围时取最大有限 tick，避免使用永久等待值。
 *       Saturate at the largest finite tick count, excluding the forever sentinel.
 */
[[nodiscard]] inline ULONG MillisecondsToThreadXTicks(uint32_t milliseconds)
{
  const uint64_t ticks =
      (static_cast<uint64_t>(milliseconds) * TX_TIMER_TICKS_PER_SECOND + 999U) / 1000U;
  return ticks >= static_cast<uint64_t>(TX_WAIT_FOREVER) ? TX_WAIT_FOREVER - 1U
                                                         : static_cast<ULONG>(ticks);
}
}  // namespace Detail

/**
 * @brief ThreadX 平台初始化 / ThreadX platform initialization.
 * @param timer_pri 定时器任务优先级 / Timer task priority.
 * @param timer_stack_depth 定时器任务栈深度 / Timer task stack depth.
 * @note 通过 `--wrap=_tx_timer_interrupt` 驱动 `DriverAsyncCondition`；构建 ThreadX
 *       `libxr` 时编译期强制 `1000 % TX_TIMER_TICKS_PER_SECOND == 0`（整毫秒节拍）。
 *       Drives `DriverAsyncCondition` via `--wrap=_tx_timer_interrupt`; ThreadX `libxr`
 *       builds enforce `1000 % TX_TIMER_TICKS_PER_SECOND == 0` at compile time for
 *       integer-ms ticks.
 */
void PlatformInit(uint32_t timer_pri = 2,
                  uint32_t timer_stack_depth = 512);  // NOLINT
}  // namespace LibXR
