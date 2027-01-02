#pragma once

#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"

// ESP Xtensa 头文件的宏会与 USB 端点类型名称冲突。
// ESP Xtensa headers expose a macro that conflicts with the USB endpoint type.
#if defined(ESP_PLATFORM) && defined(INTERRUPT)
#undef INTERRUPT
#endif

namespace LibXR
{
typedef SemaphoreHandle_t libxr_mutex_handle;
typedef SemaphoreHandle_t libxr_semaphore_handle;
typedef TaskHandle_t libxr_thread_handle;

static_assert(sizeof(TickType_t) >= sizeof(uint32_t),
              "FreeRTOS TickType_t must hold LibXR millisecond timestamps");

extern uint32_t libxr_freertos_timebase_tick_offset;

/**
 * @brief FreeRTOS 平台初始化 / FreeRTOS platform initialization.
 * @param timer_pri 定时器任务优先级 / Timer task priority.
 * @param timer_stack_depth 定时器任务栈深度 / Timer task stack depth.
 * @note 非 ESP 平台通过 `--wrap=xTaskIncrementTick` 驱动 `DriverAsyncCondition`；
 *       ESP-IDF 由 `PlatformInit()` 挂接 CPU 0 tick 钩子，且须配置
 *       `CONFIG_FREERTOS_HZ=1000`（默认 100 Hz 会触发 1 kHz `static_assert` 失败）。
 *       Non-ESP targets drive `DriverAsyncCondition` via `--wrap=xTaskIncrementTick`;
 *       ESP-IDF attaches a CPU 0 tick hook in `PlatformInit()` and requires
 *       `CONFIG_FREERTOS_HZ=1000` (the 100 Hz default fails the 1 kHz `static_assert`).
 */
void PlatformInit(uint32_t timer_pri = 2,
                  uint32_t timer_stack_depth = 512);  // NOLINT
}  // namespace LibXR
