#pragma once

#include <cstdint>

#include "hc32_def.hpp"
#include "timebase.hpp"

namespace LibXR
{

/**
 * @class HC32Timebase
 * @brief 基于硬件定时器的 HC32F401 时间基准 / HC32F401 timebase on a hardware timer.
 *
 * 定时器以 1 MHz 计数，每 1 ms 产生一次更新中断。中断优先级为 0，且不调用 RTOS 接口。
 * 驱动定义了 TIM2～TIM7 和 TIM9 的中断入口。
 * The timer counts at 1 MHz and raises an update interrupt every 1 ms at priority 0
 * without calling RTOS APIs. The driver defines the TIM2 to TIM7 and TIM9 vectors.
 */
class HC32Timebase : public Timebase
{
 public:
  /**
   * @brief 构造时间基准 / Construct the timebase.
   * @param timer TIM2～TIM7 或 TIM9 中的一个 / One of TIM2 to TIM7 or TIM9.
   * @pre 系统时钟已配置，且该定时器的输入时钟是 1 MHz 的整数倍。
   *      System clocks are configured and the timer input clock is a multiple of 1 MHz.
   */
  explicit HC32Timebase(TIM_TypeDef& timer);

  /// 更新中断入口 / Update interrupt entry.
  static void OnInterrupt();
};

}  // namespace LibXR
