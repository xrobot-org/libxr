#pragma once

#include <atomic>
#include <cstdint>

#include "main.h"

namespace LibXR
{

/**
 * @brief STM32 临界区 RAII PRIMASK 保护器（运行时热路径设计目标 < 1 us；仅用于
 * 寄存器/状态字读写或初始化期硬件重配，禁止调用 OS API） /
 * RAII PRIMASK guard for STM32 critical sections (hot-path target < 1 us;
 * cold-path hardware reconfiguration such as STM32GPIO::SetConfig() calling
 * HAL_GPIO_Init() may hold PRIMASK for several microseconds on slower MCUs
 * e.g. ~3-5 us at 64 MHz Cortex-M0+ and should run during init or low-priority
 * contexts; OS API calls are always forbidden inside).
 */
class STM32PrimaskGuard
{
 public:
  /**
   * @brief 保存当前 PRIMASK 并屏蔽全局中断 / Save PRIMASK and disable IRQs.
   */
  STM32PrimaskGuard() : primask_(__get_PRIMASK())
  {
    __disable_irq();
    std::atomic_signal_fence(std::memory_order_acq_rel);
  }

  /**
   * @brief 恢复进入临界区前的 PRIMASK 状态 / Restore prior PRIMASK state.
   */
  ~STM32PrimaskGuard()
  {
    std::atomic_signal_fence(std::memory_order_acq_rel);
    __set_PRIMASK(primask_);
  }

  /// 禁止拷贝构造 / Copy construction disabled.
  STM32PrimaskGuard(const STM32PrimaskGuard&) = delete;
  /// 禁止拷贝赋值 / Copy assignment disabled.
  STM32PrimaskGuard& operator=(const STM32PrimaskGuard&) = delete;

 private:
  uint32_t primask_;
};

}  // namespace LibXR
