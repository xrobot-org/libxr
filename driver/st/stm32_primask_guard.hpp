#pragma once

#include <atomic>
#include <cstdint>

#include "main.h"

namespace LibXR
{

/**
 * @brief STM32 极短临界区 RAII PRIMASK 保护器（设计目标 < 1 us，仅用于寄存器/状态字读写，
 * 禁止调用 OS API） / RAII PRIMASK guard for short STM32 critical sections
 * (target < 1 us; register/state access only; OS API calls are forbidden inside).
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
