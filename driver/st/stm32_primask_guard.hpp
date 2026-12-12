#pragma once

#include <atomic>
#include <cstdint>

#include "main.h"

namespace LibXR
{

/**
 * @brief STM32 极短临界区 RAII PRIMASK 保护器（< 1 us，仅用于寄存器/状态字读写，禁止调用
 * OS API） / RAII PRIMASK guard for sub-microsecond STM32 critical sections
 * (register/state access only; OS API calls are forbidden inside).
 */
class STM32PrimaskGuard
{
 public:
  STM32PrimaskGuard() : primask_(__get_PRIMASK())
  {
    __disable_irq();
    std::atomic_signal_fence(std::memory_order_acq_rel);
  }

  ~STM32PrimaskGuard()
  {
    std::atomic_signal_fence(std::memory_order_acq_rel);
    __set_PRIMASK(primask_);
  }

  STM32PrimaskGuard(const STM32PrimaskGuard&) = delete;
  STM32PrimaskGuard& operator=(const STM32PrimaskGuard&) = delete;

 private:
  uint32_t primask_;
};

}  // namespace LibXR
