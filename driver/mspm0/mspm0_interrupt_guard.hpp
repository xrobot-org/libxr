#pragma once

#include <ti/devices/msp/msp.h>

#include <atomic>
#include <cstdint>

namespace LibXR
{
/// @brief MSPM0 局部关中断守卫 / MSPM0 scoped interrupt mask guard.
class PrimaskGuard
{
 public:
  /// @brief 保存并屏蔽中断 / Save and mask interrupts.
  PrimaskGuard() : primask_(__get_PRIMASK())
  {
    __disable_irq();
    std::atomic_signal_fence(std::memory_order_acq_rel);
  }

  /// @brief 恢复原中断使能状态 / Restore prior interrupt enable state.
  ~PrimaskGuard()
  {
    std::atomic_signal_fence(std::memory_order_acq_rel);
    __set_PRIMASK(primask_);
  }

  PrimaskGuard(const PrimaskGuard&) = delete;
  PrimaskGuard& operator=(const PrimaskGuard&) = delete;

 private:
  uint32_t primask_;
};
}  // namespace LibXR
