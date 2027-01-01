#pragma once

#include <atomic>
#include <cstdint>

#include "hc32f4xx.h"
#include "hc32f4xx_rcc.h"
#include "libxr_def.hpp"

namespace LibXR
{

/**
 * @brief HC32 临界区 RAII PRIMASK 保护器 / RAII PRIMASK guard for HC32 critical sections.
 * @note 仅用于寄存器读改写，内部不得调用 OS API。
 *       Use only for register read-modify-write; never call OS APIs inside.
 */
class HC32PrimaskGuard
{
 public:
  /// 保存当前 PRIMASK 并屏蔽全局中断 / Save PRIMASK and disable IRQs.
  HC32PrimaskGuard() : primask_(__get_PRIMASK())
  {
    __disable_irq();
    std::atomic_signal_fence(std::memory_order_acq_rel);
  }

  /// 恢复进入临界区前的 PRIMASK 状态 / Restore the prior PRIMASK state.
  ~HC32PrimaskGuard()
  {
    std::atomic_signal_fence(std::memory_order_acq_rel);
    __set_PRIMASK(primask_);
  }

  /// 禁止拷贝构造 / Copy construction disabled.
  HC32PrimaskGuard(const HC32PrimaskGuard&) = delete;
  /// 禁止拷贝赋值 / Copy assignment disabled.
  HC32PrimaskGuard& operator=(const HC32PrimaskGuard&) = delete;

 private:
  uint32_t primask_;
};

/**
 * @brief 读取当前总线时钟 / Read the current bus clocks.
 * @return 由 RCC 寄存器和 HSE_VALUE 计算的时钟频率 / Clocks derived from RCC and
 *         HSE_VALUE.
 */
inline RCC_ClocksTypeDef HC32GetClocks()
{
  RCC_ClocksTypeDef clocks{};
  RCC_GetClocksFreq(&clocks);
  return clocks;
}

/**
 * @brief 设置外设中断优先级并开启中断 / Set a peripheral IRQ priority and enable it.
 * @param irqn 中断号 / Interrupt number.
 * @param priority 优先级，必须大于时基优先级 0 / Priority, above timebase priority 0.
 */
inline void HC32EnableIrq(IRQn_Type irqn, uint32_t priority)
{
  ASSERT(priority >= 1U && priority < (1U << __NVIC_PRIO_BITS));
  NVIC_SetPriority(irqn, priority);
  NVIC_ClearPendingIRQ(irqn);
  NVIC_EnableIRQ(irqn);
}

}  // namespace LibXR
