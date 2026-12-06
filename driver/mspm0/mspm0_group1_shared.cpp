#include "mspm0_group1_shared.hpp"

#include <ti/devices/msp/msp.h>

namespace LibXR::MSPM0Group1Shared
{
namespace
{
// INT_GROUP1 的成员共用一个中断号；优先级低于 SysTick 时基。
// 首次优先级设置与标志发布置于单核 Cortex-M0+ PRIMASK 临界区内，避免多任务并发构造时
// 后恢复任务覆盖应用已调整的中断优先级；退出临界区后无条件使能中断线。
// The INT_GROUP1 members share one interrupt number; the priority stays below the
// SysTick timebase. First-time priority setup and flag publication run inside a
// single-core Cortex-M0+ PRIMASK critical section so preempted initializers cannot
// overwrite an application-customized priority later.
void EnableIRQ(IRQn_Type irqn, uint32_t irq_priority)
{
  REQUIRE(irq_priority >= 1U && irq_priority < (1U << __NVIC_PRIO_BITS));
  if (group1_irq_priority_initialized.load(std::memory_order_acquire) == 0U)
  {
    const uint32_t PRIMASK = __get_PRIMASK();
    __disable_irq();
    if (group1_irq_priority_initialized.load(std::memory_order_relaxed) == 0U)
    {
      NVIC_SetPriority(irqn, irq_priority);
      group1_irq_priority_initialized.store(1U, std::memory_order_release);
    }
    __set_PRIMASK(PRIMASK);
  }
  NVIC_EnableIRQ(irqn);
}
}  // namespace

void RegisterSource(uint32_t slot, IrqFn fn, uint32_t irq_priority)
{
  group1_irq_table.RegisterAt(slot, fn);
  EnableGroup1IRQ(irq_priority);
}

void EnableGroup1IRQ(uint32_t irq_priority)
{
#if defined(GPIOA_BASE)
  EnableIRQ(GPIOA_INT_IRQn, irq_priority);
#elif defined(GPIOB_BASE)
  EnableIRQ(GPIOB_INT_IRQn, irq_priority);
#elif defined(GPIOC_BASE)
  EnableIRQ(GPIOC_INT_IRQn, irq_priority);
#elif defined(COMP0_BASE)
  EnableIRQ(COMP0_INT_IRQn, irq_priority);
#elif defined(COMP1_BASE)
  EnableIRQ(COMP1_INT_IRQn, irq_priority);
#elif defined(COMP2_BASE)
  EnableIRQ(COMP2_INT_IRQn, irq_priority);
#elif defined(TRNG_BASE)
  EnableIRQ(TRNG_INT_IRQn, irq_priority);
#else
  (void)irq_priority;
#endif
}
}  // namespace LibXR::MSPM0Group1Shared

// NOLINTNEXTLINE(readability-identifier-naming)
extern "C" void GROUP1_IRQHandler(void)
{
  const uint32_t IIDX = DL_Interrupt_getPendingGroup(DL_INTERRUPT_GROUP_1);
  if (IIDX != 0U)
  {
    LibXR::MSPM0Group1Shared::group1_irq_table.DispatchAt(IIDX - 1U);
  }
}
