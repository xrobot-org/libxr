#pragma once

#include <cstdint>

#include "hpm_soc.h"

#define CSR_MSTATUS_MIE_MASK (0x8U)
#define SDK_DECLARE_EXT_ISR_M(irq, fn)

uint32_t disable_global_irq(uint32_t mask);
void restore_global_irq(uint32_t state);
void intc_m_enable_irq_with_priority(uint32_t irq, uint32_t priority);
void intc_m_disable_irq(uint32_t irq);

static inline void intc_set_irq_priority(uint32_t irq, uint32_t priority)
{
  if (irq >= 1U && irq <= 72U)
  {
    HPM_PLIC->PRIORITY[irq - 1U] = priority;
  }
}
