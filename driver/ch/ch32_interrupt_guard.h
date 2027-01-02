#pragma once

#include <stdint.h>

#if !defined(__riscv_zicsr) || !defined(__riscv_zifencei)
#error "CH32 interrupt guards require the RISC-V Zicsr and Zifencei extensions"
#endif

// GCC -Os / -flto 下 ipa-icf 会把函数体相同的 interrupt 入口合并为 jal 包装器，
// 被调入口末尾的 mret 会提前退出中断态并错位栈指针；noipa 阻止跨过程合并与克隆。
// Under GCC -Os / -flto, ipa-icf folds identical interrupt handlers into a jal wrapper
// whose callee returns via mret, exiting interrupt mode early with a shifted sp;
// noipa prevents interprocedural folding and cloning.
#if defined(__GNUC__) && !defined(__clang__)
#define LIBXR_CH32_WCH_FAST_ISR __attribute__((interrupt("WCH-Interrupt-fast"), noipa))
#else
#define LIBXR_CH32_WCH_FAST_ISR __attribute__((interrupt("WCH-Interrupt-fast")))
#endif

enum
{
  LIBXR_CH32_INTERRUPT_ENABLE_MASK = 0x88U,
};

// 保存并屏蔽中断，随后同步取指 / Save and mask interrupts, then synchronize instructions.
static inline uint32_t libxr_ch32_interrupt_save_and_disable(void)
{
  uint32_t interrupt_state;
  const uint32_t mask = LIBXR_CH32_INTERRUPT_ENABLE_MASK;
  __asm volatile("csrrc %0, 0x800, %1\n\tfence.i"
                 : "=r"(interrupt_state)
                 : "r"(mask)
                 : "memory");
  return interrupt_state;
}

// 只恢复原本启用的中断位 / Restore only interrupt bits that were previously enabled.
static inline void libxr_ch32_interrupt_restore(uint32_t interrupt_state)
{
  const uint32_t restore = interrupt_state & LIBXR_CH32_INTERRUPT_ENABLE_MASK;
  if (restore != 0U)
  {
    __asm volatile("csrs 0x800, %0" : : "r"(restore) : "memory");
  }
}

#ifdef __cplusplus
#include <atomic>

namespace LibXR
{
/// @brief CH32 局部关中断守卫 / CH32 scoped interrupt mask guard.
class Ch32IrqGuard
{
 public:
  /// @brief 保存并屏蔽中断 / Save and mask interrupts.
  Ch32IrqGuard() : irq_state_(libxr_ch32_interrupt_save_and_disable())
  {
    std::atomic_signal_fence(std::memory_order_acq_rel);
  }

  /// @brief 恢复原中断使能状态 / Restore prior interrupt enable state.
  ~Ch32IrqGuard()
  {
    std::atomic_signal_fence(std::memory_order_acq_rel);
    libxr_ch32_interrupt_restore(irq_state_);
  }

  Ch32IrqGuard(const Ch32IrqGuard&) = delete;
  Ch32IrqGuard& operator=(const Ch32IrqGuard&) = delete;

 private:
  uint32_t irq_state_;
};
}  // namespace LibXR
#endif
