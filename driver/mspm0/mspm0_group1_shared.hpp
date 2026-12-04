#pragma once

#include <ti/driverlib/m0p/dl_interrupt.h>

#include <atomic>
#include <cstdint>

#include "shared_resource.hpp"

namespace LibXR::MSPM0Group1Shared
{
/**
 * @brief MSPM0 INT_GROUP1 共享中断分发表 / MSPM0 INT_GROUP1 shared-IRQ dispatch table.
 *
 * 直接以硬件子向量索引 `IIDX - 1U`（0..6）作为固定槽位，在 `GROUP1_IRQHandler` 中按
 * $O(1)$ 直取分发；采用永久登记语义：同槽位相同回调可安全并发幂等登记，空指针或冲突
 * 回调触发 `REQUIRE`。
 * Maps hardware sub-vector indices `IIDX - 1U` (`0..6`) directly to fixed slots for
 * $O(1)$ dispatch in `GROUP1_IRQHandler`. Uses permanent registration: same-slot
 * identical handlers register idempotently across concurrent callers, while null or
 * conflicting handlers fail fatally via `REQUIRE`.
 */
using IrqTable = SharedIrqTable<7U>;
using IrqFn = IrqTable::Handler;

constinit inline IrqTable group1_irq_table{};
constinit inline std::atomic<uint32_t> group1_irq_priority_initialized{0U};

/**
 * @brief 在指定固定槽位登记 GROUP1 回调并使能 GROUP1 中断线 /
 *        Register a GROUP1 handler at fixed `slot` and enable `GROUP1_IRQn`.
 *
 * 非内联定义使静态库 `libxr.a` 链接时必然保留 `GROUP1_IRQHandler` 所在目标文件。
 * Out-of-line definition ensures static library linking retains the object containing
 * `GROUP1_IRQHandler`.
 *
 * @param slot 固定硬件槽位下标（`IIDX - 1U`） / Fixed hardware slot index (`IIDX - 1U`).
 * @param fn 中断回调函数（不可为空） / Non-null IRQ callback.
 */
void RegisterSource(uint32_t slot, IrqFn fn);

/**
 * @brief 首次设置 GROUP1 NVIC 优先级，并在每次调用时使能 GROUP1 中断线 /
 *        Initialize GROUP1 NVIC priority once and enable `GROUP1_IRQn` on every call.
 *
 * 首次优先级设置（`1U`）与 `group1_irq_priority_initialized` 置位在同一单核 Cortex-M0+
 * `PRIMASK` 临界区内原子完成，确保先恢复的并发构造任务不会在应用调整优先级后迟到覆盖；
 * 支持调用方在执行过 `NVIC_DisableIRQ()` 后再次通过本函数重新使能共享中断线。
 * First-time priority setup (`1U`) and `group1_irq_priority_initialized` publication run
 * inside a single-core Cortex-M0+ `PRIMASK` critical section so concurrent port
 * initializers cannot overwrite a later application-configured priority. Allows callers
 * to re-enable the shared IRQ after `NVIC_DisableIRQ()`.
 */
// NOLINTNEXTLINE(readability-identifier-naming)
void EnableGroup1IRQ();

// NOLINTNEXTLINE(readability-identifier-naming)
inline void RegisterGPIOA(IrqFn fn)
{
#if defined(GPIOA_BASE)
  static_assert(static_cast<uint32_t>(DL_INTERRUPT_GROUP1_IIDX_GPIOA) >= 1U &&
                static_cast<uint32_t>(DL_INTERRUPT_GROUP1_IIDX_GPIOA) <= 7U);
  RegisterSource(static_cast<uint32_t>(DL_INTERRUPT_GROUP1_IIDX_GPIOA) - 1U, fn);
#else
  (void)fn;
#endif
}

// NOLINTNEXTLINE(readability-identifier-naming)
inline void RegisterGPIOB(IrqFn fn)
{
#if defined(GPIOB_BASE)
  static_assert(static_cast<uint32_t>(DL_INTERRUPT_GROUP1_IIDX_GPIOB) >= 1U &&
                static_cast<uint32_t>(DL_INTERRUPT_GROUP1_IIDX_GPIOB) <= 7U);
  RegisterSource(static_cast<uint32_t>(DL_INTERRUPT_GROUP1_IIDX_GPIOB) - 1U, fn);
#else
  (void)fn;
#endif
}

// NOLINTNEXTLINE(readability-identifier-naming)
inline void RegisterGPIOC(IrqFn fn)
{
#if defined(GPIOC_BASE)
  static_assert(static_cast<uint32_t>(DL_INTERRUPT_GROUP1_IIDX_GPIOC) >= 1U &&
                static_cast<uint32_t>(DL_INTERRUPT_GROUP1_IIDX_GPIOC) <= 7U);
  RegisterSource(static_cast<uint32_t>(DL_INTERRUPT_GROUP1_IIDX_GPIOC) - 1U, fn);
#else
  (void)fn;
#endif
}

// NOLINTNEXTLINE(readability-identifier-naming)
inline void RegisterCOMP0(IrqFn fn)
{
#if defined(COMP0_BASE)
  static_assert(static_cast<uint32_t>(DL_INTERRUPT_GROUP1_IIDX_COMP0) >= 1U &&
                static_cast<uint32_t>(DL_INTERRUPT_GROUP1_IIDX_COMP0) <= 7U);
  RegisterSource(static_cast<uint32_t>(DL_INTERRUPT_GROUP1_IIDX_COMP0) - 1U, fn);
#else
  (void)fn;
#endif
}

// NOLINTNEXTLINE(readability-identifier-naming)
inline void RegisterCOMP1(IrqFn fn)
{
#if defined(COMP1_BASE)
  static_assert(static_cast<uint32_t>(DL_INTERRUPT_GROUP1_IIDX_COMP1) >= 1U &&
                static_cast<uint32_t>(DL_INTERRUPT_GROUP1_IIDX_COMP1) <= 7U);
  RegisterSource(static_cast<uint32_t>(DL_INTERRUPT_GROUP1_IIDX_COMP1) - 1U, fn);
#else
  (void)fn;
#endif
}

// NOLINTNEXTLINE(readability-identifier-naming)
inline void RegisterCOMP2(IrqFn fn)
{
#if defined(COMP2_BASE)
  static_assert(static_cast<uint32_t>(DL_INTERRUPT_GROUP1_IIDX_COMP2) >= 1U &&
                static_cast<uint32_t>(DL_INTERRUPT_GROUP1_IIDX_COMP2) <= 7U);
  RegisterSource(static_cast<uint32_t>(DL_INTERRUPT_GROUP1_IIDX_COMP2) - 1U, fn);
#else
  (void)fn;
#endif
}

// NOLINTNEXTLINE(readability-identifier-naming)
inline void RegisterTRNG(IrqFn fn)
{
#if defined(TRNG_BASE)
  static_assert(static_cast<uint32_t>(DL_INTERRUPT_GROUP1_IIDX_TRNG) >= 1U &&
                static_cast<uint32_t>(DL_INTERRUPT_GROUP1_IIDX_TRNG) <= 7U);
  RegisterSource(static_cast<uint32_t>(DL_INTERRUPT_GROUP1_IIDX_TRNG) - 1U, fn);
#else
  (void)fn;
#endif
}
}  // namespace LibXR::MSPM0Group1Shared
