#pragma once

#include <ti/driverlib/m0p/dl_interrupt.h>

#include <atomic>
#include <cstdint>

#include "shared_resource.hpp"

namespace LibXR::MSPM0Group1Shared
{
/**
 * @brief MSPM0 INT_GROUP1 共享中断登记表 / MSPM0 INT_GROUP1 shared-IRQ registry.
 *
 * 内部共享中断包装层，采用固定硬件槽位永久登记语义：每个硬件子源（GPIOA/GPIOB/GPIOC/
 * COMP0..2/TRNG）拥有各自独立的固定槽位，通过 32 位原子 `fetch_or(..., release)` 发布，
 * 不同硬件子源（如不同 GPIO 端口）之间的并发构造无数据竞争；同一子源键只允许重复注册
 * 完全相同的 `(fn, ctx)`（同一端口的多线程并发构造仍须由调用方串行化），不支持空指针
 * 注销或覆盖为其他回调。
 * Internal shared-IRQ wrapper using permanent fixed-slot registration: each hardware
 * sub-source (GPIOA/GPIOB/GPIOC/COMP0..2/TRNG) owns an independent fixed slot published
 * with atomic 32-bit `fetch_or(..., release)`, so concurrent construction across
 * different ports/sources is race-free. Re-registering the same source requires identical
 * `(fn, ctx)` (concurrent calls targeting the same port/source still require external
 * serialization); null-pointer unregistration and overwriting with a different
 * handler/context are disallowed.
 */
using IrqTable = KeyedSharedIrqTable<uint32_t, 7U>;
using IrqFn = IrqTable::Handler;

inline constexpr uint32_t GPIOA_SLOT = 0U;
inline constexpr uint32_t GPIOB_SLOT = 1U;
inline constexpr uint32_t GPIOC_SLOT = 2U;
inline constexpr uint32_t COMP0_SLOT = 3U;
inline constexpr uint32_t COMP1_SLOT = 4U;
inline constexpr uint32_t COMP2_SLOT = 5U;
inline constexpr uint32_t TRNG_SLOT = 6U;

#if defined(GPIOA_BASE)
inline constexpr bool K_HAS_GPIOA = true;
#else
inline constexpr bool K_HAS_GPIOA = false;
#endif

#if defined(GPIOB_BASE)
inline constexpr bool K_HAS_GPIOB = true;
#else
inline constexpr bool K_HAS_GPIOB = false;
#endif

#if defined(GPIOC_BASE)
inline constexpr bool K_HAS_GPIOC = true;
#else
inline constexpr bool K_HAS_GPIOC = false;
#endif

#if defined(COMP0_BASE)
inline constexpr bool K_HAS_COMP0 = true;
#else
inline constexpr bool K_HAS_COMP0 = false;
#endif

#if defined(COMP1_BASE)
inline constexpr bool K_HAS_COMP1 = true;
#else
inline constexpr bool K_HAS_COMP1 = false;
#endif

#if defined(COMP2_BASE)
inline constexpr bool K_HAS_COMP2 = true;
#else
inline constexpr bool K_HAS_COMP2 = false;
#endif

#if defined(TRNG_BASE)
inline constexpr bool K_HAS_TRNG = true;
#else
inline constexpr bool K_HAS_TRNG = false;
#endif

constinit inline IrqTable group1_irq_table{};
constinit inline std::atomic<uint32_t> group1_irq_priority_initialized{0U};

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
inline void RegisterGPIOA(IrqFn fn, void* ctx = nullptr)
{
#if defined(GPIOA_BASE)
  group1_irq_table.RegisterAt(
      GPIOA_SLOT, static_cast<uint32_t>(DL_INTERRUPT_GROUP1_IIDX_GPIOA), fn, ctx);
  EnableGroup1IRQ();
#else
  (void)fn;
  (void)ctx;
#endif
}

// NOLINTNEXTLINE(readability-identifier-naming)
inline void RegisterGPIOB(IrqFn fn, void* ctx = nullptr)
{
#if defined(GPIOB_BASE)
  group1_irq_table.RegisterAt(
      GPIOB_SLOT, static_cast<uint32_t>(DL_INTERRUPT_GROUP1_IIDX_GPIOB), fn, ctx);
  EnableGroup1IRQ();
#else
  (void)fn;
  (void)ctx;
#endif
}

// NOLINTNEXTLINE(readability-identifier-naming)
inline void RegisterGPIOC(IrqFn fn, void* ctx = nullptr)
{
#if defined(GPIOC_BASE)
  group1_irq_table.RegisterAt(
      GPIOC_SLOT, static_cast<uint32_t>(DL_INTERRUPT_GROUP1_IIDX_GPIOC), fn, ctx);
  EnableGroup1IRQ();
#else
  (void)fn;
  (void)ctx;
#endif
}

// NOLINTNEXTLINE(readability-identifier-naming)
inline void RegisterCOMP0(IrqFn fn, void* ctx = nullptr)
{
#if defined(COMP0_BASE)
  group1_irq_table.RegisterAt(
      COMP0_SLOT, static_cast<uint32_t>(DL_INTERRUPT_GROUP1_IIDX_COMP0), fn, ctx);
  EnableGroup1IRQ();
#else
  (void)fn;
  (void)ctx;
#endif
}

// NOLINTNEXTLINE(readability-identifier-naming)
inline void RegisterCOMP1(IrqFn fn, void* ctx = nullptr)
{
#if defined(COMP1_BASE)
  group1_irq_table.RegisterAt(
      COMP1_SLOT, static_cast<uint32_t>(DL_INTERRUPT_GROUP1_IIDX_COMP1), fn, ctx);
  EnableGroup1IRQ();
#else
  (void)fn;
  (void)ctx;
#endif
}

// NOLINTNEXTLINE(readability-identifier-naming)
inline void RegisterCOMP2(IrqFn fn, void* ctx = nullptr)
{
#if defined(COMP2_BASE)
  group1_irq_table.RegisterAt(
      COMP2_SLOT, static_cast<uint32_t>(DL_INTERRUPT_GROUP1_IIDX_COMP2), fn, ctx);
  EnableGroup1IRQ();
#else
  (void)fn;
  (void)ctx;
#endif
}

// NOLINTNEXTLINE(readability-identifier-naming)
inline void RegisterTRNG(IrqFn fn, void* ctx = nullptr)
{
#if defined(TRNG_BASE)
  group1_irq_table.RegisterAt(
      TRNG_SLOT, static_cast<uint32_t>(DL_INTERRUPT_GROUP1_IIDX_TRNG), fn, ctx);
  EnableGroup1IRQ();
#else
  (void)fn;
  (void)ctx;
#endif
}
}  // namespace LibXR::MSPM0Group1Shared
