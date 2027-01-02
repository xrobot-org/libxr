#include "driver_async_condition.hpp"
#include "libxr_system.hpp"

// DriverAsyncCondition 的节拍源，见 libxr_system.hpp。
// Tick source of DriverAsyncCondition, see libxr_system.hpp.

static_assert(TX_TIMER_TICKS_PER_SECOND <= 1000U &&
                  1000U % TX_TIMER_TICKS_PER_SECOND == 0U,
              "DriverAsyncCondition needs a whole-millisecond tick period");

// NOLINTBEGIN(bugprone-reserved-identifier,readability-identifier-naming)
extern "C" void _tx_timer_interrupt(void);
extern "C" void __real__tx_timer_interrupt(void);

/// _tx_timer_interrupt 的链接时包装 / Link-time wrap of _tx_timer_interrupt
extern "C" void __wrap__tx_timer_interrupt(void)
{
  __real__tx_timer_interrupt();
  LibXR::DriverAsyncCondition::OnTick(1000U / TX_TIMER_TICKS_PER_SECOND);
}

/// 供 DriverAsyncCondition::HasTickSource 弱符号探测并核验 --wrap 链接已生效（不依赖
/// .init_array） Weak-probed by DriverAsyncCondition::HasTickSource to verify --wrap is
/// active in link
extern "C" bool libxr_wrapped_tick_source_present()
{
  void (*volatile fn)(void) = &_tx_timer_interrupt;
  return fn == &__wrap__tx_timer_interrupt;
}
// NOLINTEND(bugprone-reserved-identifier,readability-identifier-naming)
