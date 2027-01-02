#include "main.h"

#if defined(LIBXR_SYSTEM_none)

#include "driver_async_condition.hpp"
#include "stm32_timebase.hpp"

// 裸机时 DriverAsyncCondition 的节拍源，见 stm32_timebase.hpp。
// Bare-metal tick source of DriverAsyncCondition, see stm32_timebase.hpp.

// NOLINTBEGIN(bugprone-reserved-identifier,readability-identifier-naming)
extern "C" void __real_HAL_IncTick(void);

extern "C" void __wrap_HAL_IncTick(void)
{
  __real_HAL_IncTick();
  LibXR::DriverAsyncCondition::OnTick(static_cast<uint32_t>(HAL_GetTickFreq()));
}
// NOLINTEND(bugprone-reserved-identifier,readability-identifier-naming)

// 通过 volatile 函数指针比较最终链接地址 / Compare final linked address via volatile ptr.
extern "C" bool libxr_wrapped_tick_source_present()
{
  void (*volatile fn)(void) = &HAL_IncTick;
  return fn == &__wrap_HAL_IncTick;
}

#endif
