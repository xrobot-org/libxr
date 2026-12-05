#include "stm32_uart_wrap.hpp"

#include "libxr_def.hpp"
#include "main.h"

#if defined(HAL_UART_MODULE_ENABLED)

// CubeMX 保持默认代码：生成的 *_it.c 中断函数继续直接调用 HAL_UART_IRQHandler()。
// 链接时包装 HAL_UART_IRQHandler（见 driver/st/CMakeLists.txt），而不再包装全局共享的
// HAL_DMA_IRQHandler。本文件只包含包装与生效检查，因此只要工程引用 HAL_UART_IRQHandler
// 就会被链接；未构造任何 STM32UART（或未纳入 STM32UART::map 的串口句柄）时，
// 弱符号 libxr_stm32_uart_irq_dispatch 为空或直接回退调用 __real_HAL_UART_IRQHandler()，
// 保持原有 ST HAL 行为不变。
// 链接时优化（LTO）：包装是链接器解析符号时做的替换。开了 LTO 之后，调用方和定义被编译器
// 分到同一个分区时，调用在到达链接器之前就已绑定到 ST 的函数（直接调用或内联），包装对它
// 不起作用；哪些调用受影响取决于分区，随工程和优化等级变化。所以定义 HAL_UART_IRQHandler
// 的 stm32*_hal_uart.c 与本包装文件都必须不参与 LTO（driver/st/CMakeLists.txt 通过
// xr_keep_sources_out_of_lto 加上 -fno-lto）。不用 CMake 的工程开 LTO
// 时须自行做到这一点。 CubeMX keeps its default code: generated interrupt handlers in
// *_it.c continue calling HAL_UART_IRQHandler(). The link wraps HAL_UART_IRQHandler (see
// driver/st/CMakeLists.txt) without wrapping the globally shared HAL_DMA_IRQHandler. This
// translation unit contains only the wrapper and wrap check, so it is linked whenever the
// project references HAL_UART_IRQHandler. When no STM32UART is constructed (or for
// handles not registered in STM32UART::map), the weak libxr_stm32_uart_irq_dispatch stays
// null or falls through to
// __real_HAL_UART_IRQHandler(), preserving unmodified ST HAL behavior.
// Link-time optimization (LTO): --wrap replaces references only when resolved by the
// linker. With LTO enabled, if the caller and definition fall into the same partition,
// calls bind to ST's function directly or get inlined before reaching the linker,
// bypassing the wrapper. Both stm32*_hal_uart.c and this wrapper file must stay out of
// LTO (driver/st/CMakeLists.txt adds -fno-lto via xr_keep_sources_out_of_lto). Non-CMake
// projects enabling LTO must do the same.

// NOLINTBEGIN(bugprone-reserved-identifier,readability-identifier-naming)
extern "C" void __real_HAL_UART_IRQHandler(UART_HandleTypeDef* huart);

extern "C" void libxr_stm32_uart_irq_dispatch(UART_HandleTypeDef* huart,
                                              void (*real_handler)(UART_HandleTypeDef*))
    __attribute__((weak));

extern "C" void __wrap_HAL_UART_IRQHandler(UART_HandleTypeDef* huart)
{
  if (libxr_stm32_uart_irq_dispatch != nullptr)
  {
    libxr_stm32_uart_irq_dispatch(huart, &__real_HAL_UART_IRQHandler);
    return;
  }
  __real_HAL_UART_IRQHandler(huart);
}
// NOLINTEND(bugprone-reserved-identifier,readability-identifier-naming)

void LibXR::STM32UARTRequireWrap()
{
  // 通过 volatile 指针读取，使比较针对链接后的地址。
  // Read through a volatile pointer so the comparison is made on the linked addresses.
  void (*volatile handler)(UART_HandleTypeDef*) = &HAL_UART_IRQHandler;
  REQUIRE(handler == &__wrap_HAL_UART_IRQHandler);
}

#endif
