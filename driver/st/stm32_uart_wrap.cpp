#include "stm32_uart_wrap.hpp"

#include "libxr_def.hpp"
#include "main.h"

#if defined(HAL_UART_MODULE_ENABLED)

// Linker --wrap=HAL_UART_IRQHandler without wrapping HAL_DMA_IRQHandler.
// Both stm32*_hal_uart.c and this TU must stay out of LTO (-fno-lto) so direct calls
// cannot bypass the linker wrap.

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
  // Volatile pointer prevents constant-folding before link-time symbol resolution.
  void (*volatile handler)(UART_HandleTypeDef*) = &HAL_UART_IRQHandler;
  REQUIRE(handler == &__wrap_HAL_UART_IRQHandler);
}

#endif
