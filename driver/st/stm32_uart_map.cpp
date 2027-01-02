#include "stm32_uart.hpp"

#ifdef HAL_UART_MODULE_ENABLED

stm32_uart_id_t stm32_uart_get_id(USART_TypeDef* addr)
{
  if (addr == nullptr)
  {  // NOLINT
    return stm32_uart_id_t::STM32_UART_ID_ERROR;
  }

#define LIBXR_UART_ID_CASE(NAME)          \
  if (addr == (NAME))                     \
  {                                       \
    return stm32_uart_id_t::STM32_##NAME; \
  }

#ifdef USART1
  LIBXR_UART_ID_CASE(USART1)
#endif
#ifdef USART2
  LIBXR_UART_ID_CASE(USART2)
#endif
#ifdef USART3
  LIBXR_UART_ID_CASE(USART3)
#endif
#ifdef USART4
  LIBXR_UART_ID_CASE(USART4)
#endif
#ifdef USART5
  LIBXR_UART_ID_CASE(USART5)
#endif
#ifdef USART6
  LIBXR_UART_ID_CASE(USART6)
#endif
#ifdef USART7
  LIBXR_UART_ID_CASE(USART7)
#endif
#ifdef USART8
  LIBXR_UART_ID_CASE(USART8)
#endif
#ifdef USART9
  LIBXR_UART_ID_CASE(USART9)
#endif
#ifdef USART10
  LIBXR_UART_ID_CASE(USART10)
#endif
#ifdef USART11
  LIBXR_UART_ID_CASE(USART11)
#endif
#ifdef USART12
  LIBXR_UART_ID_CASE(USART12)
#endif
#ifdef USART13
  LIBXR_UART_ID_CASE(USART13)
#endif
#ifdef UART1
  LIBXR_UART_ID_CASE(UART1)
#endif
#ifdef UART2
  LIBXR_UART_ID_CASE(UART2)
#endif
#ifdef UART3
  LIBXR_UART_ID_CASE(UART3)
#endif
#ifdef UART4
  LIBXR_UART_ID_CASE(UART4)
#endif
#ifdef UART5
  LIBXR_UART_ID_CASE(UART5)
#endif
#ifdef UART6
  LIBXR_UART_ID_CASE(UART6)
#endif
#ifdef UART7
  LIBXR_UART_ID_CASE(UART7)
#endif
#ifdef UART8
  LIBXR_UART_ID_CASE(UART8)
#endif
#ifdef UART9
  LIBXR_UART_ID_CASE(UART9)
#endif
#ifdef UART10
  LIBXR_UART_ID_CASE(UART10)
#endif
#ifdef UART11
  LIBXR_UART_ID_CASE(UART11)
#endif
#ifdef UART12
  LIBXR_UART_ID_CASE(UART12)
#endif
#ifdef UART13
  LIBXR_UART_ID_CASE(UART13)
#endif
#ifdef LPUART1
  LIBXR_UART_ID_CASE(LPUART1)
#endif
#ifdef LPUART2
  LIBXR_UART_ID_CASE(LPUART2)
#endif
#ifdef LPUART3
  LIBXR_UART_ID_CASE(LPUART3)
#endif

#undef LIBXR_UART_ID_CASE

  return stm32_uart_id_t::STM32_UART_ID_ERROR;
}

IRQn_Type stm32_uart_get_irq(USART_TypeDef* addr)
{
  if (addr == nullptr)
  {
    return NonMaskableInt_IRQn;
  }

#define LIBXR_UART_IRQ_CASE(INST, IRQ) \
  if (addr == (INST))                  \
  {                                    \
    return (IRQ);                      \
  }

#if defined(STM32C0)
#ifdef USART1
  LIBXR_UART_IRQ_CASE(USART1, USART1_IRQn)
#endif
#ifdef USART2
  LIBXR_UART_IRQ_CASE(USART2, USART2_IRQn)
#endif
#if defined(USART3) || defined(USART4)
#ifdef USART3
  LIBXR_UART_IRQ_CASE(USART3, USART3_4_IRQn)
#endif
#ifdef USART4
  LIBXR_UART_IRQ_CASE(USART4, USART3_4_IRQn)
#endif
#endif

#elif defined(STM32F0)
#ifdef USART1
  LIBXR_UART_IRQ_CASE(USART1, USART1_IRQn)
#endif
#ifdef USART2
  LIBXR_UART_IRQ_CASE(USART2, USART2_IRQn)
#endif
#if defined(STM32F030xC)
  if (addr == USART3 || addr == USART4 || addr == USART5 || addr == USART6)
  {
    return USART3_6_IRQn;
  }
#elif defined(STM32F091xC) || defined(STM32F098xx)
  if (addr == USART3 || addr == USART4 || addr == USART5 || addr == USART6 ||
      addr == USART7 || addr == USART8)
  {
    return USART3_8_IRQn;
  }
#elif defined(STM32F070xB) || defined(STM32F071xB) || defined(STM32F072xB) || \
    defined(STM32F078xx)
  if (addr == USART3 || addr == USART4)
  {
    return USART3_4_IRQn;
  }
#endif

#elif defined(STM32G0)
#ifdef USART1
  LIBXR_UART_IRQ_CASE(USART1, USART1_IRQn)
#endif
#if defined(STM32G0B1xx) || defined(STM32G0C1xx)
  if (addr == USART2 || addr == LPUART2)
  {
    return USART2_LPUART2_IRQn;
  }
  if (addr == USART3 || addr == USART4 || addr == USART5 || addr == USART6 ||
      addr == LPUART1)
  {
    return USART3_4_5_6_LPUART1_IRQn;
  }
#elif defined(STM32G0B0xx)
  LIBXR_UART_IRQ_CASE(USART2, USART2_IRQn)
  if (addr == USART3 || addr == USART4 || addr == USART5 || addr == USART6)
  {
    return USART3_4_5_6_IRQn;
  }
#elif defined(STM32G071xx) || defined(STM32G081xx)
  LIBXR_UART_IRQ_CASE(USART2, USART2_IRQn)
  if (addr == USART3 || addr == USART4 || addr == LPUART1)
  {
    return USART3_4_LPUART1_IRQn;
  }
#elif defined(STM32G070xx)
  LIBXR_UART_IRQ_CASE(USART2, USART2_IRQn)
  if (addr == USART3 || addr == USART4)
  {
    return USART3_4_IRQn;
  }
#else
#ifdef USART2
  LIBXR_UART_IRQ_CASE(USART2, USART2_IRQn)
#endif
#ifdef LPUART1
  LIBXR_UART_IRQ_CASE(LPUART1, LPUART1_IRQn)
#endif
#endif

#elif defined(STM32L0)
#ifdef USART1
  LIBXR_UART_IRQ_CASE(USART1, USART1_IRQn)
#endif
#ifdef USART2
  LIBXR_UART_IRQ_CASE(USART2, USART2_IRQn)
#endif
#if defined(USART4) || defined(USART5)
#ifdef USART4
  LIBXR_UART_IRQ_CASE(USART4, USART4_5_IRQn)
#endif
#ifdef USART5
  LIBXR_UART_IRQ_CASE(USART5, USART4_5_IRQn)
#endif
#endif
#ifdef LPUART1
  if (addr == LPUART1)
  {
#if defined(STM32L021xx) || defined(STM32L041xx) || defined(STM32L081xx)
    return AES_LPUART1_IRQn;
#elif defined(STM32L052xx) || defined(STM32L053xx) || defined(STM32L072xx) || \
    defined(STM32L073xx)
    return RNG_LPUART1_IRQn;
#elif defined(STM32L062xx) || defined(STM32L063xx) || defined(STM32L082xx) || \
    defined(STM32L083xx)
    return AES_RNG_LPUART1_IRQn;
#else
    return LPUART1_IRQn;
#endif
  }
#endif

#elif defined(STM32U0)
#ifdef USART1
  LIBXR_UART_IRQ_CASE(USART1, USART1_IRQn)
#endif
  if (addr == USART2 || addr == LPUART2)
  {
    return USART2_LPUART2_IRQn;
  }
  if (addr == USART3 || addr == LPUART1)
  {
    return USART3_LPUART1_IRQn;
  }
#if defined(STM32U031xx)
  LIBXR_UART_IRQ_CASE(USART4, USART4_IRQn)
#else
  if (addr == USART4 || addr == LPUART3)
  {
    return USART4_LPUART3_IRQn;
  }
#endif

#else
#ifdef USART1
  LIBXR_UART_IRQ_CASE(USART1, USART1_IRQn)
#endif
#ifdef USART2
  LIBXR_UART_IRQ_CASE(USART2, USART2_IRQn)
#endif
#ifdef USART3
  LIBXR_UART_IRQ_CASE(USART3, USART3_IRQn)
#endif
#ifdef USART4
  LIBXR_UART_IRQ_CASE(USART4, USART4_IRQn)
#endif
#ifdef USART5
  LIBXR_UART_IRQ_CASE(USART5, USART5_IRQn)
#endif
#ifdef USART6
  LIBXR_UART_IRQ_CASE(USART6, USART6_IRQn)
#endif
#ifdef USART7
  LIBXR_UART_IRQ_CASE(USART7, USART7_IRQn)
#endif
#ifdef USART8
  LIBXR_UART_IRQ_CASE(USART8, USART8_IRQn)
#endif
#ifdef USART9
  LIBXR_UART_IRQ_CASE(USART9, USART9_IRQn)
#endif
#ifdef USART10
  LIBXR_UART_IRQ_CASE(USART10, USART10_IRQn)
#endif
#ifdef USART11
  LIBXR_UART_IRQ_CASE(USART11, USART11_IRQn)
#endif
#ifdef USART12
  LIBXR_UART_IRQ_CASE(USART12, USART12_IRQn)
#endif
#ifdef USART13
  LIBXR_UART_IRQ_CASE(USART13, USART13_IRQn)
#endif
#ifdef UART1
  LIBXR_UART_IRQ_CASE(UART1, UART1_IRQn)
#endif
#ifdef UART2
  LIBXR_UART_IRQ_CASE(UART2, UART2_IRQn)
#endif
#ifdef UART3
  LIBXR_UART_IRQ_CASE(UART3, UART3_IRQn)
#endif
#ifdef UART4
  LIBXR_UART_IRQ_CASE(UART4, UART4_IRQn)
#endif
#ifdef UART5
  LIBXR_UART_IRQ_CASE(UART5, UART5_IRQn)
#endif
#ifdef UART6
  LIBXR_UART_IRQ_CASE(UART6, UART6_IRQn)
#endif
#ifdef UART7
  LIBXR_UART_IRQ_CASE(UART7, UART7_IRQn)
#endif
#ifdef UART8
  LIBXR_UART_IRQ_CASE(UART8, UART8_IRQn)
#endif
#ifdef UART9
  LIBXR_UART_IRQ_CASE(UART9, UART9_IRQn)
#endif
#ifdef UART10
  LIBXR_UART_IRQ_CASE(UART10, UART10_IRQn)
#endif
#ifdef UART11
  LIBXR_UART_IRQ_CASE(UART11, UART11_IRQn)
#endif
#ifdef UART12
  LIBXR_UART_IRQ_CASE(UART12, UART12_IRQn)
#endif
#ifdef UART13
  LIBXR_UART_IRQ_CASE(UART13, UART13_IRQn)
#endif
#ifdef LPUART1
  LIBXR_UART_IRQ_CASE(LPUART1, LPUART1_IRQn)
#endif
#ifdef LPUART2
  LIBXR_UART_IRQ_CASE(LPUART2, LPUART2_IRQn)
#endif
#ifdef LPUART3
  LIBXR_UART_IRQ_CASE(LPUART3, LPUART3_IRQn)
#endif
#endif

#undef LIBXR_UART_IRQ_CASE

  return NonMaskableInt_IRQn;
}

#endif
