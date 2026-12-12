/**
 * @file test_stm32_gpio_exti.cpp
 * @brief STM32GPIO EXTI 屏蔽与共享 IRQ 派发回归测试 /
 *        STM32GPIO EXTI masking and shared-IRQ dispatch regression tests.
 */

#include <cstdint>
#include <cstdio>
#include <cstdlib>

#include "stm32_gpio.hpp"

#define CHECK(expr)                                                                 \
  do                                                                                \
  {                                                                                 \
    if (!(expr))                                                                    \
    {                                                                               \
      std::fprintf(stderr, "%s:%d: check failed: %s\n", __FILE__, __LINE__, #expr); \
      std::abort();                                                                 \
    }                                                                               \
  } while (false)

GPIO_TypeDef g_mock_gpioa = {};
GPIO_TypeDef g_mock_gpiob = {};
GPIO_TypeDef g_mock_gpioc = {};
GPIO_TypeDef g_mock_gpiod = {};
uint32_t g_mock_primask = 0;

#if XR_STM32_GPIO_TEST_MODE == 1 || XR_STM32_GPIO_TEST_MODE == 2
EXTI_TypeDef g_mock_exti = {};
#endif

static int g_irq_enable_calls = 0;
static int g_irq_disable_calls = 0;
static IRQn_Type g_last_irq = NonMaskableInt_IRQn;

extern "C"
{
  void libxr_fatal_error(const char*, uint32_t, bool) { CHECK(false); }
  void libxr_fatal_error_and_print(const char*, uint32_t, bool) { CHECK(false); }
  void HAL_GPIO_Init(GPIO_TypeDef*, GPIO_InitTypeDef*) {}
  void HAL_NVIC_EnableIRQ(IRQn_Type IRQn)
  {
    ++g_irq_enable_calls;
    g_last_irq = IRQn;
  }
  void HAL_NVIC_DisableIRQ(IRQn_Type IRQn)
  {
    ++g_irq_disable_calls;
    g_last_irq = IRQn;
  }
}

namespace
{
void IncrementCounter(bool in_isr, int* counter)
{
  CHECK(in_isr);
  ++(*counter);
}
}  // namespace

int main()
{
#if XR_STM32_GPIO_TEST_MODE == 1
  static_assert(XR_STM32_GPIO_PORT_EXTI == 0);
  int acc_count = 0;
  int gyro_count = 0;
  LibXR::STM32GPIO acc(GPIOA, 1U << 10, EXTI15_10_IRQn);
  LibXR::STM32GPIO gyro(GPIOB, 1U << 11, EXTI15_10_IRQn);
  acc.RegisterCallback(LibXR::GPIO::Callback::Create(IncrementCounter, &acc_count));
  gyro.RegisterCallback(LibXR::GPIO::Callback::Create(IncrementCounter, &gyro_count));

  CHECK(acc.EnableInterrupt() == LibXR::ErrorCode::OK);
  CHECK(gyro.EnableInterrupt() == LibXR::ErrorCode::OK);
  CHECK((EXTI->IMR & ((1U << 10) | (1U << 11))) == ((1U << 10) | (1U << 11)));

  // 仅屏蔽 acc：不得关闭 EXTI15_10_IRQn，且模拟共享 IRQ 仍扫到 acc pending 时不回调。
  // Disable acc only: NVIC stays enabled, and shared IRQ callback for acc is suppressed.
  const int prev_disable = g_irq_disable_calls;
  CHECK(acc.DisableInterrupt() == LibXR::ErrorCode::OK);
  CHECK(g_irq_disable_calls == prev_disable);
  CHECK((EXTI->IMR & (1U << 10)) == 0U);
  CHECK((EXTI->IMR & (1U << 11)) != 0U);

  HAL_GPIO_EXTI_Callback(1U << 10);
  HAL_GPIO_EXTI_Callback(1U << 11);
  CHECK(acc_count == 0);
  CHECK(gyro_count == 1);

  CHECK(acc.EnableInterrupt() == LibXR::ErrorCode::OK);
  HAL_GPIO_EXTI_Callback(1U << 10);
  CHECK(acc_count == 1);
#elif XR_STM32_GPIO_TEST_MODE == 2
  // WL55 CPU2 (CORE_CM0PLUS): 必须操作 EXTI->C2IMR1，不得篡改 CPU1 EXTI->IMR1。
  // WL55 CPU2 (CORE_CM0PLUS): must mask/dispatch via EXTI->C2IMR1 without touching IMR1.
  EXTI->IMR1 = 0x1234U;
  EXTI->C2IMR1 = 0U;
  int pin0_count = 0;
  int pin1_count = 0;
  LibXR::STM32GPIO pin0(GPIOA, 1U << 0, EXTI0_IRQn);
  LibXR::STM32GPIO pin1(GPIOB, 1U << 1, EXTI15_10_IRQn);
  pin0.RegisterCallback(LibXR::GPIO::Callback::Create(IncrementCounter, &pin0_count));
  pin1.RegisterCallback(LibXR::GPIO::Callback::Create(IncrementCounter, &pin1_count));

  CHECK(pin0.EnableInterrupt() == LibXR::ErrorCode::OK);
  CHECK(pin1.EnableInterrupt() == LibXR::ErrorCode::OK);
  CHECK(EXTI->IMR1 == 0x1234U);
  CHECK((EXTI->C2IMR1 & 0x3U) == 0x3U);

  CHECK(pin0.DisableInterrupt() == LibXR::ErrorCode::OK);
  CHECK(EXTI->IMR1 == 0x1234U);
  CHECK((EXTI->C2IMR1 & 0x3U) == 0x2U);

  HAL_GPIO_EXTI_Callback(1U << 0);
  HAL_GPIO_EXTI_Callback(1U << 1);
  CHECK(pin0_count == 0 && pin1_count == 1);
#elif XR_STM32_GPIO_TEST_MODE == 3
  static_assert(XR_STM32_GPIO_PORT_EXTI == 1);
  int pa0_count = 0;
  int pa2_count = 0;
  int pb0_count = 0;
  LibXR::STM32GPIO pa0(GPIOA, 1U << 0, GPIOA_IRQn);
  LibXR::STM32GPIO pa2(GPIOA, 1U << 2, GPIOA_IRQn);
  LibXR::STM32GPIO pb0(GPIOB, 1U << 0, GPIOB_IRQn);
  pa0.RegisterCallback(LibXR::GPIO::Callback::Create(IncrementCounter, &pa0_count));
  pa2.RegisterCallback(LibXR::GPIO::Callback::Create(IncrementCounter, &pa2_count));
  pb0.RegisterCallback(LibXR::GPIO::Callback::Create(IncrementCounter, &pb0_count));

  CHECK(pa0.DisableInterrupt() == LibXR::ErrorCode::OK);
  CHECK(g_irq_disable_calls == 0);

  HAL_GPIO_EXTI_Callback(GPIOA, static_cast<uint16_t>((1U << 0) | (1U << 2)));
  CHECK(pa0_count == 0 && pa2_count == 1);

  CHECK(pa2.DisableInterrupt() == LibXR::ErrorCode::OK);
  CHECK(g_irq_disable_calls == 1);
  CHECK(g_last_irq == GPIOA_IRQn);

  HAL_GPIO_EXTI_Callback(GPIOB, 1U << 0);
  CHECK(pb0_count == 1);
#endif
  return 0;
}
