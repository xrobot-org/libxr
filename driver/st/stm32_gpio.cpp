#include "stm32_gpio.hpp"

#include <type_traits>

#ifdef HAL_GPIO_MODULE_ENABLED

using namespace LibXR;

#if XR_STM32_GPIO_PORT_EXTI
STM32GPIO* STM32GPIO::map[STM32GPIO::kPortCount][16] = {{nullptr}};

static inline std::size_t STM32_GPIO_PortToIndex(GPIO_TypeDef* port)
{
#ifdef GPIOA
  if (port == GPIOA)
  {
    return 0U;
  }
#endif
#ifdef GPIOB
  if (port == GPIOB)
  {
    return 1U;
  }
#endif
#ifdef GPIOC
  if (port == GPIOC)
  {
    return 2U;
  }
#endif
#ifdef GPIOD
  if (port == GPIOD)
  {
    return 3U;
  }
#endif
  static_cast<void>(port);
  return STM32GPIO::kPortCount;
}
#else
STM32GPIO* STM32GPIO::map[16] = {nullptr};
#endif

// NOLINTNEXTLINE
static inline uint8_t STM32_GPIO_PinToLine(uint16_t pin)
{
  ASSERT(pin != 0 && (pin & (pin - 1)) == 0);
  const uint8_t LINE = static_cast<uint8_t>(__builtin_ctz(static_cast<unsigned>(pin)));
  return LINE;
}

STM32GPIO::STM32GPIO(GPIO_TypeDef* port, uint16_t pin, IRQn_Type irq)
    : port_(port), pin_(pin), irq_(irq)
{
  if (irq_ != NonMaskableInt_IRQn)
  {
#if XR_STM32_GPIO_PORT_EXTI
    const std::size_t PORT_IDX = STM32_GPIO_PortToIndex(port);
    ASSERT(PORT_IDX < kPortCount);
    map[PORT_IDX][STM32_GPIO_PinToLine(pin)] = this;
#else
    map[STM32_GPIO_PinToLine(pin)] = this;
#endif
  }
}

ErrorCode STM32GPIO::EnableInterrupt()
{
  ASSERT(irq_ != NonMaskableInt_IRQn);
  HAL_NVIC_EnableIRQ(irq_);
  return ErrorCode::OK;
}

ErrorCode STM32GPIO::DisableInterrupt()
{
  ASSERT(irq_ != NonMaskableInt_IRQn);
  HAL_NVIC_DisableIRQ(irq_);
  return ErrorCode::OK;
}

#if XR_STM32_GPIO_PORT_EXTI
static void STM32_GPIO_EXTI_Dispatch(GPIO_TypeDef* port, uint16_t pin)
{
  const std::size_t PORT_IDX = STM32_GPIO_PortToIndex(port);
  if (PORT_IDX >= STM32GPIO::kPortCount)
  {
    return;
  }

  uint16_t remaining = pin;
  while (remaining != 0U)
  {
    const uint8_t LINE =
        static_cast<uint8_t>(__builtin_ctz(static_cast<unsigned>(remaining)));
    if (auto* gpio = STM32GPIO::map[PORT_IDX][LINE])
    {
      gpio->callback_.Run(true);
    }
    remaining = static_cast<uint16_t>(remaining & (remaining - 1U));
  }
}

extern "C" void HAL_GPIO_EXTI_Callback(GPIO_TypeDef* GPIOx, uint16_t GPIO_Pin)
{
  STM32_GPIO_EXTI_Dispatch(GPIOx, GPIO_Pin);
}

static_assert(
    std::is_same_v<decltype(&HAL_GPIO_EXTI_Callback), void (*)(GPIO_TypeDef*, uint16_t)>,
    "Unexpected HAL_GPIO_EXTI_Callback signature for port_gpio EXTI.");
#else
static void STM32_GPIO_EXTI_Dispatch(uint16_t pin)
{
  const uint8_t LINE = STM32_GPIO_PinToLine(pin);
  if (auto* gpio = STM32GPIO::map[LINE])
  {
    gpio->callback_.Run(true);
  }
}

extern "C" void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  STM32_GPIO_EXTI_Dispatch(GPIO_Pin);
}

static_assert(std::is_same_v<decltype(&HAL_GPIO_EXTI_Callback), void (*)(uint16_t)>,
              "Unexpected HAL_GPIO_EXTI_Callback signature for classic EXTI.");

extern "C" void HAL_GPIO_EXTI_Rising_Callback(uint16_t GPIO_Pin)
{
  STM32_GPIO_EXTI_Dispatch(GPIO_Pin);
}

extern "C" void HAL_GPIO_EXTI_Falling_Callback(uint16_t GPIO_Pin)
{
  STM32_GPIO_EXTI_Dispatch(GPIO_Pin);
}
#endif

#endif
