#include "stm32_gpio.hpp"

#ifdef HAL_GPIO_MODULE_ENABLED

#include <type_traits>

#include "stm32_primask_guard.hpp"

using namespace LibXR;

#if defined(EXTI) || defined(EXTI_D1) || defined(EXTI_D2)
namespace
{

template <typename, typename = void>
struct HasExtiImr1 : std::false_type
{
};

template <typename T>
struct HasExtiImr1<T, std::void_t<decltype(std::declval<T*>()->IMR1)>> : std::true_type
{
};

template <typename, typename = void>
struct HasExtiC2Imr1 : std::false_type
{
};

template <typename T>
struct HasExtiC2Imr1<T, std::void_t<decltype(std::declval<T*>()->C2IMR1)>>
    : std::true_type
{
};

template <typename T>
static inline volatile uint32_t& SelectExtiImr(T* exti)
{
#if defined(CORE_CM0PLUS)
  if constexpr (HasExtiC2Imr1<T>::value)
  {
    return exti->C2IMR1;
  }
  else
#endif
      if constexpr (HasExtiImr1<T>::value)
  {
    return exti->IMR1;
  }
  else
  {
    return exti->IMR;
  }
}

static inline volatile uint32_t& GetExtiImr()
{
#if defined(DUAL_CORE) && defined(CORE_CM4) && defined(EXTI_D2)
  return EXTI_D2->IMR1;
#elif defined(EXTI_D1)
  return EXTI_D1->IMR1;
#else
  return SelectExtiImr(EXTI);
#endif
}

}  // namespace
#elif defined(SYSCFG)
namespace
{

template <typename, typename = void>
struct HasSyscfgIoIer : std::false_type
{
};

template <typename T>
struct HasSyscfgIoIer<T, std::void_t<decltype(std::declval<T*>()->IO_IER)>>
    : std::true_type
{
};

static inline uint32_t PortExtiPinMask(GPIO_TypeDef* port, uint16_t pin)
{
  const uint32_t PIN_MASK = static_cast<uint32_t>(pin);
#ifdef GPIOA
  if (port == GPIOA)
  {
    return PIN_MASK;
  }
#endif
#ifdef GPIOB
  if (port == GPIOB)
  {
    return PIN_MASK << 16U;
  }
#endif
  static_cast<void>(port);
  return 0U;
}

template <typename T>
static inline uint32_t ReadPortSyscfgIoIerMask(T* syscfg, GPIO_TypeDef* port)
{
  if constexpr (HasSyscfgIoIer<T>::value)
  {
    const uint32_t IO_IER = syscfg->IO_IER;
#ifdef GPIOA
    if (port == GPIOA)
    {
      return IO_IER & 0xFFFFU;
    }
#endif
#ifdef GPIOB
    if (port == GPIOB)
    {
      return IO_IER >> 16U;
    }
#endif
    static_cast<void>(port);
    return 0U;
  }
  else
  {
    static_cast<void>(syscfg);
    static_cast<void>(port);
    return 0xFFFFU;
  }
}

}  // namespace
#endif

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
#if defined(EXTI) || defined(EXTI_D1) || defined(EXTI_D2)
  const uint32_t PIN_MASK = static_cast<uint32_t>(pin_);
  {
    STM32PrimaskGuard guard;
    volatile uint32_t& imr = GetExtiImr();
    imr = imr | PIN_MASK;
  }
#elif defined(SYSCFG)
  if constexpr (HasSyscfgIoIer<std::remove_reference_t<decltype(*SYSCFG)>>::value)
  {
    const uint32_t IO_MASK = PortExtiPinMask(port_, pin_);
    STM32PrimaskGuard guard;
    volatile uint32_t& ier = SYSCFG->IO_IER;
    ier = ier | IO_MASK;
  }
#endif
  HAL_NVIC_EnableIRQ(irq_);
  return ErrorCode::OK;
}

ErrorCode STM32GPIO::DisableInterrupt()
{
  ASSERT(irq_ != NonMaskableInt_IRQn);
#if defined(EXTI) || defined(EXTI_D1) || defined(EXTI_D2)
  // 仅屏蔽当前引脚对应的 EXTI IMR 位，避免关闭共享 EXTI IRQ 影响同组其他引脚。
  // Mask only this pin's EXTI IMR bit so shared EXTI IRQs remain active for sibling pins.
  const uint32_t PIN_MASK = static_cast<uint32_t>(pin_);
  {
    STM32PrimaskGuard guard;
    volatile uint32_t& imr = GetExtiImr();
    imr = imr & ~PIN_MASK;
  }
#elif defined(SYSCFG)
  if constexpr (HasSyscfgIoIer<std::remove_reference_t<decltype(*SYSCFG)>>::value)
  {
    // STM32WB0/WL3 通过 SYSCFG->IO_IER 按引脚屏蔽，避免电平触发下产生中断风暴。
    // Mask per-pin via SYSCFG->IO_IER on STM32WB0/WL3 so shared NVIC stays safe.
    const uint32_t IO_MASK = PortExtiPinMask(port_, pin_);
    STM32PrimaskGuard guard;
    volatile uint32_t& ier = SYSCFG->IO_IER;
    ier = ier & ~IO_MASK;
  }
  else
  {
    HAL_NVIC_DisableIRQ(irq_);
  }
#else
  HAL_NVIC_DisableIRQ(irq_);
#endif
  return ErrorCode::OK;
}

void STM32GPIO::InitInterruptPin(GPIO_InitTypeDef* gpio_init)
{
  STM32PrimaskGuard guard;
#if defined(EXTI) || defined(EXTI_D1) || defined(EXTI_D2)
  const uint32_t PIN_MASK = static_cast<uint32_t>(pin_);
  volatile uint32_t& imr = GetExtiImr();
  const bool WAS_ENABLED = (imr & PIN_MASK) != 0U;
  HAL_GPIO_Init(port_, gpio_init);
  if (!WAS_ENABLED)
  {
    imr = imr & ~PIN_MASK;
  }
#elif defined(SYSCFG)
  if constexpr (HasSyscfgIoIer<std::remove_reference_t<decltype(*SYSCFG)>>::value)
  {
    const uint32_t IO_MASK = PortExtiPinMask(port_, pin_);
    volatile uint32_t& ier = SYSCFG->IO_IER;
    const bool WAS_ENABLED = (ier & IO_MASK) != 0U;
    HAL_GPIO_Init(port_, gpio_init);
    if (!WAS_ENABLED)
    {
      ier = ier & ~IO_MASK;
    }
  }
  else
  {
    HAL_GPIO_Init(port_, gpio_init);
  }
#else
  HAL_GPIO_Init(port_, gpio_init);
#endif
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
    remaining = static_cast<uint16_t>(remaining & (remaining - 1U));
#if defined(EXTI) || defined(EXTI_D1) || defined(EXTI_D2)
    const uint32_t LINE_MASK = 1UL << LINE;
    if ((GetExtiImr() & LINE_MASK) == 0U)
    {
      continue;
    }
#elif defined(SYSCFG)
    const uint16_t LINE_MASK = static_cast<uint16_t>(1U << LINE);
    if ((ReadPortSyscfgIoIerMask(SYSCFG, port) & LINE_MASK) == 0U)
    {
      continue;
    }
#endif
    if (auto* gpio = STM32GPIO::map[PORT_IDX][LINE])
    {
      gpio->callback_.Run(true);
    }
  }
}

static_assert(std::is_same_v<decltype(&::HAL_GPIO_EXTI_Callback),
                             void (*)(GPIO_TypeDef*, uint16_t)>,
              "Unexpected HAL_GPIO_EXTI_Callback signature for port_gpio EXTI.");

extern "C" void HAL_GPIO_EXTI_Callback(GPIO_TypeDef* GPIOx, uint16_t GPIO_Pin)
{
  STM32_GPIO_EXTI_Dispatch(GPIOx, GPIO_Pin);
}
#else
static void STM32_GPIO_EXTI_Dispatch(uint16_t pin)
{
#if defined(EXTI) || defined(EXTI_D1) || defined(EXTI_D2)
  // 共享 EXTI IRQ 逐引脚调用 HAL_GPIO_EXTI_IRQHandler 时，HAL 仅检查挂起位，
  // 因此派发前须复核 IMR，避免已屏蔽引脚的挂起标志触发回调。
  // Shared EXTI IRQ handlers invoke HAL_GPIO_EXTI_IRQHandler per pin and HAL only
  // checks pending flags; re-check IMR here so a masked pin never runs its callback.
  if ((GetExtiImr() & static_cast<uint32_t>(pin)) == 0U)
  {
    return;
  }
#endif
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
