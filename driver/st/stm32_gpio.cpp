#include "stm32_gpio.hpp"

#ifdef HAL_GPIO_MODULE_ENABLED

#include <atomic>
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
#else
#if XR_STM32_GPIO_PORT_EXTI
static std::atomic<uint32_t> port_irq_enabled_mask[STM32GPIO::kPortCount] = {};
#else
static std::atomic<uint32_t> line_irq_enabled_mask{0U};
#endif

// 在 PRIMASK 之外用 seq_cst 栅栏收敛 NVIC 使能状态，既消除 HAL DSB/ISB 导致的
// >1us 关中断，又消除并发 Enable/Disable 交错覆盖 NVIC 状态的竞态。
// Converge NVIC enable state outside PRIMASK using seq_cst fences, keeping the
// PRIMASK section <1us while closing concurrent Enable/Disable NVIC races.
static void SyncNvicFromMask(std::atomic<uint32_t>& mask, IRQn_Type irq)
{
  for (;;)
  {
    if (mask.load(std::memory_order_seq_cst) != 0U)
    {
      HAL_NVIC_EnableIRQ(irq);
      std::atomic_thread_fence(std::memory_order_seq_cst);
      if (mask.load(std::memory_order_seq_cst) != 0U)
      {
        return;
      }
    }
    else
    {
      HAL_NVIC_DisableIRQ(irq);
      std::atomic_thread_fence(std::memory_order_seq_cst);
      if (mask.load(std::memory_order_seq_cst) == 0U)
      {
        return;
      }
    }
  }
}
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
#if !defined(EXTI) && !defined(EXTI_D1) && !defined(EXTI_D2)
    {
      STM32PrimaskGuard guard;
      port_irq_enabled_mask[PORT_IDX].fetch_or(static_cast<uint32_t>(pin),
                                               std::memory_order_acq_rel);
    }
#endif
#else
    map[STM32_GPIO_PinToLine(pin)] = this;
#if !defined(EXTI) && !defined(EXTI_D1) && !defined(EXTI_D2)
    {
      STM32PrimaskGuard guard;
      line_irq_enabled_mask.fetch_or(static_cast<uint32_t>(pin),
                                     std::memory_order_acq_rel);
    }
#endif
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
    GetExtiImr() |= PIN_MASK;
  }
  HAL_NVIC_EnableIRQ(irq_);
#elif XR_STM32_GPIO_PORT_EXTI
  const std::size_t PORT_IDX = STM32_GPIO_PortToIndex(port_);
  {
    STM32PrimaskGuard guard;
    irq_enabled_.store(1U, std::memory_order_release);
    if (PORT_IDX < kPortCount)
    {
      port_irq_enabled_mask[PORT_IDX].fetch_or(static_cast<uint32_t>(pin_),
                                               std::memory_order_acq_rel);
    }
  }
  if (PORT_IDX < kPortCount)
  {
    SyncNvicFromMask(port_irq_enabled_mask[PORT_IDX], irq_);
  }
#else
  {
    STM32PrimaskGuard guard;
    irq_enabled_.store(1U, std::memory_order_release);
    line_irq_enabled_mask.fetch_or(static_cast<uint32_t>(pin_),
                                   std::memory_order_acq_rel);
  }
  SyncNvicFromMask(line_irq_enabled_mask, irq_);
#endif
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
    GetExtiImr() &= ~PIN_MASK;
  }
#elif XR_STM32_GPIO_PORT_EXTI
  const std::size_t PORT_IDX = STM32_GPIO_PortToIndex(port_);
  bool should_sync = false;
  {
    // 仅在 <1us PRIMASK 区间内更新 32 位位掩码；NVIC 使能/关闭收敛移出临界区。
    // Update the 32-bit port mask inside <1us PRIMASK; converge NVIC outside.
    STM32PrimaskGuard guard;
    irq_enabled_.store(0U, std::memory_order_release);
    if (PORT_IDX < kPortCount)
    {
      const uint32_t NEXT = port_irq_enabled_mask[PORT_IDX].fetch_and(
                                ~static_cast<uint32_t>(pin_), std::memory_order_acq_rel) &
                            ~static_cast<uint32_t>(pin_);
      should_sync = (NEXT == 0U);
    }
  }
  if (should_sync)
  {
    SyncNvicFromMask(port_irq_enabled_mask[PORT_IDX], irq_);
  }
#else
  bool should_sync = false;
  {
    STM32PrimaskGuard guard;
    irq_enabled_.store(0U, std::memory_order_release);
    const uint32_t NEXT = line_irq_enabled_mask.fetch_and(~static_cast<uint32_t>(pin_),
                                                          std::memory_order_acq_rel) &
                          ~static_cast<uint32_t>(pin_);
    should_sync = (NEXT == 0U);
  }
  if (should_sync)
  {
    SyncNvicFromMask(line_irq_enabled_mask, irq_);
  }
#endif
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
#if defined(EXTI) || defined(EXTI_D1) || defined(EXTI_D2)
  remaining = static_cast<uint16_t>(remaining & GetExtiImr());
#endif
  while (remaining != 0U)
  {
    const uint8_t LINE =
        static_cast<uint8_t>(__builtin_ctz(static_cast<unsigned>(remaining)));
    if (auto* gpio = STM32GPIO::map[PORT_IDX][LINE])
    {
      if (gpio->IsIrqEnabled())
      {
        gpio->callback_.Run(true);
      }
    }
    remaining = static_cast<uint16_t>(remaining & (remaining - 1U));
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
    if (gpio->IsIrqEnabled())
    {
      gpio->callback_.Run(true);
    }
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
