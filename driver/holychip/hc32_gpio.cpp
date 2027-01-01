#include "hc32_gpio.hpp"

#include "hc32f4xx_gpio.h"
#include "hc32f4xx_syscfg.h"

namespace
{
constexpr uint32_t LINE_COUNT = 16U;
constexpr uint32_t PORT_STRIDE = 0x400U;

LibXR::HC32GPIO* line_owners[LINE_COUNT] = {};

IRQn_Type LineIrq(uint32_t line)
{
  if (line < 5U)
  {
    return static_cast<IRQn_Type>(EXTI0_IRQn + line);
  }
  return line < 10U ? EXTI9_5_IRQn : EXTI15_10_IRQn;
}

GPIOPuPd_TypeDef ToPull(LibXR::GPIO::Pull pull)
{
  switch (pull)
  {
    case LibXR::GPIO::Pull::UP:
      return GPIO_PuPd_UP;
    case LibXR::GPIO::Pull::DOWN:
      return GPIO_PuPd_DOWN;
    case LibXR::GPIO::Pull::NONE:
    default:
      return GPIO_PuPd_NOPULL;
  }
}

bool IsInterruptMode(LibXR::GPIO::Direction direction)
{
  return direction == LibXR::GPIO::Direction::FALL_INTERRUPT ||
         direction == LibXR::GPIO::Direction::RISING_INTERRUPT ||
         direction == LibXR::GPIO::Direction::FALL_RISING_INTERRUPT;
}
}  // namespace

namespace LibXR
{

HC32GPIO::HC32GPIO(GPIO_TypeDef& port, uint16_t pin, uint32_t irq_priority)
    : port_(port),
      pin_(pin),
      index_(static_cast<uint8_t>(__builtin_ctz(pin))),
      port_index_(static_cast<uint8_t>((reinterpret_cast<uintptr_t>(&port) - GPIOA_BASE) /
                                       PORT_STRIDE)),
      irq_priority_(irq_priority)
{
  REQUIRE(pin != 0U && (pin & (pin - 1U)) == 0U);
  REQUIRE(port_index_ < 4U);
  ASSERT(irq_priority >= 1U && irq_priority < (1U << __NVIC_PRIO_BITS));
  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA << port_index_, ENABLE);
}

bool HC32GPIO::Read() { return (port_.IDR & pin_) != 0U; }

void HC32GPIO::Write(bool value)
{
  if (value)
  {
    port_.BSRRL = pin_;
  }
  else
  {
    port_.BSRRH = pin_;
  }
}

ErrorCode HC32GPIO::EnableInterrupt()
{
  if (!interrupt_mode_)
  {
    return ErrorCode::STATE_ERR;
  }
  HC32PrimaskGuard guard;
  EXTI->PR = pin_;
  EXTI->IMR |= pin_;
  return ErrorCode::OK;
}

ErrorCode HC32GPIO::DisableInterrupt()
{
  if (!interrupt_mode_)
  {
    return ErrorCode::STATE_ERR;
  }
  HC32PrimaskGuard guard;
  EXTI->IMR &= ~static_cast<uint32_t>(pin_);
  EXTI->PR = pin_;
  return ErrorCode::OK;
}

ErrorCode HC32GPIO::SetConfig(Configuration config)
{
  const bool interrupt = IsInterruptMode(config.direction);
  if (interrupt && line_owners[index_] != nullptr && line_owners[index_] != this)
  {
    return ErrorCode::BUSY;
  }

  GPIO_InitTypeDef init{};
  GPIO_StructInit(&init);
  init.GPIO_Pin = pin_;
  init.GPIO_Speed = GPIO_High_Speed;
  init.GPIO_PuPd = ToPull(config.pull);
  init.GPIO_OType = GPIO_OType_PP;
  switch (config.direction)
  {
    case Direction::OUTPUT_PUSH_PULL:
      init.GPIO_Mode = GPIO_Mode_OUT;
      break;
    case Direction::OUTPUT_OPEN_DRAIN:
      init.GPIO_Mode = GPIO_Mode_OUT;
      init.GPIO_OType = GPIO_OType_OD;
      break;
    case Direction::INPUT:
    case Direction::FALL_INTERRUPT:
    case Direction::RISING_INTERRUPT:
    case Direction::FALL_RISING_INTERRUPT:
      init.GPIO_Mode = GPIO_Mode_IN;
      break;
    default:
      return ErrorCode::ARG_ERR;
  }

  ReleaseInterrupt();
  {
    HC32PrimaskGuard guard;
    GPIO_Init(&port_, &init);
  }
  return interrupt ? ConfigureInterrupt(config.direction) : ErrorCode::OK;
}

ErrorCode HC32GPIO::ConfigureInterrupt(Direction direction)
{
  RCC_APB2PeriphClockCmd(RCC_APB2Periph_SYSCFG, ENABLE);
  {
    HC32PrimaskGuard guard;
    line_owners[index_] = this;
    interrupt_mode_ = true;
    SYSCFG_EXTILineConfig(port_index_, index_);
    const uint32_t mask = pin_;
    EXTI->RTSR = direction != Direction::FALL_INTERRUPT ? (EXTI->RTSR | mask)
                                                        : (EXTI->RTSR & ~mask);
    EXTI->FTSR = direction != Direction::RISING_INTERRUPT ? (EXTI->FTSR | mask)
                                                          : (EXTI->FTSR & ~mask);
    EXTI->PR = mask;
    EXTI->IMR |= mask;
  }
  const IRQn_Type irqn = LineIrq(index_);
  NVIC_SetPriority(irqn, irq_priority_);
  NVIC_EnableIRQ(irqn);
  return ErrorCode::OK;
}

void HC32GPIO::ReleaseInterrupt()
{
  if (!interrupt_mode_)
  {
    return;
  }
  HC32PrimaskGuard guard;
  const uint32_t mask = pin_;
  EXTI->IMR &= ~mask;
  EXTI->RTSR &= ~mask;
  EXTI->FTSR &= ~mask;
  EXTI->PR = mask;
  line_owners[index_] = nullptr;
  interrupt_mode_ = false;
}

void HC32GPIO::OnInterrupt(uint32_t lines)
{
  uint32_t pending = EXTI->PR & EXTI->IMR & lines;
  EXTI->PR = pending;
  while (pending != 0U)
  {
    const uint32_t line = static_cast<uint32_t>(__builtin_ctz(pending));
    pending &= pending - 1U;
    HC32GPIO* owner = line_owners[line];
    if (owner != nullptr)
    {
      owner->callback_.Run(true);
    }
  }
}

}  // namespace LibXR

extern "C" void EXTI0_IRQHandler(void) { LibXR::HC32GPIO::OnInterrupt(1U << 0U); }
extern "C" void EXTI1_IRQHandler(void) { LibXR::HC32GPIO::OnInterrupt(1U << 1U); }
extern "C" void EXTI2_IRQHandler(void) { LibXR::HC32GPIO::OnInterrupt(1U << 2U); }
extern "C" void EXTI3_IRQHandler(void) { LibXR::HC32GPIO::OnInterrupt(1U << 3U); }
extern "C" void EXTI4_IRQHandler(void) { LibXR::HC32GPIO::OnInterrupt(1U << 4U); }
extern "C" void EXTI9_5_IRQHandler(void) { LibXR::HC32GPIO::OnInterrupt(0x03E0U); }
extern "C" void EXTI15_10_IRQHandler(void) { LibXR::HC32GPIO::OnInterrupt(0xFC00U); }
