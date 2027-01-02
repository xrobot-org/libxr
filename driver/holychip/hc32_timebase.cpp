#include "hc32_timebase.hpp"

#include "hc32f4xx_tim.h"

namespace
{
constexpr uint32_t COUNTER_HZ = 1000000U;
constexpr uint32_t COUNTS_PER_MS = 1000U;

TIM_TypeDef* timebase_timer = nullptr;
volatile uint32_t timebase_ms = 0U;

struct TimerBinding
{
  TIM_TypeDef* timer;
  IRQn_Type irqn;
  uint32_t clock_enable;
  bool apb2;
};

const TimerBinding TIMER_BINDINGS[] = {
    {TIM2, TIM2_IRQn, RCC_APB1Periph_TIM2, false},
    {TIM3, TIM3_IRQn, RCC_APB1Periph_TIM3, false},
    {TIM4, TIM4_IRQn, RCC_APB1Periph_TIM4, false},
    {TIM5, TIM5_IRQn, RCC_APB1Periph_TIM5, false},
    {TIM6, TIM6_IRQn, RCC_APB1Periph_TIM6, false},
    {TIM7, TIM7_IRQn, RCC_APB1Periph_TIM7, false},
    {TIM9, TIM9_IRQn, RCC_APB2Periph_TIM9, true},
};

const TimerBinding* FindBinding(TIM_TypeDef* timer)
{
  for (const auto& binding : TIMER_BINDINGS)
  {
    if (binding.timer == timer)
    {
      return &binding;
    }
  }
  return nullptr;
}

struct TimebaseSnapshot
{
  uint32_t milliseconds;
  uint32_t microseconds;
};

// 屏蔽中断期间读取；若更新事件尚未处理，补上这一毫秒。
// Read with IRQs masked and account for an update event that is still pending.
TimebaseSnapshot ReadSnapshot()
{
  LibXR::HC32PrimaskGuard guard;
  TimebaseSnapshot snapshot{timebase_ms, 0U};
  uint32_t pending_before = 0U;
  uint32_t pending_after = 0U;
  do
  {
    pending_before = timebase_timer->SR & TIM_FLAG_Update;
    snapshot.microseconds = timebase_timer->CNT;
    pending_after = timebase_timer->SR & TIM_FLAG_Update;
  } while (pending_before != pending_after);

  if (pending_after != 0U)
  {
    ++snapshot.milliseconds;
  }
  return snapshot;
}
}  // namespace

namespace LibXR
{

HC32Timebase::HC32Timebase(TIM_TypeDef& timer)
{
  const TimerBinding* binding = FindBinding(&timer);
  REQUIRE(binding != nullptr);
  REQUIRE(timebase_timer == nullptr);

  if (binding->apb2)
  {
    RCC_APB2PeriphClockCmd(binding->clock_enable, ENABLE);
  }
  else
  {
    RCC_APB1PeriphClockCmd(binding->clock_enable, ENABLE);
  }

  const RCC_ClocksTypeDef clocks = HC32GetClocks();
  const uint32_t bus_clock =
      binding->apb2 ? clocks.PCLK2_Frequency : clocks.PCLK1_Frequency;
  // APB 分频不为 1 时，定时器时钟为 APB 时钟的两倍。
  // With an APB prescaler other than 1, the timer clock is twice the APB clock.
  const uint32_t timer_clock =
      bus_clock == clocks.HCLK_Frequency ? bus_clock : bus_clock * 2U;
  REQUIRE(timer_clock >= COUNTER_HZ && timer_clock % COUNTER_HZ == 0U);

  timer.CR1 = 0U;
  timer.DIER = 0U;
  timer.PSC = timer_clock / COUNTER_HZ - 1U;
  timer.ARR = COUNTS_PER_MS - 1U;
  timer.EGR = TIM_EGR_UG;
  timer.SR = 0U;
  timer.CNT = 0U;

  timebase_timer = &timer;
  timebase_ms = 0U;
  ConfigureWrapRange(static_cast<uint64_t>(UINT32_MAX) * 1000ULL + 999ULL, UINT32_MAX);

  NVIC_SetPriority(binding->irqn, 0U);
  NVIC_ClearPendingIRQ(binding->irqn);
  timer.DIER = TIM_IT_Update;
  NVIC_EnableIRQ(binding->irqn);
  timer.CR1 = TIM_CR1_CEN;
  SetReady();
}

void HC32Timebase::OnInterrupt()
{
  if (timebase_timer != nullptr && (timebase_timer->SR & TIM_FLAG_Update) != 0U)
  {
    timebase_timer->SR = ~static_cast<uint32_t>(TIM_FLAG_Update);
    timebase_ms = timebase_ms + 1U;
  }
}

MicrosecondTimestamp Timebase::GetMicroseconds()
{
  const TimebaseSnapshot snapshot = ReadSnapshot();
  return MicrosecondTimestamp(static_cast<uint64_t>(snapshot.milliseconds) * 1000ULL +
                              snapshot.microseconds);
}

MillisecondTimestamp Timebase::GetMilliseconds() { return ReadSnapshot().milliseconds; }

}  // namespace LibXR

extern "C" void TIM2_IRQHandler(void) { LibXR::HC32Timebase::OnInterrupt(); }
extern "C" void TIM3_IRQHandler(void) { LibXR::HC32Timebase::OnInterrupt(); }
extern "C" void TIM4_IRQHandler(void) { LibXR::HC32Timebase::OnInterrupt(); }
extern "C" void TIM5_IRQHandler(void) { LibXR::HC32Timebase::OnInterrupt(); }
extern "C" void TIM6_IRQHandler(void) { LibXR::HC32Timebase::OnInterrupt(); }
extern "C" void TIM7_IRQHandler(void) { LibXR::HC32Timebase::OnInterrupt(); }
extern "C" void TIM9_IRQHandler(void) { LibXR::HC32Timebase::OnInterrupt(); }
