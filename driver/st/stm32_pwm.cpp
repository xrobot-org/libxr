#include "stm32_pwm.hpp"

#ifdef HAL_TIM_MODULE_ENABLED

using namespace LibXR;

namespace
{
bool Is32BitTimer(TIM_TypeDef* instance)
{
  UNUSED(instance);
#ifdef IS_TIM_32B_COUNTER_INSTANCE
  return IS_TIM_32B_COUNTER_INSTANCE(instance) != 0U;
#else
  return false;
#endif
}
}  // namespace

#if defined(STM32H5)
namespace
{
uint32_t GetH5TimerClock(uint32_t peripheral_clock, uint32_t apb_prescaler)
{
  const bool timpre = (RCC->CFGR1 & RCC_CFGR1_TIMPRE) != 0U;
  // APB 编码 0..3 为不分频，4 为二分频，5 为四分频。
  // APB encodings 0..3 mean divide by one, 4 by two, and 5 by four.
  if (apb_prescaler <= (timpre ? 5U : 4U))
  {
    return HAL_RCC_GetHCLKFreq();
  }
  return peripheral_clock * (timpre ? 4U : 2U);
}
}  // namespace
#endif

#if defined(STM32H7)
namespace
{
uint32_t GetH7TimerClock(uint32_t peripheral_clock)
{
  const uint32_t hclk = HAL_RCC_GetHCLKFreq();
  const uint32_t multiplier = (RCC->CFGR & RCC_CFGR_TIMPRE) != 0U ? 4U : 2U;
  // APB 分频为 1/2/4/8/16；TIMPRE 倍频后的时钟不超过 HCLK。
  // APB divisors are 1/2/4/8/16; the TIMPRE multiplier is capped at HCLK.
  // 使用 HAL 解析 PCLK，兼容 D2CFGR 和 CDCFGR 的 H7 型号。
  // Let HAL resolve PCLK for both D2CFGR and CDCFGR H7 variants.
  const uint32_t timer_clock = peripheral_clock * multiplier;
  return timer_clock < hclk ? timer_clock : hclk;
}
}  // namespace
#endif

STM32PWM::STM32PWM(TIM_HandleTypeDef* htim, uint32_t channel, bool complementary)
    : htim_(htim), channel_(channel), complementary_(complementary)
{
}

ErrorCode STM32PWM::SetDutyCycle(float value)
{
  if (!(value > 0.0f))
  {
    value = 0.0f;
  }
  else if (value > 1.0f)
  {
    value = 1.0f;
  }

  // 16 位定时器 ARR=65535 时 Period+1=65536 会截断回 0，需钳位到最大 CCR。
  // When a 16-bit timer has ARR=65535, Period+1=65536 would wrap to 0 in CCR; clamp to
  // max CCR.
  const uint64_t max_ccr = Is32BitTimer(htim_->Instance) ? 0xFFFFFFFFULL : 0xFFFFULL;
  const uint64_t period_plus_one = static_cast<uint64_t>(htim_->Init.Period) + 1ULL;
  uint64_t raw_pulse =
      (value >= 1.0f)
          ? period_plus_one
          : static_cast<uint64_t>(static_cast<float>(period_plus_one) * value);
  if (raw_pulse > max_ccr)
  {
    raw_pulse = max_ccr;
  }
  const uint32_t pulse = static_cast<uint32_t>(raw_pulse);

  // 按通道直接写比较寄存器，映射与 __HAL_TIM_SET_COMPARE 相同（未列出的通道值写最后一个
  // 寄存器）。HAL 宏用条件表达式取用 volatile 赋值的结果，C++20 下会产生弃用警告。
  // Write the compare register of the channel directly, with the same mapping as
  // __HAL_TIM_SET_COMPARE (an unlisted channel value writes the last register). The HAL
  // macro uses the result of a volatile assignment in a conditional expression, which is
  // deprecated in C++20.
  switch (channel_)
  {
    case TIM_CHANNEL_1:
      htim_->Instance->CCR1 = pulse;
      break;
    case TIM_CHANNEL_2:
      htim_->Instance->CCR2 = pulse;
      break;
    case TIM_CHANNEL_3:
      htim_->Instance->CCR3 = pulse;
      break;
#if defined(TIM_CHANNEL_5) && defined(TIM_CHANNEL_6)
    case TIM_CHANNEL_4:
      htim_->Instance->CCR4 = pulse;
      break;
    case TIM_CHANNEL_5:
      htim_->Instance->CCR5 = pulse;
      break;
    default:
      htim_->Instance->CCR6 = pulse;
      break;
#else
    default:
      htim_->Instance->CCR4 = pulse;
      break;
#endif
  }

  return ErrorCode::OK;
}

ErrorCode STM32PWM::SetConfig(Configuration config)
{
  if (config.frequency == 0)
  {
    return ErrorCode::ARG_ERR;
  }

  uint32_t clock_freq = 0;  // NOLINT

#if defined(STM32F0) || defined(STM32G0)
  // STM32F0 与 STM32G0 单一 APB1 定时器时钟在 PPRE != 1 时为 2 * PCLK1；
  // STM32G0B1 等器件上 TIM1/TIM15 还可通过 RCC->CCIPR 选择 PLLQ。
  // STM32F0/G0 APB1 timers run at 2 * PCLK1 when PPRE != 1; G0 TIM1/TIM15 may also
  // select PLLQ via RCC->CCIPR.
#if defined(STM32G0) && defined(RCC_CCIPR_TIM1SEL)
  if (htim_->Instance == TIM1 && __HAL_RCC_GET_TIM1_SOURCE() == RCC_TIM1CLKSOURCE_PLL)
  {
    clock_freq = HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_TIM1);
  }
  else
#endif
#if defined(STM32G0) && defined(RCC_CCIPR_TIM15SEL)
      if (htim_->Instance == TIM15 &&
          __HAL_RCC_GET_TIM15_SOURCE() == RCC_TIM15CLKSOURCE_PLL)
  {
    clock_freq = HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_TIM15);
  }
  else
#endif
  {
    clock_freq = HAL_RCC_GetPCLK1Freq();
    if ((RCC->CFGR & RCC_CFGR_PPRE_2) != 0U)
    {
      clock_freq *= 2U;
    }
  }
#else
  if (
#if defined(TIM1)
      htim_->Instance == TIM1 ||
#endif
#if defined(TIM8)
      htim_->Instance == TIM8 ||
#endif
#if defined(TIM9)
      htim_->Instance == TIM9 ||
#endif
#if defined(TIM10)
      htim_->Instance == TIM10 ||
#endif
#if defined(TIM11)
      htim_->Instance == TIM11 ||
#endif
#if defined(TIM15)
      htim_->Instance == TIM15 ||
#endif
#if defined(TIM16)
      htim_->Instance == TIM16 ||
#endif
#if defined(TIM17)
      htim_->Instance == TIM17 ||
#endif
#if defined(TIM20)
      htim_->Instance == TIM20 ||
#endif
      false)
  {
    clock_freq = HAL_RCC_GetPCLK2Freq();
#if defined(STM32H5)
    clock_freq = GetH5TimerClock(clock_freq,
                                 (RCC->CFGR2 & RCC_CFGR2_PPRE2) >> RCC_CFGR2_PPRE2_Pos);
#elif defined(STM32H7)
    clock_freq = GetH7TimerClock(clock_freq);
#elif defined(RCC_CFGR_PPRE2)
    if ((RCC->CFGR & RCC_CFGR_PPRE2) != RCC_CFGR_PPRE2_DIV1)
    {
      clock_freq *= 2;
    }
#endif
  }
  else if (
#if defined(TIM2)
      htim_->Instance == TIM2 ||
#endif
#if defined(TIM3)
      htim_->Instance == TIM3 ||
#endif
#if defined(TIM4)
      htim_->Instance == TIM4 ||
#endif
#if defined(TIM5)
      htim_->Instance == TIM5 ||
#endif
#if defined(TIM6)
      htim_->Instance == TIM6 ||
#endif
#if defined(TIM7)
      htim_->Instance == TIM7 ||
#endif
#if defined(TIM12)
      htim_->Instance == TIM12 ||
#endif
#if defined(TIM13)
      htim_->Instance == TIM13 ||
#endif
#if defined(TIM14)
      htim_->Instance == TIM14 ||
#endif
      false)
  {
    clock_freq = HAL_RCC_GetPCLK1Freq();
#if defined(STM32H5)
    clock_freq = GetH5TimerClock(clock_freq,
                                 (RCC->CFGR2 & RCC_CFGR2_PPRE1) >> RCC_CFGR2_PPRE1_Pos);
#elif defined(STM32H7)
    clock_freq = GetH7TimerClock(clock_freq);
#elif defined(RCC_CFGR_PPRE1)
    if ((RCC->CFGR & RCC_CFGR_PPRE1) != RCC_CFGR_PPRE1_DIV1)
    {
      clock_freq *= 2;
    }
#endif
  }
  else
  {
    return ErrorCode::NOT_SUPPORT;
  }
#endif

  if (clock_freq == 0)
  {
    return ErrorCode::INIT_ERR;
  }

  // 16 位定时器将周期上限设为 0xFFFF（ARR<=65534），保证 100% 占空比所需 CCR=ARR+1
  // 不溢出； 32 位定时器允许周期上限为 0x10000（ARR<=65535）。 Cap 16-bit timer period to
  // 0xFFFF (ARR<=65534) so CCR=ARR+1 for 100% duty fits in 16 bits; allow 0x10000 on
  // 32-bit counters.
  const uint32_t max_period = Is32BitTimer(htim_->Instance) ? 0x10000U : 0xFFFFU;

  bool found = false;

  uint32_t prescaler = 1;
  uint32_t period = 0;

  for (prescaler = 1; prescaler <= 0xFFFF; ++prescaler)
  {
    const uint64_t denom = static_cast<uint64_t>(prescaler) * config.frequency;
    const uint64_t temp_period = static_cast<uint64_t>(clock_freq) / denom;
    if (temp_period <= max_period)
    {
      period = static_cast<uint32_t>(temp_period);
      found = true;
      break;
    }
  }

  if (!found || period < 2U)
  {
    return ErrorCode::INIT_ERR;
  }

  htim_->Init.Prescaler = prescaler - 1;
  htim_->Init.Period = period - 1;

  if (HAL_TIM_PWM_Init(htim_) != HAL_OK)
  {
    return ErrorCode::INIT_ERR;
  }
  return ErrorCode::OK;
}

ErrorCode STM32PWM::Enable()
{
  if (!complementary_)
  {
    if (HAL_TIM_PWM_Start(htim_, channel_) != HAL_OK)
    {
      return ErrorCode::FAILED;
    }
  }
  else
  {
    if (HAL_TIMEx_PWMN_Start(htim_, channel_) != HAL_OK)
    {
      return ErrorCode::FAILED;
    }
  }
  return ErrorCode::OK;
}

ErrorCode STM32PWM::Disable()
{
  if (!complementary_)
  {
    if (HAL_TIM_PWM_Stop(htim_, channel_) != HAL_OK)
    {
      return ErrorCode::FAILED;
    }
  }
  else
  {
    if (HAL_TIMEx_PWMN_Stop(htim_, channel_) != HAL_OK)
    {
      return ErrorCode::FAILED;
    }
  }
  return ErrorCode::OK;
}

#endif
