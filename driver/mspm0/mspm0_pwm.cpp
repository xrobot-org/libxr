#include "mspm0_pwm.hpp"

#include <atomic>
#include <cstdint>

using namespace LibXR;

namespace
{

constexpr uint32_t MAX_TIMER_LOAD = 65535;
constexpr uint32_t MAX_PRESCALER = 256;
constexpr uint32_t MAX_DIVIDE_RATIO = 8;
constexpr size_t MAX_CACHED_TIMERS = 16U;

enum class CacheRecordResult : uint8_t
{
  OK,
  CLOCK_MISMATCH,
  FULL,
  CLOCK_OVERFLOW,
};

struct TimerClockCacheEntry
{
  GPTIMER_Regs* timer = nullptr;
  uint32_t source_clock = 0U;
  uint16_t tolerance = 0U;
};

constinit TimerClockCacheEntry g_timer_clock_cache[MAX_CACHED_TIMERS];

class PrimaskGuard
{
 public:
  PrimaskGuard() : primask_(__get_PRIMASK())
  {
    __disable_irq();
    std::atomic_signal_fence(std::memory_order_acq_rel);
  }

  ~PrimaskGuard()
  {
    std::atomic_signal_fence(std::memory_order_acq_rel);
    __set_PRIMASK(primask_);
  }

  PrimaskGuard(const PrimaskGuard&) = delete;
  PrimaskGuard& operator=(const PrimaskGuard&) = delete;

 private:
  uint32_t primask_;
};

uint32_t LookupTimerSourceClockLocked(GPTIMER_Regs* timer)
{
  for (size_t i = 0U; i < MAX_CACHED_TIMERS; ++i)
  {
    if (g_timer_clock_cache[i].timer == timer)
    {
      return g_timer_clock_cache[i].source_clock;
    }
    if (g_timer_clock_cache[i].timer == nullptr)
    {
      break;
    }
  }
  return 0U;
}

CacheRecordResult RecordTimerSourceClockLocked(GPTIMER_Regs* timer, uint32_t source_clock,
                                               uint16_t tolerance)
{
  for (size_t i = 0U; i < MAX_CACHED_TIMERS; ++i)
  {
    if (g_timer_clock_cache[i].timer == timer)
    {
      const uint32_t cached = g_timer_clock_cache[i].source_clock;
      const uint32_t diff =
          (cached > source_clock) ? (cached - source_clock) : (source_clock - cached);
      const uint16_t allowed = (g_timer_clock_cache[i].tolerance > tolerance)
                                   ? g_timer_clock_cache[i].tolerance
                                   : tolerance;
      if (diff > allowed)
      {
        return CacheRecordResult::CLOCK_MISMATCH;
      }
      if (source_clock > cached && tolerance < g_timer_clock_cache[i].tolerance)
      {
        g_timer_clock_cache[i].source_clock = source_clock;
      }
      return CacheRecordResult::OK;
    }
    if (g_timer_clock_cache[i].timer == nullptr)
    {
      g_timer_clock_cache[i].timer = timer;
      g_timer_clock_cache[i].source_clock = source_clock;
      g_timer_clock_cache[i].tolerance = tolerance;
      return CacheRecordResult::OK;
    }
  }
  return CacheRecordResult::FULL;
}

}  // namespace

MSPM0PWM::MSPM0PWM(MSPM0PWM::Resources res)
    : timer_(res.timer), channel_(res.channel), clock_freq_(res.clock_freq)
{
  ASSERT(timer_ != nullptr);
  ASSERT(clock_freq_ > 0);
  CacheRecordResult record_result = CacheRecordResult::OK;
  {
    PrimaskGuard guard;
    record_result = RecordTimerSourceClockLocked(timer_, clock_freq_, 0U);
  }
  ASSERT(record_result == CacheRecordResult::OK);
}

ErrorCode MSPM0PWM::SetDutyCycle(float value)
{
  if (!(value == value))
  {
    return ErrorCode::ARG_ERR;
  }
  if (value < 0.0f)
  {
    value = 0.0f;
  }
  if (value > 1.0f)
  {
    value = 1.0f;
  }

  uint32_t period = DL_Timer_getLoadValue(timer_);
  uint32_t compare_value = 0;
  DL_TIMER_COUNT_MODE count_mode = DL_Timer_getCounterMode(timer_);

  switch (count_mode)
  {
    case DL_TIMER_COUNT_MODE_DOWN:
    case DL_TIMER_COUNT_MODE_UP_DOWN:
      compare_value = static_cast<uint32_t>(static_cast<float>(period) * (1.0f - value));
      break;

    case DL_TIMER_COUNT_MODE_UP:
      compare_value = static_cast<uint32_t>(static_cast<float>(period) * value);
      break;

    default:
      return ErrorCode::NOT_SUPPORT;
  }

  if (compare_value > period)
  {
    compare_value = period;
  }

  DL_Timer_setCaptureCompareValue(timer_, compare_value, channel_);

  return ErrorCode::OK;
}

uint32_t MSPM0PWM::SourceClockFromSysCfg(GPTIMER_Regs* timer, uint32_t timer_clock_hz)
{
  ASSERT(timer != nullptr);
  ASSERT(timer_clock_hz > 0U);

  uint32_t source_clock = 0U;
  CacheRecordResult record_result = CacheRecordResult::OK;
  {
    PrimaskGuard guard;
    source_clock = LookupTimerSourceClockLocked(timer);
    if (source_clock != 0U)
    {
      return source_clock;
    }

    DL_Timer_ClockConfig config;
    DL_Timer_getClockConfig(timer, &config);
    const uint32_t total_div = (static_cast<uint32_t>(config.divideRatio) + 1U) *
                               (static_cast<uint32_t>(config.prescale) + 1U);
    const uint64_t product = static_cast<uint64_t>(timer_clock_hz) * total_div;
    if (product == 0U || product > UINT32_MAX)
    {
      record_result = CacheRecordResult::CLOCK_OVERFLOW;
    }
    else
    {
      source_clock = static_cast<uint32_t>(product);
      record_result = RecordTimerSourceClockLocked(timer, source_clock,
                                                   static_cast<uint16_t>(total_div));
    }
  }
  ASSERT(record_result == CacheRecordResult::OK);
  return source_clock;
}

ErrorCode MSPM0PWM::SetConfig(Configuration config)
{
  const uint32_t SOURCE_CLOCK = clock_freq_;
  if (config.frequency > SOURCE_CLOCK || config.frequency == 0)
  {
    return ErrorCode::ARG_ERR;
  }

  const DL_TIMER_COUNT_MODE count_mode = DL_Timer_getCounterMode(timer_);
  const uint32_t mode_mul = (count_mode == DL_TIMER_COUNT_MODE_UP_DOWN) ? 2U : 1U;
  const uint64_t denom = static_cast<uint64_t>(config.frequency) * mode_mul;
  const uint32_t TOTAL_CYCLES_NEEDED = static_cast<uint32_t>(SOURCE_CLOCK / denom);
  uint32_t min_total_prescale =
      (count_mode == DL_TIMER_COUNT_MODE_UP_DOWN)
          ? ((TOTAL_CYCLES_NEEDED + MAX_TIMER_LOAD - 1U) / MAX_TIMER_LOAD)
          : ((TOTAL_CYCLES_NEEDED + MAX_TIMER_LOAD) >> 16);
  if (min_total_prescale == 0)
  {
    min_total_prescale = 1;
  }

  uint32_t best_div = (min_total_prescale + MAX_PRESCALER - 1) >> 8;
  if (best_div > MAX_DIVIDE_RATIO)
  {
    return ErrorCode::NOT_SUPPORT;  // Frequency too low
  }
  if (best_div == 0)
  {
    best_div = 1;
  }

  uint32_t best_prescaler = (min_total_prescale + best_div - 1) / best_div;
  if (best_prescaler == 0)
  {
    best_prescaler = 1;
  }

  uint32_t best_load = static_cast<uint32_t>(
      SOURCE_CLOCK / (static_cast<uint64_t>(best_div) * best_prescaler * denom));
  if (count_mode == DL_TIMER_COUNT_MODE_UP_DOWN)
  {
    if (best_load == 0 || best_load > MAX_TIMER_LOAD)
    {
      return ErrorCode::NOT_SUPPORT;
    }
  }
  else
  {
    if (best_load == 0)
    {
      return ErrorCode::NOT_SUPPORT;  // Frequency too high to represent
    }
    best_load -= 1;
  }

  DL_Timer_ClockConfig clock_config;
  DL_Timer_getClockConfig(timer_, &clock_config);

  clock_config.divideRatio = static_cast<DL_TIMER_CLOCK_DIVIDE>(best_div - 1);
  clock_config.prescale = static_cast<uint8_t>(best_prescaler - 1);

  DL_Timer_setClockConfig(timer_, &clock_config);
  DL_Timer_setLoadValue(timer_, best_load);

  return ErrorCode::OK;
}

ErrorCode MSPM0PWM::Enable()
{
  DL_Timer_startCounter(timer_);
  return ErrorCode::OK;
}

ErrorCode MSPM0PWM::Disable()
{
  DL_Timer_stopCounter(timer_);
  return ErrorCode::OK;
}
