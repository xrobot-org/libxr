#include "ch32_watchdog.hpp"

#include "timebase.hpp"

using namespace LibXR;

namespace
{
constexpr uint32_t LSI_READY_TIMEOUT_US = 20000U;
constexpr uint32_t IWDG_SYNC_TIMEOUT_US = 50000U;
constexpr uint32_t FALLBACK_MAX_SPINS = 500000U;

bool WaitWithTimeout(bool (*ready)(), uint32_t timeout_us)
{
  if (ready())
  {
    return true;
  }
  if (Timebase::IsReady())
  {
    const auto begin = Timebase::GetMicroseconds();
    while ((Timebase::GetMicroseconds() - begin).ToMicrosecond() < timeout_us)
    {
      if (ready())
      {
        return true;
      }
    }
    return ready();
  }
  for (uint32_t spins = 0U; spins < FALLBACK_MAX_SPINS; ++spins)
  {
    if (ready())
    {
      return true;
    }
  }
  return ready();
}

// IWDG 的计数时钟是 LSI，寄存器更新也在 LSI 时钟下完成；先确保它在运行。
// The IWDG counts on the LSI, and its register updates complete on that clock too; make
// sure it runs first.
bool StartLsi()
{
  RCC_LSICmd(ENABLE);
  return WaitWithTimeout([]() { return RCC_GetFlagStatus(RCC_FLAG_LSIRDY) != RESET; },
                         LSI_READY_TIMEOUT_US);
}
}  // namespace

CH32Watchdog::CH32Watchdog(uint32_t timeout_ms, uint32_t feed_ms, uint32_t lsi_hz)
    : lsi_hz_(lsi_hz)
{
  ASSERT(lsi_hz > 0);
  const ErrorCode config_result = SetConfig({timeout_ms, feed_ms});
  REQUIRE(config_result == ErrorCode::OK);
  if (config_result == ErrorCode::OK)
  {
    const ErrorCode start_result = Start();
    REQUIRE(start_result == ErrorCode::OK);
  }
}

ErrorCode CH32Watchdog::SetConfig(const Configuration& config)
{
  if (config.feed_ms == 0 || config.timeout_ms == 0 ||
      config.feed_ms >= config.timeout_ms)
  {
    return ErrorCode::ARG_ERR;
  }

  // 取能放下超时时间的最小分频（12 位重装载值），分辨率最高。超时时间向上取整：
  // 实际超时不短于要求的，喂狗周期也就不会超过它。
  // Take the smallest prescaler whose 12-bit reload holds the timeout, for the finest
  // resolution. The timeout rounds up: the real one is not shorter than requested, so
  // the feed interval cannot exceed it.
  bool found = false;
  uint8_t next_prescaler = 0U;
  uint16_t next_reload = 0U;
  for (uint8_t code = 0; code <= 6; ++code)
  {
    const uint64_t divisor = 1000U * static_cast<uint64_t>(4U << code);
    uint64_t reload =
        (static_cast<uint64_t>(config.timeout_ms) * lsi_hz_ + divisor - 1U) / divisor;
    if (reload > 1)
    {
      reload--;
    }
    if (reload <= 0xFFF)
    {
      next_prescaler = code;
      next_reload = static_cast<uint16_t>(reload);
      found = true;
      break;
    }
  }
  if (!found)
  {
    return ErrorCode::NOT_SUPPORT;
  }

  if (!StartLsi())
  {
    return ErrorCode::TIMEOUT;
  }
  // PSCR/RLDR 只能在上一次更新完成（PVU/RVU 为 0）后写。
  // PSCR/RLDR may be written only after the previous update has completed (PVU/RVU
  // clear).
  if (!WaitWithTimeout(
          []() { return IWDG_GetFlagStatus(IWDG_FLAG_PVU | IWDG_FLAG_RVU) == RESET; },
          IWDG_SYNC_TIMEOUT_US))
  {
    return ErrorCode::TIMEOUT;
  }
  IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);
  IWDG_SetPrescaler(next_prescaler);
  IWDG_SetReload(next_reload);
  IWDG_WriteAccessCmd(IWDG_WriteAccess_Disable);
  if (auto_feed_interval_ms == 0U || config.feed_ms < auto_feed_interval_ms)
  {
    auto_feed_interval_ms = config.feed_ms;
  }
  // 计数器还是旧配置留下的值，新超时要到下一次喂狗才生效；等更新完成后喂一次，让它
  // 立即生效，否则旧的剩余时间可能比新的喂狗周期短。
  // The counter still holds what the old configuration left, and the new timeout applies
  // from the next feed; feed once the update has completed so that it applies at once.
  // Otherwise the time left could be shorter than the new feed interval.
  if (!WaitWithTimeout(
          []() { return IWDG_GetFlagStatus(IWDG_FLAG_PVU | IWDG_FLAG_RVU) == RESET; },
          IWDG_SYNC_TIMEOUT_US))
  {
    return ErrorCode::TIMEOUT;
  }
  IWDG_ReloadCounter();
  timeout_ms_ = config.timeout_ms;
  auto_feed_interval_ms = config.feed_ms;
  return ErrorCode::OK;
}

ErrorCode CH32Watchdog::Feed()
{
  IWDG_ReloadCounter();
  return ErrorCode::OK;
}

ErrorCode CH32Watchdog::Start()
{
  if (!StartLsi())
  {
    return ErrorCode::TIMEOUT;
  }
  IWDG_ReloadCounter();
  IWDG_Enable();
  auto_feed_ = true;
  return ErrorCode::OK;
}

ErrorCode CH32Watchdog::Stop()
{
  // IWDG 启动后只有复位才能停下。 / Once started, the IWDG stops only on a reset.
  auto_feed_ = false;
  return ErrorCode::NOT_SUPPORT;
}
