#include "stm32_watchdog.hpp"

#include <atomic>

#if defined(HAL_IWDG_MODULE_ENABLED)

#include "stm32_primask_guard.hpp"

using namespace LibXR;

namespace
{
#if defined(IWDG_SR_WVU)
constexpr uint32_t IWDG_WV_UPDATE_FLAG = IWDG_SR_WVU;
#else
constexpr uint32_t IWDG_WV_UPDATE_FLAG = 0U;
#endif

#if defined(IWDG_SR_EWU)
constexpr uint32_t IWDG_EW_UPDATE_FLAG = IWDG_SR_EWU;
#else
constexpr uint32_t IWDG_EW_UPDATE_FLAG = 0U;
#endif

constexpr uint32_t IWDG_UPDATE_FLAGS =
    IWDG_SR_RVU | IWDG_SR_PVU | IWDG_WV_UPDATE_FLAG | IWDG_EW_UPDATE_FLAG;
}  // namespace

STM32Watchdog::STM32Watchdog(IWDG_HandleTypeDef* hiwdg, uint32_t timeout_ms,
                             uint32_t feed_ms, uint32_t clock)
    : hiwdg_(hiwdg), clock_(clock)
{
  ASSERT(hiwdg);
  const ErrorCode config_result = SetConfig({timeout_ms, feed_ms});
  ASSERT(config_result == ErrorCode::OK);
  Start();
}

ErrorCode STM32Watchdog::SetConfig(const Configuration& config)
{
  if (clock_ == 0 || config.feed_ms == 0 || config.timeout_ms == 0 ||
      config.feed_ms >= config.timeout_ms)
  {
    return ErrorCode::ARG_ERR;
  }

  /* 分频与重载自动计算（向上取整，保证实际超时 >= 请求值） / Prescaler & reload auto
     calculation (ceil division so real timeout >= requested). */
  const uint64_t lsi = static_cast<uint64_t>(clock_);
  uint8_t best_pr = 6;
  uint16_t best_rlr = 0xFFF;
  bool found = false;

  for (uint8_t pr = 0U; pr <= 6U; ++pr)
  {
    const uint64_t divisor = 1000ULL * (4ULL << pr);
    uint64_t reload =
        (static_cast<uint64_t>(config.timeout_ms) * lsi + divisor - 1ULL) / divisor;
    if (reload > 1ULL)
    {
      reload--;
    }
    if (reload <= 0xFFFULL)
    {
      best_pr = pr;
      best_rlr = static_cast<uint16_t>(reload);
      found = true;
      break;
    }
  }
  if (!found)
  {
    return ErrorCode::NOT_SUPPORT;
  }

  {
    STM32PrimaskGuard guard;
    if (started_)
    {
      target_.prescaler = best_pr;
      target_.reload = best_rlr;
      target_.timeout_ms = config.timeout_ms;
      target_.feed_ms = config.feed_ms;
      config_dirty_ = true;
      if (config.feed_ms < auto_feed_interval_ms.load(std::memory_order_relaxed))
      {
        auto_feed_interval_ms.store(config.feed_ms, std::memory_order_release);
      }
      return ErrorCode::OK;
    }
  }

  hiwdg_->Init.Prescaler = best_pr;
  hiwdg_->Init.Reload = best_rlr;
#if defined(IWDG_WINDOW_DISABLE)
  // LibXR 按周期喂狗，没有窗口的概念；关闭窗口，任何时刻喂狗都有效。
  // LibXR feeds the watchdog periodically and has no window concept; disabling the
  // window makes a refresh valid at any time.
  hiwdg_->Init.Window = IWDG_WINDOW_DISABLE;
#endif
#if defined(IWDG)
  hiwdg_->Instance = IWDG;  // NOLINT
#elif defined(IWDG1)
  hiwdg_->Instance = IWDG1;  // NOLINT
#endif

  timeout_ms_ = config.timeout_ms;
  auto_feed_interval_ms.store(config.feed_ms, std::memory_order_release);

  return ErrorCode::OK;
}

ErrorCode STM32Watchdog::Feed()
{
  STM32PrimaskGuard guard;
  if (sync_stage_ == SyncStage::IDLE && !config_dirty_)
  {
    return HAL_IWDG_Refresh(hiwdg_) == HAL_OK ? ErrorCode::OK : ErrorCode::FAILED;
  }

  const uint32_t sr = hiwdg_->Instance->SR;
  if (HAL_IWDG_Refresh(hiwdg_) != HAL_OK)
  {
    return ErrorCode::FAILED;
  }
  if ((sr & IWDG_UPDATE_FLAGS) != 0U)
  {
    return ErrorCode::OK;
  }

  if (sync_stage_ == SyncStage::RLR_WRITTEN)
  {
    // SR 在 Refresh 前已清零，证明扩大的 RLR
    // 已装入计数器；直接落入后续分频提交或新目标重判。 SR was clear before Refresh(), so
    // the widened RLR is now loaded in the counter.
    sync_stage_ = SyncStage::IDLE;
  }

  if (sync_stage_ == SyncStage::WAIT_COMMIT)
  {
    sync_stage_ = SyncStage::IDLE;
    if (!config_dirty_)
    {
      timeout_ms_ = target_.timeout_ms;
      auto_feed_interval_ms.store(target_.feed_ms, std::memory_order_release);
      return ErrorCode::OK;
    }
  }

  if (target_.prescaler == hiwdg_->Init.Prescaler &&
      target_.reload == hiwdg_->Init.Reload)
  {
    config_dirty_ = false;
    timeout_ms_ = target_.timeout_ms;
    auto_feed_interval_ms.store(target_.feed_ms, std::memory_order_release);
    return ErrorCode::OK;
  }

  // 先刷新旧窗口，再按安全顺序写入 RLR/PR，避免同步期内提前复位或阻塞等待 SR。
  // Refresh the active window first, then apply RLR/PR in safe order without blocking.
  IWDG_ENABLE_WRITE_ACCESS(hiwdg_);
  if (target_.prescaler < hiwdg_->Init.Prescaler && target_.reload > hiwdg_->Init.Reload)
  {
    hiwdg_->Instance->RLR = target_.reload;
    hiwdg_->Init.Reload = target_.reload;
    sync_stage_ = SyncStage::RLR_WRITTEN;
  }
  else
  {
    hiwdg_->Instance->PR = target_.prescaler;
    hiwdg_->Instance->RLR = target_.reload;
    hiwdg_->Init.Prescaler = target_.prescaler;
    hiwdg_->Init.Reload = target_.reload;
    config_dirty_ = false;
    sync_stage_ = SyncStage::WAIT_COMMIT;
  }
  return ErrorCode::OK;
}

ErrorCode STM32Watchdog::Start()
{
  {
    STM32PrimaskGuard guard;
    if (started_)
    {
      auto_feed_.store(1U, std::memory_order_release);
      return ErrorCode::OK;
    }
  }

  if (HAL_IWDG_Init(hiwdg_) != HAL_OK)
  {
    return ErrorCode::FAILED;
  }

  {
    STM32PrimaskGuard guard;
    started_ = true;
    auto_feed_.store(1U, std::memory_order_release);
  }
  return ErrorCode::OK;
}

ErrorCode STM32Watchdog::Stop()
{
  /* STM32 IWDG 不支持关闭 */
  auto_feed_.store(0U, std::memory_order_release);
  return ErrorCode::NOT_SUPPORT;
}

#endif
