#include "stm32_watchdog.hpp"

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
      pending_.prescaler = best_pr;
      pending_.reload = best_rlr;
      pending_.timeout_ms = config.timeout_ms;
      pending_.feed_ms = config.feed_ms;
      ++pending_gen_;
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
  auto_feed_interval_ms = config.feed_ms;

  return ErrorCode::OK;
}

ErrorCode STM32Watchdog::Feed()
{
  const bool sr_busy = (hiwdg_->Instance->SR & IWDG_UPDATE_FLAGS) != 0U;

  if (sync_stage_ != SyncStage::IDLE)
  {
    if (HAL_IWDG_Refresh(hiwdg_) != HAL_OK)
    {
      return ErrorCode::FAILED;
    }
    if (sr_busy)
    {
      return ErrorCode::OK;
    }

    switch (sync_stage_)
    {
      case SyncStage::WAIT_RLR:
        // 本次刷新已在旧 PR 下装载扩大的 RLR；进入写 PR 阶段避免 KR=0x5555 干扰刷新。
        // This refresh loaded the widened RLR at old_pr; move to writing PR next.
        sync_stage_ = SyncStage::WRITE_PR;
        return ErrorCode::OK;

      case SyncStage::WRITE_PR:
        IWDG_ENABLE_WRITE_ACCESS(hiwdg_);
        hiwdg_->Instance->PR = syncing_cfg_.prescaler;
        sync_stage_ = SyncStage::WAIT_COMMIT;
        return ErrorCode::OK;

      case SyncStage::WAIT_COMMIT:
      {
        hiwdg_->Init.Prescaler = syncing_cfg_.prescaler;
        hiwdg_->Init.Reload = syncing_cfg_.reload;
        STM32PrimaskGuard guard;
        timeout_ms_ = syncing_cfg_.timeout_ms;
        auto_feed_interval_ms = syncing_cfg_.feed_ms;
        if (applied_gen_ != pending_gen_ && pending_.feed_ms < auto_feed_interval_ms)
        {
          auto_feed_interval_ms = pending_.feed_ms;
        }
        applied_gen_ = syncing_gen_;
        sync_stage_ = SyncStage::IDLE;
        return ErrorCode::OK;
      }

      default:
        sync_stage_ = SyncStage::IDLE;
        return ErrorCode::OK;
    }
  }

  PendingConfig snap{};
  uint32_t snap_gen = 0U;
  bool has_pending = false;
  {
    STM32PrimaskGuard guard;
    if (applied_gen_ != pending_gen_)
    {
      snap = pending_;
      snap_gen = pending_gen_;
      has_pending = true;
    }
  }

  if (!has_pending || sr_busy)
  {
    return HAL_IWDG_Refresh(hiwdg_) == HAL_OK ? ErrorCode::OK : ErrorCode::FAILED;
  }

  // 先刷新旧窗口，再按安全顺序写入 RLR/PR，避免同步期内提前复位或阻塞等待 SR。
  // Refresh the active window first, then apply RLR/PR in safe order without blocking.
  if (HAL_IWDG_Refresh(hiwdg_) != HAL_OK)
  {
    return ErrorCode::FAILED;
  }

  IWDG_ENABLE_WRITE_ACCESS(hiwdg_);
  if (snap.prescaler < hiwdg_->Init.Prescaler && snap.reload > hiwdg_->Init.Reload)
  {
    hiwdg_->Instance->RLR = snap.reload;
    sync_stage_ = SyncStage::WAIT_RLR;
  }
  else
  {
    hiwdg_->Instance->PR = snap.prescaler;
    hiwdg_->Instance->RLR = snap.reload;
    sync_stage_ = SyncStage::WAIT_COMMIT;
  }

  {
    STM32PrimaskGuard guard;
    syncing_cfg_ = snap;
    syncing_gen_ = snap_gen;
    if (snap.feed_ms < auto_feed_interval_ms)
    {
      auto_feed_interval_ms = snap.feed_ms;
    }
  }
  return ErrorCode::OK;
}

ErrorCode STM32Watchdog::Start()
{
  {
    STM32PrimaskGuard guard;
    if (started_)
    {
      auto_feed_ = true;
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
    auto_feed_ = true;
  }
  return ErrorCode::OK;
}

ErrorCode STM32Watchdog::Stop()
{
  /* STM32 IWDG 不支持关闭 */
  auto_feed_ = false;
  return ErrorCode::NOT_SUPPORT;
}

#endif
