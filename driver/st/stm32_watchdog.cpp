#include "stm32_watchdog.hpp"

#if defined(HAL_IWDG_MODULE_ENABLED)

#include "stm32_primask_guard.hpp"

using namespace LibXR;

namespace
{
#if defined(IWDG_SR_WVU)
constexpr uint32_t kIwdgUpdateFlags = IWDG_SR_WVU | IWDG_SR_RVU | IWDG_SR_PVU;
#else
constexpr uint32_t kIwdgUpdateFlags = IWDG_SR_RVU | IWDG_SR_PVU;
#endif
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
  if (syncing_)
  {
    const bool sr_busy = (hiwdg_->Instance->SR & kIwdgUpdateFlags) != 0U;
    if (HAL_IWDG_Refresh(hiwdg_) != HAL_OK)
    {
      return ErrorCode::FAILED;
    }
    if (!sr_busy)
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
      init_confirmed_ = true;
      syncing_ = false;
    }
    return ErrorCode::OK;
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

  if (!has_pending)
  {
    return HAL_IWDG_Refresh(hiwdg_) == HAL_OK ? ErrorCode::OK : ErrorCode::FAILED;
  }

  if ((hiwdg_->Instance->SR & kIwdgUpdateFlags) != 0U)
  {
    // 硬件仍在同步前一次更新：仅喂狗保活，下次 Feed() 重试写入新 PR/RLR。
    // Hardware SR is still busy: refresh only and retry next Feed().
    return HAL_IWDG_Refresh(hiwdg_) == HAL_OK ? ErrorCode::OK : ErrorCode::FAILED;
  }

  // 第一步：先写 KR=0xAAAA 喂满当前窗口，再写 KR=0x5555 与 PR/RLR，不阻塞等待 SR。
  // Step 1: reload current counter first, write PR/RLR under KR=0x5555, and return
  // without blocking on SR; a follow-up Feed() completes commit once SR clears.
  if (HAL_IWDG_Refresh(hiwdg_) != HAL_OK)
  {
    return ErrorCode::FAILED;
  }
  IWDG_ENABLE_WRITE_ACCESS(hiwdg_);
  hiwdg_->Instance->PR = snap.prescaler;
  hiwdg_->Instance->RLR = snap.reload;

  {
    STM32PrimaskGuard guard;
    syncing_cfg_ = snap;
    syncing_gen_ = snap_gen;
    syncing_ = true;
    uint32_t max_feed = snap.feed_ms;
    const uint8_t old_pr = static_cast<uint8_t>(hiwdg_->Init.Prescaler);
    if (snap.prescaler < old_pr)
    {
      // 降低分频时旧计数值在新分频下会成倍加快；按过渡期最短有效超时的一半收紧喂狗周期。
      // Lowering prescaler speeds up the loaded old counter; clamp feed period to half
      // the scaled transition window until Step 2 reloads the new RLR.
      const uint32_t eff_timeout = timeout_ms_ >> (old_pr - snap.prescaler);
      const uint32_t safe_sync_feed = (eff_timeout > 2U) ? (eff_timeout / 2U) : 1U;
      if (safe_sync_feed < max_feed)
      {
        max_feed = safe_sync_feed;
      }
    }
    if (max_feed < auto_feed_interval_ms)
    {
      auto_feed_interval_ms = max_feed;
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
      return init_confirmed_ ? ErrorCode::OK : ErrorCode::FAILED;
    }
    started_ = true;
    auto_feed_ = true;
  }

  const HAL_StatusTypeDef status = HAL_IWDG_Init(hiwdg_);
  if (status != HAL_OK)
  {
    (void)HAL_IWDG_Refresh(hiwdg_);
    STM32PrimaskGuard guard;
    if (applied_gen_ == pending_gen_)
    {
      pending_.prescaler = static_cast<uint8_t>(hiwdg_->Init.Prescaler);
      pending_.reload = static_cast<uint16_t>(hiwdg_->Init.Reload);
      pending_.timeout_ms = timeout_ms_;
      pending_.feed_ms = auto_feed_interval_ms;
      ++pending_gen_;
    }
    return ErrorCode::FAILED;
  }

  {
    STM32PrimaskGuard guard;
    init_confirmed_ = true;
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
