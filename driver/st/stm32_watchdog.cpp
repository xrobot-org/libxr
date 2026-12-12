#include "stm32_watchdog.hpp"

#if defined(HAL_IWDG_MODULE_ENABLED)

#include "stm32_primask_guard.hpp"

using namespace LibXR;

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
      config.feed_ms > config.timeout_ms)
  {
    return ErrorCode::ARG_ERR;
  }

  /* 分频与重载自动计算 / Prescaler & reload auto calculation */
  static const struct
  {
    uint8_t pr;
    uint16_t div;
  } TABLE[] = {{0, 4}, {1, 8}, {2, 16}, {3, 32}, {4, 64}, {5, 128}, {6, 256}};
  const uint64_t lsi = static_cast<uint64_t>(clock_);
  uint8_t best_pr = 6;
  uint16_t best_rlr = 0xFFF;
  bool found = false;

  for (const auto& item : TABLE)
  {
    const uint64_t prescaler = static_cast<uint64_t>(item.div);
    uint64_t reload =
        (static_cast<uint64_t>(config.timeout_ms) * lsi) / (1000ULL * prescaler);
    if (reload == 0)
    {
      reload = 1;
    }
    if (reload > 1)
    {
      reload--;
    }
    if (reload <= 0xFFFULL)
    {
      best_pr = item.pr;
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
  PendingConfig snap{};
  uint32_t snap_gen = 0U;
  bool has_pending = false;

  {
    STM32PrimaskGuard guard;
    if (feed_busy_)
    {
      // 另一上下文正在提交挂起缩窗时，先收紧 auto_feed_interval_ms，避免 ThreadFun
      // 按旧周期入睡复位。 When another caller is committing a shorter timeout, clamp
      // auto_feed_interval_ms before returning BUSY so Watchdog::ThreadFun() does not
      // sleep past the new timeout.
      if (applied_gen_ != pending_gen_ && pending_.feed_ms < auto_feed_interval_ms)
      {
        auto_feed_interval_ms = pending_.feed_ms;
      }
      return ErrorCode::BUSY;
    }
    feed_busy_ = true;
    if (applied_gen_ != pending_gen_)
    {
      snap = pending_;
      snap_gen = pending_gen_;
      has_pending = true;
    }
  }

  ErrorCode result = ErrorCode::OK;

  if (!has_pending)
  {
    result = HAL_IWDG_Refresh(hiwdg_) == HAL_OK ? ErrorCode::OK : ErrorCode::FAILED;
  }
  else
  {
#if defined(IWDG_SR_WVU)
    constexpr uint32_t kIwdgUpdateFlags = IWDG_SR_WVU | IWDG_SR_RVU | IWDG_SR_PVU;
#else
    constexpr uint32_t kIwdgUpdateFlags = IWDG_SR_RVU | IWDG_SR_PVU;
#endif

    if ((hiwdg_->Instance->SR & kIwdgUpdateFlags) != 0U)
    {
      // 硬件寄存器尚在同步上一次更新：不改写 PR/RLR，仅喂狗保活，待下次 Feed() 重试。
      // Hardware SR update bits are still busy: refresh only and retry next Feed().
      result = HAL_IWDG_Refresh(hiwdg_) == HAL_OK ? ErrorCode::OK : ErrorCode::FAILED;
    }
    else
    {
      const IWDG_InitTypeDef old_init = hiwdg_->Init;
      hiwdg_->Init.Prescaler = snap.prescaler;
      hiwdg_->Init.Reload = snap.reload;
#if defined(IWDG_WINDOW_DISABLE)
      hiwdg_->Init.Window = IWDG_WINDOW_DISABLE;
#endif

      if (HAL_IWDG_Init(hiwdg_) != HAL_OK)
      {
        hiwdg_->Init = old_init;
        // HAL_TIMEOUT 前可能已写入
        // PR/RLR；刷新保活并钳位较短喂狗周期，保留挂起待下次重试。 HAL_IWDG_Init may have
        // written PR/RLR before timing out; refresh to reload and clamp feed period if
        // shorter while keeping pending_gen_ uncommitted for retry.
        (void)HAL_IWDG_Refresh(hiwdg_);
        STM32PrimaskGuard guard;
        if (snap.feed_ms < auto_feed_interval_ms)
        {
          auto_feed_interval_ms = snap.feed_ms;
        }
        result = ErrorCode::FAILED;
      }
      else
      {
        STM32PrimaskGuard guard;
        timeout_ms_ = snap.timeout_ms;
        auto_feed_interval_ms = snap.feed_ms;
        applied_gen_ = snap_gen;
      }
    }
  }

  {
    STM32PrimaskGuard guard;
    feed_busy_ = false;
  }

  return result;
}

ErrorCode STM32Watchdog::Start()
{
  {
    STM32PrimaskGuard guard;
    if (started_)
    {
      // 已启动后 IWDG 不可停止；仅恢复 auto_feed_，不重调 HAL 也不提前提交挂起缩窗。
      // Once started, IWDG cannot stop; re-enable auto_feed_ only without re-running HAL
      // or committing a pending shorter window while Watchdog::ThreadFun() may sleep.
      auto_feed_ = true;
      return ErrorCode::OK;
    }
    if (feed_busy_)
    {
      return ErrorCode::BUSY;
    }
    // HAL_IWDG_Init() 在轮询 SR 超时前即会写入 KR=0xCCCC 启动 IWDG（且启动后不可停止），
    // 因此进入初始化即置 started_ = true 并占用 feed_busy_，防止失败重试绕过单写者契约。
    // HAL_IWDG_Init() writes KR=0xCCCC before polling SR; once started IWDG cannot stop,
    // so mark started_ = true and hold feed_busy_ to preserve the single-writer contract.
    started_ = true;
    feed_busy_ = true;
    auto_feed_ = true;
  }

  const HAL_StatusTypeDef status = HAL_IWDG_Init(hiwdg_);
  if (status != HAL_OK)
  {
    (void)HAL_IWDG_Refresh(hiwdg_);
  }

  {
    STM32PrimaskGuard guard;
    feed_busy_ = false;
  }

  return status == HAL_OK ? ErrorCode::OK : ErrorCode::FAILED;
}

ErrorCode STM32Watchdog::Stop()
{
  /* STM32 IWDG 不支持关闭 */
  auto_feed_ = false;
  return ErrorCode::NOT_SUPPORT;
}

#endif
