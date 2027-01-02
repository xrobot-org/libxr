#include "hpm_pwm.hpp"

using namespace LibXR;

uint8_t HPMPWM::ResolveGptmrReloadCmpIndex(uint8_t duty_cmp_index)
{
  if (duty_cmp_index >= GPTMR_CH_CMP_COUNT)
  {
    return INVALID_CMP_INDEX;
  }
  return static_cast<uint8_t>(duty_cmp_index == 0u ? 1u : 0u);
}

/**
 * @brief 构造 PWM 实例 / Construct PWM instance.
 *
 * 说明：
 * - 当芯片存在原生 PWM 外设时，`pwm_` 按原生路径使用；
 * - 当芯片仅有 GPTMR 输出比较能力时，`gptmr_` 走 fallback 路径。
 * Notes:
 * - If native PWM exists, `pwm_` is used in native path.
 * - If only GPTMR compare output is available, `gptmr_` is used as fallback.
 */
HPMPWM::HPMPWM(LibXRHpmPwmType* pwm, clock_name_t clock, uint8_t pwm_index,
               uint8_t cmp_index, Polarity polarity)
    : pwm_(pwm),
      gptmr_(reinterpret_cast<GPTMR_Type*>(pwm)),
      clock_(clock),
      pwm_index_(pwm_index),
      cmp_index_(cmp_index),
      polarity_(polarity),
      reload_(0),
      configured_(false)
{
}

ErrorCode HPMPWM::SetDutyCycle(float value)
{
  if (!configured_)
  {
    return ErrorCode::INIT_ERR;
  }

  if (!(value == value))
  {
    return ErrorCode::ARG_ERR;
  }
  if (value < 0.0f)
  {
    value = 0.0f;
  }
  else if (value > 1.0f)
  {
    value = 1.0f;
  }

#if LIBXR_HPM_PWM_SUPPORTED
  const float duty_percent = value * 100.0f;
  if (pwm_update_duty_edge_aligned(pwm_, cmp_index_, duty_percent) != status_success)
  {
    return ErrorCode::FAILED;
  }
#elif LIBXR_HPM_GPTMR_PWM_FALLBACK
  const uint8_t reload_cmp_index = ResolveGptmrReloadCmpIndex(cmp_index_);
  if (reload_cmp_index == INVALID_CMP_INDEX)
  {
    return ErrorCode::ARG_ERR;
  }

  const bool active_high = (polarity_ == Polarity::ACTIVE_HIGH);
  bool force_inactive = (value <= 0.0f);
  bool force_active = (value >= 1.0f);
  uint32_t cmp = 0u;
  if (!force_inactive && !force_active)
  {
    if (reload_ <= 1u)
    {
      // A 1-cycle period cannot place a compare edge inside (0, reload_).
      force_inactive = (value < 0.5f);
      force_active = !force_inactive;
    }
    else
    {
      // Keep interior (0, 1) compare values inside [1, reload_ - 1] so rounding
      // near endpoints never forces a constant-level switch and phase reset.
      cmp = static_cast<uint32_t>(static_cast<float>(reload_) * value);
      if (cmp == 0u)
      {
        cmp = 1u;
      }
      else if (cmp >= reload_)
      {
        cmp = reload_ - 1u;
      }
    }
  }
  const bool constant_level = force_inactive || force_active;
  const bool init_high =
      constant_level ? (force_active ? active_high : !active_high) : active_high;
  if (constant_level && gptmr_constant_level_ && (init_high == gptmr_init_high_))
  {
    return ErrorCode::OK;
  }

  if (!constant_level && !gptmr_constant_level_)
  {
    gptmr_update_cmp(gptmr_, pwm_index_, cmp_index_, cmp);
    return ErrorCode::OK;
  }

  const uint32_t prev_cr = gptmr_->CHANNEL[pwm_index_].CR;
  const bool was_enabled = (prev_cr & GPTMR_CHANNEL_CR_CEN_MASK) != 0u;
  const bool was_cmp_en = (prev_cr & GPTMR_CHANNEL_CR_CMPEN_MASK) != 0u;

  // Update CMPINIT and both comparators with CEN/CMPEN disabled so the output toggle
  // flip-flop cannot latch an inverted phase across 0%/100% <-> active transitions.
  gptmr_->CHANNEL[pwm_index_].CR &=
      ~(GPTMR_CHANNEL_CR_CEN_MASK | GPTMR_CHANNEL_CR_CMPEN_MASK);
  if (init_high)
  {
    gptmr_->CHANNEL[pwm_index_].CR |= GPTMR_CHANNEL_CR_CMPINIT_MASK;
  }
  else
  {
    gptmr_->CHANNEL[pwm_index_].CR &= ~GPTMR_CHANNEL_CR_CMPINIT_MASK;
  }
  if (constant_level)
  {
    gptmr_update_cmp(gptmr_, pwm_index_, cmp_index_, 0xFFFFFFFFu);
    gptmr_update_cmp(gptmr_, pwm_index_, reload_cmp_index, 0xFFFFFFFFu);
  }
  else
  {
    gptmr_update_cmp(gptmr_, pwm_index_, cmp_index_, cmp);
    gptmr_update_cmp(gptmr_, pwm_index_, reload_cmp_index, reload_);
  }
  gptmr_channel_reset_count(gptmr_, pwm_index_);
  if (was_cmp_en)
  {
    gptmr_->CHANNEL[pwm_index_].CR |= GPTMR_CHANNEL_CR_CMPEN_MASK;
  }
  if (was_enabled)
  {
    gptmr_start_counter(gptmr_, pwm_index_);
  }
  gptmr_constant_level_ = constant_level;
  gptmr_init_high_ = init_high;
#else
  (void)value;
  return ErrorCode::NOT_SUPPORT;
#endif

  return ErrorCode::OK;
}

ErrorCode HPMPWM::SetConfig(Configuration config)
{
  if (config.frequency == 0u)
  {
    return ErrorCode::ARG_ERR;
  }

  const uint32_t clock_hz = clock_get_frequency(clock_);

  if (clock_hz == 0u)
  {
    return ErrorCode::INIT_ERR;
  }

  uint32_t reload = clock_hz / config.frequency;
  if (reload == 0u || reload > 0xFFFFFFu)
  {
    return ErrorCode::INIT_ERR;
  }

#if LIBXR_HPM_PWM_SUPPORTED
  if (pwm_ == nullptr)
  {
    return ErrorCode::ARG_ERR;
  }
  const bool was_running = (pwm_->GCR & PWM_GCR_CEN_MASK) != 0U;
  const bool was_oen = (pwm_->PWMCFG[pwm_index_] & PWM_PWMCFG_OEN_MASK) != 0U;

  pwm_stop_counter(pwm_);

  pwm_config_t pwm_config{};
  pwm_cmp_config_t cmp_config{};

  pwm_get_default_pwm_config(pwm_, &pwm_config);
  pwm_get_default_cmp_config(pwm_, &cmp_config);

  pwm_config.enable_output = was_oen;
  pwm_config.invert_output = (polarity_ == Polarity::ACTIVE_LOW);
  pwm_config.dead_zone_in_half_cycle = 0;

  pwm_set_reload(pwm_, 0, reload);
  pwm_set_start_count(pwm_, 0, 0);

  cmp_config.mode = pwm_cmp_mode_output_compare;
  cmp_config.cmp = reload + 1;
  cmp_config.update_trigger = pwm_shadow_register_update_on_modify;

  if (pwm_setup_waveform(pwm_, pwm_index_, &pwm_config, cmp_index_, &cmp_config, 1) !=
      status_success)
  {
    if (was_running)
    {
      pwm_start_counter(pwm_);
    }
    return ErrorCode::INIT_ERR;
  }

  reload_ = reload;
  pwm_issue_shadow_register_lock_event(pwm_);
  if (was_running)
  {
    pwm_start_counter(pwm_);
  }
#elif LIBXR_HPM_GPTMR_PWM_FALLBACK
  if (gptmr_ == nullptr)
  {
    return ErrorCode::ARG_ERR;
  }

  const uint8_t reload_cmp_index = ResolveGptmrReloadCmpIndex(cmp_index_);
  if (reload_cmp_index == INVALID_CMP_INDEX)
  {
    return ErrorCode::ARG_ERR;
  }

  const uint32_t prev_cr = gptmr_->CHANNEL[pwm_index_].CR;
  const bool was_running = (prev_cr & GPTMR_CHANNEL_CR_CEN_MASK) != 0U;
  const bool was_cmp_en = (prev_cr & GPTMR_CHANNEL_CR_CMPEN_MASK) != 0U;

  // 重新配置前先停计数器，避免切换参数时输出毛刺。
  // Stop counter before reconfiguration to avoid output glitches.
  gptmr_stop_counter(gptmr_, pwm_index_);

  gptmr_channel_config_t cfg;
  gptmr_channel_get_default_config(gptmr_, &cfg);
  cfg.mode = gptmr_work_mode_no_capture;
  cfg.cmp_initial_polarity_high = (polarity_ != Polarity::ACTIVE_HIGH);
  cfg.enable_cmp_output = was_cmp_en;
  cfg.reload = reload;
  cfg.cmp[cmp_index_] = 0xFFFFFFFFu;
  cfg.cmp[reload_cmp_index] = 0xFFFFFFFFu;

  if (gptmr_channel_config(gptmr_, pwm_index_, &cfg, false) != status_success)
  {
    if (was_running)
    {
      gptmr_start_counter(gptmr_, pwm_index_);
    }
    return ErrorCode::INIT_ERR;
  }
  reload_ = reload;
  gptmr_channel_reset_count(gptmr_, pwm_index_);
  gptmr_constant_level_ = true;
  gptmr_init_high_ = (polarity_ != Polarity::ACTIVE_HIGH);
  if (was_running)
  {
    gptmr_start_counter(gptmr_, pwm_index_);
  }
#else
  return ErrorCode::NOT_SUPPORT;
#endif

  configured_ = true;
  return ErrorCode::OK;
}

ErrorCode HPMPWM::Enable()
{
#if LIBXR_HPM_PWM_SUPPORTED
  if (!configured_ || pwm_ == nullptr)
  {
    return ErrorCode::INIT_ERR;
  }
  pwm_enable_output(pwm_, pwm_index_);
  pwm_start_counter(pwm_);
#elif LIBXR_HPM_GPTMR_PWM_FALLBACK
  if (!configured_ || gptmr_ == nullptr)
  {
    return ErrorCode::INIT_ERR;
  }
  gptmr_enable_cmp_output(gptmr_, pwm_index_);
  gptmr_start_counter(gptmr_, pwm_index_);
#else
  return ErrorCode::NOT_SUPPORT;
#endif

  return ErrorCode::OK;
}

ErrorCode HPMPWM::Disable()
{
#if LIBXR_HPM_PWM_SUPPORTED
  if (!configured_ || pwm_ == nullptr)
  {
    return ErrorCode::INIT_ERR;
  }
  // Only gate this channel's output; sibling channels share the PWM counter.
  pwm_disable_output(pwm_, pwm_index_);
#elif LIBXR_HPM_GPTMR_PWM_FALLBACK
  if (!configured_ || gptmr_ == nullptr)
  {
    return ErrorCode::INIT_ERR;
  }
  gptmr_disable_cmp_output(gptmr_, pwm_index_);
  gptmr_stop_counter(gptmr_, pwm_index_);
#else
  return ErrorCode::NOT_SUPPORT;
#endif
  return ErrorCode::OK;
}
