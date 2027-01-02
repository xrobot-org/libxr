#pragma once

#include "hpm_clock_drv.h"
#include "hpm_gptmr_drv.h"
#include "hpm_soc.h"
#include "pwm.hpp"

#if defined(PWM_SOC_CMP_MAX_COUNT) && defined(PWM_SOC_OUTPUT_TO_PWM_MAX_COUNT)
#define LIBXR_HPM_PWM_SUPPORTED 1
#include "hpm_pwm_drv.h"
using LibXRHpmPwmType = PWM_Type;
#else
#define LIBXR_HPM_PWM_SUPPORTED 0
using LibXRHpmPwmType = void;
#endif

#if !LIBXR_HPM_PWM_SUPPORTED
#define LIBXR_HPM_GPTMR_PWM_FALLBACK 1
#else
#define LIBXR_HPM_GPTMR_PWM_FALLBACK 0
#endif

namespace LibXR
{

/**
 * @class HPMPWM
 * @brief HPM 平台 PWM 驱动实现 / PWM driver implementation for HPM platform.
 */
class HPMPWM : public PWM
{
 public:
  /**
   * @brief 构造 HPM PWM 对象 / Construct an HPM PWM object.
   * @param pwm PWM 外设基地址 / PWM peripheral base address.
   * @param clock 时钟源 / Clock source.
   * @param pwm_index 输出通道索引 / PWM output index.
   * @param cmp_index 比较器索引 / Comparator index.
   * @param polarity 有效电平极性 / Output active polarity.
   * @note 引脚复用与时钟须由 BSP 预配 / BSP must set pinmux and clock beforehand.
   */
  HPMPWM(LibXRHpmPwmType* pwm, clock_name_t clock, uint8_t pwm_index, uint8_t cmp_index,
         Polarity polarity = Polarity::ACTIVE_HIGH);

  /// 设置占空比 [0.0, 1.0] / Set duty cycle in [0.0, 1.0].
  ErrorCode SetDutyCycle(float value) override;

  /// 配置 PWM 频率 / Configure PWM frequency.
  ErrorCode SetConfig(Configuration config) override;

  /// 启动 PWM 输出 / Enable PWM output.
  ErrorCode Enable() override;

  /// 停止 PWM 输出 / Disable PWM output.
  ErrorCode Disable() override;

 private:
  static constexpr uint8_t INVALID_CMP_INDEX = 0xFFu;
  static uint8_t ResolveGptmrReloadCmpIndex(uint8_t duty_cmp_index);

  LibXRHpmPwmType* pwm_;
  GPTMR_Type* gptmr_;
  clock_name_t clock_;
  uint8_t pwm_index_;
  uint8_t cmp_index_;
  Polarity polarity_;
  uint32_t reload_;
  bool configured_;
  bool gptmr_constant_level_ = true;
  bool gptmr_init_high_ = false;
};

}  // namespace LibXR
