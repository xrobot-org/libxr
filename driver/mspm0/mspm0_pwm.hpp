#pragma once

#include "pwm.hpp"
#include "ti_msp_dl_config.h"  // IWYU pragma: keep; required for GPTIMER_Regs and DL_TIMER_CC_INDEX

namespace LibXR
{

/**
 * @class MSPM0PWM
 * @brief TI MSPM0 GPTimer PWM 驱动实现 / TI MSPM0 GPTimer PWM driver implementation.
 */
class MSPM0PWM : public PWM
{
 public:
  /**
   * @brief MSPM0 PWM 硬件资源描述 / MSPM0 PWM hardware resource descriptor.
   */
  struct Resources
  {
    GPTIMER_Regs* timer;  ///< GPTimer 外设寄存器指针 / GPTimer register pointer.
    DL_TIMER_CC_INDEX
    channel;              ///< 捕获/比较输出通道索引 / Capture/compare channel index.
    uint32_t clock_freq;  ///< 定时器源时钟频率（Hz） / Timer clock frequency (Hz).
  };

  /**
   * @brief 构造 MSPM0PWM 输出对象 / Construct an `MSPM0PWM` output object.
   * @param res PWM 硬件资源描述 / PWM hardware resource descriptor.
   */
  MSPM0PWM(Resources res);

  /**
   * @brief 由 SysConfig 定时器时钟反推并缓存源时钟 / Infer and cache source clock from
   * SysConfig.
   * @param timer 定时器实例 / Timer instance.
   * @param timer_clock_hz SysConfig 的 NAME_INST_CLK_FREQ（分频后）/ SysConfig's
   *        NAME_INST_CLK_FREQ (after the dividers).
   * @return 分频前的定时器时钟 / Timer clock before the dividers.
   *
   * @note 同一定时器首次求值或构造时会缓存源时钟，之后调用 SetConfig() 修改硬件分频
   *       不再影响同一定时器后续通道对源时钟的获取。
   *       Caches the pre-divider source clock on the first evaluation or construction
   *       per timer so later channels on the same timer reuse the cached clock even
   *       after SetConfig() updates hardware dividers.
   */
  static uint32_t SourceClockFromSysCfg(GPTIMER_Regs* timer, uint32_t timer_clock_hz);

  ErrorCode SetDutyCycle(float value) override;

  ErrorCode SetConfig(Configuration config) override;

  ErrorCode Enable() override;

  ErrorCode Disable() override;

 private:
  GPTIMER_Regs* timer_;
  DL_TIMER_CC_INDEX channel_;
  uint32_t clock_freq_;
};

/**
 * @brief 由 SysConfig 宏生成 MSPM0PWM 资源 / MSPM0PWM resources from SysConfig macros.
 * @note 须在 SYSCFG_DL_init() 之后对各定时器首次求值：首次采集 SysConfig 分频并按
 *       定时器缓存源时钟，同一定时器先调用 SetConfig() 后再构造其他通道仍可复用。
 *       Evaluate each timer's first channel after SYSCFG_DL_init(): SysConfig
 *       dividers are sampled and cached per timer so later channels on the same
 *       timer remain accurate even after SetConfig() modifies dividers.
 */
#define MSPM0_PWM_CH(name, ch)                                                      \
  ::LibXR::MSPM0PWM::Resources                                                      \
  {                                                                                 \
    name##_INST, DL_TIMER_CC_##ch##_INDEX,                                          \
        ::LibXR::MSPM0PWM::SourceClockFromSysCfg(name##_INST, name##_INST_CLK_FREQ) \
  }

}  // namespace LibXR