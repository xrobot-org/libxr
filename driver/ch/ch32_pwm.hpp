#pragma once

#include "pwm.hpp"

#include DEF2STR(LIBXR_CH32_CONFIG_FILE)

namespace LibXR
{
/**
 * @brief CH32 PWM 驱动实现 / CH32 PWM driver implementation
 */
class CH32PWM : public PWM
{
 public:
  /**
   * @brief 构造 PWM 对象 / Construct PWM object
   * @param tim 定时器外设指针 / Timer peripheral instance.
   * @param channel 定时器通道 / Timer channel.
   * @param polarity 输出有效电平极性 / Output active-level polarity.
   * @param gpio 输出引脚端口 / Output GPIO port.
   * @param pin 输出引脚掩码 / Output GPIO pin mask.
   * @param pin_remap 可选引脚重映射 / Optional pin remap configuration.
   * @param complementary 是否启用互补输出 / Whether to enable complementary output.
   */
  CH32PWM(TIM_TypeDef* tim, uint16_t channel, Polarity polarity, GPIO_TypeDef* gpio,
          uint16_t pin, uint32_t pin_remap = 0, bool complementary = false);

  ErrorCode SetDutyCycle(float value) override;
  ErrorCode SetConfig(Configuration config) override;
  ErrorCode Enable() override;
  ErrorCode Disable() override;

 private:
  TIM_TypeDef* tim_;
  uint16_t channel_;
  Polarity polarity_;
  bool complementary_;

  GPIO_TypeDef* gpio_;
  uint16_t pin_;
  uint32_t pin_remap_;

  static bool IsAdvancedTimer(TIM_TypeDef* t);
  static bool OnAPB2(TIM_TypeDef* t);
  static uint32_t GetTimerClockHz(TIM_TypeDef* t);

  static inline uint32_t ReadARR32(TIM_TypeDef* t) { return t->ATRLR; }

  void ApplyCompare(uint32_t pulse);
  void OcInitForChannel(uint32_t pulse);
  void EnableChannel(bool en);
  void EnableChannelN(bool en);

  /// 时钟与 GPIO 初始化辅助 / Clock and GPIO configuration helpers
  static void EnableGPIOClock(GPIO_TypeDef* gpio);
  static void EnableTIMClock(TIM_TypeDef* tim);
  void ConfigureGPIO();
};

}  // namespace LibXR
