#pragma once

#include "main.h"

#ifdef HAL_TIM_MODULE_ENABLED

#include "pwm.hpp"

namespace LibXR
{

/**
 * @brief STM32 PWM 驱动实现 / STM32 PWM driver implementation
 */
class STM32PWM : public PWM
{
 public:
  /**
   * @brief 构造 PWM 对象 / Construct PWM object
   */
  STM32PWM(TIM_HandleTypeDef* htim, uint32_t channel, bool complementary = false);

  /**
   * @brief 设置 PWM 占空比 / Set PWM duty cycle.
   * @param value 目标占空比（钳位至 `[0.0f, 1.0f]`，NaN 按 `0.0f` 处理） /
   *              Target duty cycle (clamped to `[0.0f, 1.0f]`, NaN treated as `0.0f`).
   * @note `SetDutyCycle()` 基于 `htim_->Init.Period` 计算比较值（外部直接改写硬件 `ARR`
   *       时须同步 `htim->Init.Period`）。在 16 位定时器上精确输出 `1.0f`（100%）要求
   *       `htim->Init.Period <= 65534`（例如由 CubeMX/`HAL_TIM_Base_Init()` 或
   *       `SetConfig()` 配置）；若 `htim->Init.Period == 65535`，`SetDutyCycle(1.0f)`
   *       会将 `CCR` 钳位至 `65535`（在向上计数 PWM Mode 1 下当硬件 `ARR == 65535` 时对应
   *       `65535/65536` 有效占空比，而非回绕为 `0`），不擅自修改 `ARR` 或 `OCxM`。
   *       `SetDutyCycle()` computes pulse width from `htim_->Init.Period` (which must
   *       remain synchronized with hardware `ARR`). Exact `1.0f` (100%) duty on 16-bit
   *       timers requires `htim->Init.Period <= 65534` (configured via CubeMX /
   *       `HAL_TIM_Base_Init()` or `SetConfig()`); when `htim->Init.Period == 65535`,
   *       `SetDutyCycle(1.0f)` clamps `CCR` to `65535` (`65535/65536` active duty in
   *       upcounting PWM Mode 1 with hardware `ARR == 65535` rather than wrapping to `0`)
   *       without mutating `ARR` or `OCxM`.
   * @return ErrorCode 操作结果 / Operation result.
   */
  ErrorCode SetDutyCycle(float value) override;

  ErrorCode SetConfig(Configuration config) override;

  ErrorCode Enable() override;

  ErrorCode Disable() override;

 private:
  TIM_HandleTypeDef* htim_;
  uint32_t channel_;
  bool complementary_;
};

}  // namespace LibXR

#endif
