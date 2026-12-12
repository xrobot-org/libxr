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
   *       时须同步 `htim->Init.Period`）。在 16/32 位定时器上精确输出
   * `1.0f`（100%）分别要求 `htim->Init.Period <= 65534`（例如由
   * CubeMX/`HAL_TIM_Base_Init()` 或 `SetConfig()` 配置）与 `htim->Init.Period <=
   * 0xFFFFFFFEU`；若 `Period` 已达对应 计数器满量程上限（`65535` 或
   * `0xFFFFFFFFU`），`SetDutyCycle(1.0f)` 会将 `CCR` 钳位至该上限（在向上计数 PWM Mode 1
   * 下且硬件 `ARR` 同步时对应 `N/(N+1)` 有效占空比， 而非回绕为 `0`），不擅自修改 `ARR`
   * 或 `OCxM`。 `SetDutyCycle()` computes pulse width from `htim_->Init.Period` (which
   * must remain synchronized with hardware `ARR`). Exact `1.0f` (100%) duty requires
   *       `htim->Init.Period <= 65534` on 16-bit timers (configured via CubeMX /
   *       `HAL_TIM_Base_Init()` or `SetConfig()`) and `<= 0xFFFFFFFEU` on 32-bit timers;
   *       when `Period` is at full-scale counter max (`65535` or `0xFFFFFFFFU`),
   *       `SetDutyCycle(1.0f)` clamps `CCR` to that max (`N/(N+1)` active duty in
   *       upcounting PWM Mode 1 rather than wrapping to `0`) without mutating `ARR` or
   *       `OCxM`.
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
