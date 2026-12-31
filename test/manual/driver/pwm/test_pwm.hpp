/**
 * @file test_pwm.hpp
 * @brief PWM 接线回读测试 / Wired PWM readback test.
 */
#pragma once

#include "gpio.hpp"
#include "pwm.hpp"
#include "test_assert.hpp"
#include "timebase.hpp"

namespace LibXR::Test
{
/**
 * @brief 反复检查 PWM 波形、占空比和启停 / Repeatedly check PWM timing, duty and enable.
 * @param output 已初始化的 PWM / Initialized PWM output.
 * @param input 接线回读输入 / Wired readback input.
 * @param frequency_hz 测试频率及两倍频 / Base frequency (Hz).
 * @param tolerance_us 周期及高电平绝对误差上限 / Absolute tolerance (us).
 * @param iterations 完整测试轮数 / Complete rounds.
 */
inline void TestPWM(PWM& output, GPIO& input, uint32_t frequency_hz = 100,
                    uint32_t tolerance_us = 100, uint32_t iterations = 100)
{
  TEST_ASSERT(Timebase::IsReady() && iterations > 0 && frequency_hz > 0 &&
              frequency_hz <= 500000U && tolerance_us > 0 &&
              tolerance_us <= (1000000U / (frequency_hz * 2U)) / 20U);
  TEST_ASSERT(input.SetConfig({GPIO::Direction::INPUT, GPIO::Pull::DOWN}) ==
              ErrorCode::OK);

  auto elapsed = [](MicrosecondTimestamp start)
  { return (Timebase::GetMicroseconds() - start).ToMicrosecond(); };
  auto settle = [&](uint32_t p)
  {
    for (const auto s = Timebase::GetMicroseconds(); elapsed(s) < 2U * p;)
    {
    }
  };
  auto wait_level = [&](bool level, uint32_t p)
  {
    for (const auto s = Timebase::GetMicroseconds(); input.Read() != level;)
      TEST_ASSERT(elapsed(s) < 2U * p);
    return Timebase::GetMicroseconds();
  };
  auto check_stable = [&](bool level, uint32_t p)
  {
    for (const auto s = Timebase::GetMicroseconds(); elapsed(s) < 2U * p;)
      TEST_ASSERT(input.Read() == level);
  };
  auto check_wave = [&](uint32_t p, uint32_t duty_pct)
  {
    wait_level(false, p);
    const auto rise = wait_level(true, p), fall = wait_level(false, p),
               next = wait_level(true, p);
    const auto per = (next - rise).ToMicrosecond(), hi = (fall - rise).ToMicrosecond();
    const uint32_t exp_hi = p * duty_pct / 100U;
    TEST_ASSERT((per > p ? per - p : p - per) <= tolerance_us &&
                (hi > exp_hi ? hi - exp_hi : exp_hi - hi) <= tolerance_us);
  };

  for (uint32_t round = 0; round < iterations; ++round)
    for (uint32_t mul = 1; mul <= 2; ++mul)
    {
      const uint32_t freq = frequency_hz * mul, period_us = 1000000U / freq;
      TEST_ASSERT(output.Disable() == ErrorCode::OK &&
                  output.SetConfig({freq}) == ErrorCode::OK &&
                  output.SetDutyCycle(0.25f) == ErrorCode::OK &&
                  output.Enable() == ErrorCode::OK);
      for (uint32_t duty = 25; duty <= 75; duty += 25)
      {
        TEST_ASSERT(output.SetDutyCycle(static_cast<float>(duty) / 100.0f) ==
                    ErrorCode::OK);
        settle(period_us);
        check_wave(period_us, duty);
      }
      auto set_stable = [&](float duty, bool lvl)
      {
        TEST_ASSERT(output.SetDutyCycle(duty) == ErrorCode::OK);
        settle(period_us);
        check_stable(lvl, period_us);
      };
      set_stable(0.0f, false);
      set_stable(1.0f, true);
      TEST_ASSERT(output.SetDutyCycle(0.5f) == ErrorCode::OK);
      settle(period_us);
      TEST_ASSERT(output.Disable() == ErrorCode::OK);
      settle(period_us);
      check_stable(input.Read(), period_us);
      TEST_ASSERT(output.Enable() == ErrorCode::OK);
      settle(period_us);
      check_wave(period_us, 50);
    }
  TEST_ASSERT(output.SetDutyCycle(0.0f) == ErrorCode::OK &&
              output.Disable() == ErrorCode::OK);
}
}  // namespace LibXR::Test
