/**
 * @file test_dac.hpp
 * @brief 用 ADC 回读 DAC 输出的测试 / DAC output test using ADC readback.
 */
#pragma once

#include "adc/test_adc.hpp"
#include "dac.hpp"

namespace LibXR::Test
{
/**
 * @brief 反复设置 DAC 电压并检查 ADC 回读 / Repeatedly set DAC voltage and check ADC
 * reads.
 * @param dac 被测 DAC 输出 / DAC output under test.
 * @param adc 回读 ADC 通道 / ADC channel used for readback.
 * @param min_voltage 最低电压，V / Lower test voltage in V.
 * @param max_voltage 最高电压，V / Upper test voltage in V.
 * @param tolerance_voltage 每次读数绝对误差上限，V / Absolute tolerance in V.
 * @param settle_ms 每次写入后等待时间 / Settle delay (ms).
 * @param iterations 完整升降轮数 / Number of up/down rounds.
 */
inline void TestDAC(DAC& dac, ADC& adc, float min_voltage, float max_voltage,
                    float tolerance_voltage, uint32_t settle_ms = 5,
                    uint32_t iterations = 100)
{
  const float mid =
      static_cast<float>((static_cast<double>(min_voltage) + max_voltage) / 2.0);
  TEST_ASSERT(std::isfinite(min_voltage) && std::isfinite(max_voltage) &&
              min_voltage < mid && mid < max_voltage &&
              std::isfinite(tolerance_voltage) && tolerance_voltage >= 0.0f &&
              2.0 * tolerance_voltage < static_cast<double>(mid) - min_voltage &&
              2.0 * tolerance_voltage < static_cast<double>(max_voltage) - mid &&
              iterations > 0 && settle_ms < UINT32_MAX / 2U);

  for (uint32_t round = 0; round < iterations; ++round)
    for (float v : {min_voltage, mid, max_voltage, mid, min_voltage})
    {
      TEST_ASSERT(dac.Write(v) == ErrorCode::OK);
      Thread::Sleep(settle_ms);
      TestADC(adc, v, tolerance_voltage, 1, 16);
    }
}
}  // namespace LibXR::Test
