/**
 * @file test_adc.hpp
 * @brief 已知输入电压下的 ADC 连续读数测试 / ADC sampling test at a known input voltage.
 */
#pragma once

#include <cmath>

#include "adc.hpp"
#include "test_assert.hpp"
#include "thread.hpp"

namespace LibXR::Test
{
/** @brief ADC 采样统计 / ADC sample statistics. */
struct ADCTestResult
{
  float minimum;  ///< 最小电压，V / Minimum voltage in V.
  float maximum;  ///< 最大电压，V / Maximum voltage in V.
  float average;  ///< 平均电压，V / Mean voltage in V.
};

/**
 * @brief 检查已知电压下的连续读数 / Check consecutive readings at a known voltage.
 * @param adc 已初始化的 ADC 通道 / Initialized ADC channel.
 * @param expected_voltage 预期电压，V / Expected voltage in V.
 * @param tolerance_voltage 每次读数的绝对误差上限，V / Absolute tolerance in V.
 * @param interval_ms 读取间隔，0 表示连续读取 / Delay between reads (ms).
 * @param samples 读取次数 / Number of readings.
 * @return 统计结果 / Statistics for these readings.
 */
inline ADCTestResult TestADC(ADC& adc, float expected_voltage, float tolerance_voltage,
                             uint32_t interval_ms = 1, uint32_t samples = 1000)
{
  TEST_ASSERT(std::isfinite(expected_voltage) && std::isfinite(tolerance_voltage) &&
              tolerance_voltage >= 0.0f && samples > 0 && interval_ms < UINT32_MAX / 2U);
  ADCTestResult result{};
  double sum = 0.0;
  for (uint32_t i = 0; i < samples; ++i)
  {
    const float v = adc.Read();
    TEST_ASSERT(std::isfinite(v) && std::fabs(static_cast<double>(v) -
                                              expected_voltage) <= tolerance_voltage);
    result.minimum = (i == 0 || v < result.minimum) ? v : result.minimum;
    result.maximum = (i == 0 || v > result.maximum) ? v : result.maximum;
    sum += v;
    if (interval_ms != 0 && i + 1U < samples) Thread::Sleep(interval_ms);
  }
  result.average = static_cast<float>(sum / samples);
  return result;
}
}  // namespace LibXR::Test
