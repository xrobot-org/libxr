/**
 * @file test_cycle_value.cpp
 * @brief CycleValue 周期归一化测试 / CycleValue normalization tests.
 *
 * 检查超出周期的初值，以及加、减和取负后的周期值。
 * Check an out-of-range initial value and cyclic results of addition, subtraction and
 * negation.
 */

#include <cmath>
#include <type_traits>

#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic push
#pragma GCC diagnostic error "-Wdouble-promotion"
#endif
#include "cycle_value.hpp"
#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic pop
#endif
#include "libxr_def.hpp"
#include "test.hpp"
#include "test_assert.hpp"

namespace
{
#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic push
#pragma GCC diagnostic error "-Wdouble-promotion"
#endif
void CheckCycleValueFloat()
{
  using LibXR::CycleValue;
  static_assert(std::is_trivially_copyable_v<CycleValue<float>>);
  constexpr CycleValue<float> ZERO_CONST;
  static_assert(ZERO_CONST.Value() == 0.0f);
  constexpr float PI_F = static_cast<float>(LibXR::PI);
  constexpr float TWO_PI_F = static_cast<float>(LibXR::TWO_PI);

  CycleValue<float> sub_tiny(0.0f), sum_ip(5.0f);
  sub_tiny -= CycleValue<float>(1e-9f);
  sum_ip += CycleValue<float>(3.0f);
  const float sum_v = (CycleValue<float>(5.0f) + CycleValue<float>(3.0f)).Value();
  TEST_ASSERT(CycleValue<float>(TWO_PI_F).Value() == 0.0f &&
              CycleValue<float>(-1e-9f).Value() == 0.0f && sub_tiny.Value() == 0.0f &&
              (-CycleValue<float>(1e-9f)).Value() == 0.0f &&
              (-CycleValue<float>(0.0f)).Value() == 0.0f && sum_v >= 0.0f &&
              sum_v < TWO_PI_F && sum_ip.Value() == sum_v &&
              (CycleValue<float>(PI_F) - CycleValue<float>(0.0f)) == -PI_F &&
              (CycleValue<float>(0.0f) - CycleValue<float>(PI_F)) == -PI_F);
}
#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic pop
#endif
}  // namespace

void test_cycle_value()
{
  using LibXR::CycleValue;
  CycleValue<> val(4 * LibXR::PI + LibXR::PI / 2);
  TEST_ASSERT(Equal(static_cast<double>(val), LibXR::PI / 2));

  val += LibXR::PI;
  TEST_ASSERT(Equal(static_cast<double>(val), 3 * LibXR::PI / 2));

  TEST_ASSERT(Equal(static_cast<double>(CycleValue<>(val - 0.0)), 3 * LibXR::PI / 2));

  val -= LibXR::PI;
  TEST_ASSERT(Equal(static_cast<double>(val), LibXR::PI / 2));

  auto neg = -val;
  TEST_ASSERT(Equal(static_cast<double>(neg), LibXR::TWO_PI - LibXR::PI / 2));
  UNUSED(neg);

  CheckCycleValueFloat();

  // float 实例：归一化和差值与 double 参考相差不超过 float 精度。
  // float instance: wrap and difference match a double reference within float precision.
  for (int k = -40; k <= 40; ++k)
  {
    const float raw = 0.37f * static_cast<float>(k);
    const double raw_d = static_cast<double>(raw);
    const double ref_wrap = raw_d - LibXR::TWO_PI * std::floor(raw_d / LibXR::TWO_PI);
    const double ref_diff =
        -raw_d - LibXR::TWO_PI * std::floor((LibXR::PI - raw_d) / LibXR::TWO_PI);

    const float wrap = CycleValue<float>(raw);
    const float diff = CycleValue<float>(0.0f) - raw;
    TEST_ASSERT(wrap >= 0.0f && wrap < static_cast<float>(LibXR::TWO_PI));
    TEST_ASSERT(std::abs(static_cast<double>(wrap) - ref_wrap) < 1e-5);
    TEST_ASSERT(diff >= -static_cast<float>(LibXR::PI) &&
                diff < static_cast<float>(LibXR::PI));
    TEST_ASSERT(std::abs(static_cast<double>(diff) - ref_diff) < 1e-5);
  }
}
