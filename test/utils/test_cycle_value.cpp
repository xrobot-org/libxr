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

#include "cycle_value.hpp"
#include "libxr_def.hpp"
#include "test.hpp"
#include "test_assert.hpp"

void test_cycle_value()
{
  using LibXR::CycleValue;
  static_assert(std::is_trivially_copyable_v<CycleValue<float>>);
  constexpr CycleValue<float> ZERO_CONST;
  static_assert(ZERO_CONST.Value() == 0.0f);

  constexpr float PI_F = static_cast<float>(LibXR::PI);
  constexpr float TWO_PI_F = static_cast<float>(LibXR::TWO_PI);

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

  // float 实例按 float 的 2π 归一化（含微小负值与补角舍入到 2π 的边界）。
  // A float instance wraps with the float value of 2π (including tiny negatives and
  // negations whose result rounds up to 2π).
  TEST_ASSERT(CycleValue<float>(TWO_PI_F).Value() == 0.0f);
  TEST_ASSERT(CycleValue<float>(-1e-9f).Value() == 0.0f);
  TEST_ASSERT(CycleValue<float>(-1e-9f).Value() < TWO_PI_F);

  CycleValue<float> sub_tiny(0.0f);
  sub_tiny -= CycleValue<float>(1e-9f);
  TEST_ASSERT(sub_tiny.Value() == 0.0f && sub_tiny.Value() < TWO_PI_F);

  const auto neg_tiny = -CycleValue<float>(1e-9f);
  TEST_ASSERT(neg_tiny.Value() == 0.0f && neg_tiny.Value() < TWO_PI_F);
  TEST_ASSERT((-CycleValue<float>(0.0f)).Value() == 0.0f);

  // CycleValue 间单步加减与 [-π, π) 半开区间边界。
  // Single-step CycleValue arithmetic and [-π, π) half-open bounds.
  const CycleValue<float> a(5.0f), b(3.0f);
  const CycleValue<float> sum_ab = a + b;
  CycleValue<float> sum_ip = a;
  sum_ip += b;
  TEST_ASSERT(sum_ab.Value() >= 0.0f && sum_ab.Value() < TWO_PI_F);
  TEST_ASSERT(sum_ip.Value() == sum_ab.Value());
  TEST_ASSERT((CycleValue<float>(PI_F) - CycleValue<float>(0.0f)) == -PI_F);
  TEST_ASSERT((CycleValue<float>(0.0f) - CycleValue<float>(PI_F)) == -PI_F);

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
    TEST_ASSERT(wrap >= 0.0f && wrap < TWO_PI_F);
    TEST_ASSERT(std::abs(static_cast<double>(wrap) - ref_wrap) < 1e-5);
    TEST_ASSERT(diff >= -PI_F && diff < PI_F);
    TEST_ASSERT(std::abs(static_cast<double>(diff) - ref_diff) < 1e-5);
  }
}
