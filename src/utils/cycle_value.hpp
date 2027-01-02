#pragma once

#include <cmath>
#include <type_traits>

#include "libxr_assert.hpp"
#include "libxr_def.hpp"

namespace LibXR
{

using DefaultScalar = LIBXR_DEFAULT_SCALAR;  ///< 默认标量类型 / Default scalar type.

/**
 * @brief `[0, 2π)` 周期角度封装 / Cyclic angle wrapper in `[0, 2π)`
 * @tparam Scalar 数值类型 / Numeric type
 */
template <typename Scalar = DefaultScalar>
class CycleValue
{
 public:
  /// @brief 拷贝构造 / Copy constructor
  CycleValue(const CycleValue&) = default;

  /// @brief 拷贝赋值 / Copy assignment
  CycleValue& operator=(const CycleValue&) = default;

  /// @brief 将有限角度归一化到 `[0, 2π)` / Normalize a finite angle into `[0, 2π)`
  /// @note Debug/开发构建下通过 `DEV_ASSERT(std::isfinite(value))` 拦截 `NaN`/`Inf`。
  ///       Guards against `NaN`/`Inf` with `DEV_ASSERT(std::isfinite(value))`.
  static Scalar Calculate(Scalar value)
  {
    DEV_ASSERT(std::isfinite(value));
    value = std::fmod(value, SCALAR_TWO_PI);
    if (value < Scalar(0))
    {
      value += SCALAR_TWO_PI;
    }
    return ClampBelowTwoPi(value);
  }

  /// @brief 按给定角度构造并归一化 / Construct and normalize from angle
  CycleValue(const Scalar& value) : value_(Calculate(value)) {}

  /// @brief 默认构造为 0 / Default-construct to 0
  constexpr CycleValue() noexcept : value_(Scalar(0)) {}

  /// @brief 加上标量角度 / Add scalar angle
  CycleValue operator+(const Scalar& value) const { return CycleValue(value + value_); }

  /// @brief 加上另一周期角度 / Add another `CycleValue`
  CycleValue operator+(const CycleValue& value) const noexcept
  {
    return CycleValue(NormalizedTag{}, WrapSumTwoPi(value_ + value.value_));
  }

  /// @brief 原地加标量角度 / Compound-add scalar angle
  CycleValue& operator+=(const Scalar& value)
  {
    value_ = Calculate(value + value_);
    return *this;
  }

  /// @brief 原地加另一周期角度 / Compound-add another `CycleValue`
  CycleValue& operator+=(const CycleValue& value) noexcept
  {
    value_ = WrapSumTwoPi(value_ + value.value_);
    return *this;
  }

  /// @brief 计算到标量角度的有向差值 `[-π, π)` / Signed difference to scalar in `[-π, π)`
  Scalar operator-(const Scalar& raw_value) const
  {
    return WrapSignedDiffPi(value_ - Calculate(raw_value));
  }

  /// @brief 计算到另一周期角度的有向差值 `[-π, π)` / Signed difference in `[-π, π)`
  Scalar operator-(const CycleValue& value) const noexcept
  {
    return WrapSignedDiffPi(value_ - value.value_);
  }

  /// @brief 原地减标量角度 / Compound-subtract scalar angle
  CycleValue& operator-=(const Scalar& value)
  {
    value_ = Calculate(value_ - value);
    return *this;
  }

  /// @brief 原地减另一周期角度 / Compound-subtract another `CycleValue`
  CycleValue& operator-=(const CycleValue& value) noexcept
  {
    value_ = WrapDiffTwoPi(value_ - value.value_);
    return *this;
  }

  /// @brief 取补角 `2π - value_`（保持 `[0, 2π)`） / Negate to `2π - value_` in `[0, 2π)`
  CycleValue operator-() const noexcept
  {
    return CycleValue(NormalizedTag{}, (value_ == Scalar(0))
                                           ? Scalar(0)
                                           : ClampBelowTwoPi(SCALAR_TWO_PI - value_));
  }

  /// @brief 隐式转换为标量 / Convert to scalar
  constexpr operator Scalar() const noexcept { return this->value_; }

  /**
   * @brief 赋值运算符重载，更新角度值并归一化。
   *        Overloaded assignment operator, updating and normalizing the angle value.
   *
   * @param value 需要赋值的新角度值。
   *              The new angle value to be assigned.
   * @return 返回自身的引用。
   *         Returns a reference to itself.
   */
  CycleValue& operator=(const Scalar& value)
  {
    value_ = Calculate(value);
    return *this;
  }

  /**
   * @brief 获取当前的角度值。
   *        Retrieves the current angle value.
   *
   * @return 角度值。
   *         The angle value.
   */
  constexpr Scalar Value() const noexcept { return value_; }

 private:
  struct NormalizedTag
  {
  };

  constexpr CycleValue(NormalizedTag, Scalar value) noexcept : value_(value) {}

  static constexpr Scalar ClampBelowTwoPi(Scalar ans) noexcept
  {
    return (ans >= SCALAR_TWO_PI) ? Scalar(0) : ans;
  }

  static constexpr Scalar WrapSumTwoPi(Scalar ans) noexcept
  {
    if (ans >= SCALAR_TWO_PI)
    {
      ans -= SCALAR_TWO_PI;
    }
    return ClampBelowTwoPi(ans);
  }

  static constexpr Scalar WrapDiffTwoPi(Scalar ans) noexcept
  {
    if (ans < Scalar(0))
    {
      ans += SCALAR_TWO_PI;
    }
    return ClampBelowTwoPi(ans);
  }

  static constexpr Scalar WrapSignedDiffPi(Scalar ans) noexcept
  {
    if (ans >= SCALAR_PI)
    {
      ans -= SCALAR_TWO_PI;
    }
    else if (ans < -SCALAR_PI)
    {
      ans += SCALAR_TWO_PI;
    }
    return (ans >= SCALAR_PI) ? -SCALAR_PI : ans;
  }

  // 常量按 Scalar 取值，float 实例不会被提升为 double 运算。
  // Constants in Scalar, so a float instance is not promoted to double arithmetic.
  static constexpr Scalar SCALAR_PI = static_cast<Scalar>(LibXR::PI);
  static constexpr Scalar SCALAR_TWO_PI = static_cast<Scalar>(LibXR::TWO_PI);

  Scalar value_;  ///< 存储的角度值 / The stored angle value.
};

static_assert(std::is_trivially_copyable_v<CycleValue<float>>);
static_assert(std::is_trivially_copyable_v<CycleValue<double>>);

}  // namespace LibXR
