#pragma once

#include <cmath>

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
  /// @brief 拷贝赋值 / Copy assignment
  CycleValue& operator=(const CycleValue&) = default;

  /// @brief 将角度归一化到 `[0, 2π)` / Normalize angle into `[0, 2π)`
  static constexpr Scalar Calculate(Scalar value)
  {
    value = std::fmod(value, SCALAR_TWO_PI);
    if (value < 0)
    {
      value += SCALAR_TWO_PI;
    }
    return value;
  }

  /// @brief 按给定角度构造并归一化 / Construct and normalize from angle
  CycleValue(const Scalar& value) : value_(Calculate(value)) {}

  /// @brief 拷贝构造并确保范围合法 / Copy-construct and clamp into `[0, 2π)`
  CycleValue(const CycleValue& value) : value_(value.value_)
  {
    while (value_ >= SCALAR_TWO_PI)
    {
      value_ -= SCALAR_TWO_PI;
    }

    while (value_ < 0)
    {
      value_ += SCALAR_TWO_PI;
    }
  }

  /// @brief 默认构造为 0 / Default-construct to 0
  CycleValue() : value_(0.0f) {}

  /// @brief 加上标量角度 / Add scalar angle
  CycleValue operator+(const Scalar& value) const { return CycleValue(value + value_); }

  /// @brief 加上另一周期角度 / Add another `CycleValue`
  CycleValue operator+(const CycleValue& value) const
  {
    return CycleValue(value.value_ + value_);
  }

  /// @brief 原地加标量角度 / Compound-add scalar angle
  CycleValue& operator+=(const Scalar& value)
  {
    value_ = Calculate(value + value_);
    return *this;
  }

  /// @brief 原地加另一周期角度 / Compound-add another `CycleValue`
  CycleValue& operator+=(const CycleValue& value)
  {
    Scalar ans = value.value_ + value_;
    while (ans >= SCALAR_TWO_PI)
    {
      ans -= SCALAR_TWO_PI;
    }

    while (ans < 0)
    {
      ans += SCALAR_TWO_PI;
    }

    value_ = ans;
    return *this;
  }

  /// @brief 计算到标量角度的有向差值 `[-π, π)` / Signed difference to scalar in `[-π, π)`
  Scalar operator-(const Scalar& raw_value) const
  {
    Scalar value = Calculate(raw_value);
    Scalar ans = value_ - value;
    while (ans >= SCALAR_PI)
    {
      ans -= SCALAR_TWO_PI;
    }

    while (ans < -SCALAR_PI)
    {
      ans += SCALAR_TWO_PI;
    }

    return ans;
  }

  /// @brief 计算到另一周期角度的有向差值 `[-π, π)` / Signed difference in `[-π, π)`
  Scalar operator-(const CycleValue& value) const
  {
    Scalar ans = value_ - value.value_;
    while (ans >= SCALAR_PI)
    {
      ans -= SCALAR_TWO_PI;
    }

    while (ans < -SCALAR_PI)
    {
      ans += SCALAR_TWO_PI;
    }

    return ans;
  }

  /// @brief 原地减标量角度 / Compound-subtract scalar angle
  CycleValue& operator-=(const Scalar& value)
  {
    value_ = Calculate(value_ - value);
    return *this;
  }

  /// @brief 原地减另一周期角度 / Compound-subtract another `CycleValue`
  CycleValue& operator-=(const CycleValue& value)
  {
    Scalar ans = value_ - value.value_;
    while (ans >= SCALAR_TWO_PI)
    {
      ans -= SCALAR_TWO_PI;
    }

    while (ans < 0)
    {
      ans += SCALAR_TWO_PI;
    }

    value_ = ans;
    return *this;
  }

  /// @brief 取补角 `2π - value_` / Negate to `2π - value_`
  CycleValue operator-() const { return CycleValue(SCALAR_TWO_PI - value_); }

  /// @brief 隐式转换为标量 / Convert to scalar
  operator Scalar() const { return this->value_; }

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
  Scalar Value() const { return value_; }

 private:
  // 常量按 Scalar 取值，float 实例不会被提升为 double 运算。
  // Constants in Scalar, so a float instance is not promoted to double arithmetic.
  static constexpr Scalar SCALAR_PI = static_cast<Scalar>(LibXR::PI);
  static constexpr Scalar SCALAR_TWO_PI = static_cast<Scalar>(LibXR::TWO_PI);

  Scalar value_;  ///< 存储的角度值 / The stored angle value.
};

}  // namespace LibXR
