#pragma once

// 浮点运行期后端的功能开关判断与有界文本缓冲辅助 / Runtime float-backend gates and
// bounded buffer helpers

// 判断运行期浮点语义是否走共享文本后端 / Return whether runtime float semantic uses
// shared text backend
constexpr bool Writer::UsesFloatTextBackend(FormatType type)
{
  switch (type)
  {
    case FormatType::FLOAT_SCIENTIFIC:
    case FormatType::DOUBLE_SCIENTIFIC:
    case FormatType::LONG_DOUBLE_SCIENTIFIC:
    case FormatType::FLOAT_GENERAL:
    case FormatType::DOUBLE_GENERAL:
    case FormatType::LONG_DOUBLE_GENERAL:
    case FormatType::FLOAT_FIXED:
    case FormatType::DOUBLE_FIXED:
    case FormatType::LONG_DOUBLE_FIXED:
      return true;
    default:
      return false;
  }
}

// 判断运行期浮点语义是否在当前配置下启用 / Return whether runtime float semantic is
// enabled
constexpr bool Writer::FloatEnabled(FormatType type)
{
  switch (type)
  {
    case FormatType::FLOAT_FIXED:
      return Config::ENABLE_FLOAT_FIXED;
    case FormatType::FLOAT_SCIENTIFIC:
      return Config::ENABLE_FLOAT_SCIENTIFIC;
    case FormatType::FLOAT_GENERAL:
      return Config::ENABLE_FLOAT_GENERAL;
    case FormatType::DOUBLE_FIXED:
      return Config::ENABLE_FLOAT_DOUBLE && Config::ENABLE_FLOAT_FIXED;
    case FormatType::DOUBLE_SCIENTIFIC:
      return Config::ENABLE_FLOAT_DOUBLE && Config::ENABLE_FLOAT_SCIENTIFIC;
    case FormatType::DOUBLE_GENERAL:
      return Config::ENABLE_FLOAT_DOUBLE && Config::ENABLE_FLOAT_GENERAL;
    case FormatType::LONG_DOUBLE_FIXED:
      return Config::ENABLE_FLOAT_LONG_DOUBLE && Config::ENABLE_FLOAT_FIXED;
    case FormatType::LONG_DOUBLE_SCIENTIFIC:
      return Config::ENABLE_FLOAT_LONG_DOUBLE && Config::ENABLE_FLOAT_SCIENTIFIC;
    case FormatType::LONG_DOUBLE_GENERAL:
      return Config::ENABLE_FLOAT_LONG_DOUBLE && Config::ENABLE_FLOAT_GENERAL;
    default:
      return false;
  }
}

// 返回未显式指定精度时的默认浮点精度 / Return default float precision when unspecified
constexpr uint8_t Writer::DefaultFloatPrecision()
{
  return Config::MAX_FLOAT_PRECISION < 6 ? Config::MAX_FLOAT_PRECISION : 6;
}

// 判断定点浮点输出的整数位数是否超出配置上限 / Return whether fixed float integer digits
// exceed limit
template <typename Float>
bool Writer::ExceedsFixedIntegerDigits(Float value, uint8_t precision)
{
  if (!std::isfinite(value))
  {
    return false;
  }

  Float rounded = RoundDecimal(value, precision);
  if (!std::isfinite(rounded))
  {
    // RoundDecimal returns +infinity when value * 10^precision overflows.
    // Treat this as exceeding the integer digit limit.
    return true;
  }
  if (rounded == 0)
  {
    return 1 > Config::MAX_FLOAT_INTEGER_DIGITS;
  }

  auto normalized = NormalizeDecimal(rounded);
  size_t integer_digits =
      (normalized.exponent >= 0) ? static_cast<size_t>(normalized.exponent) + 1U : 1U;
  return integer_digits > Config::MAX_FLOAT_INTEGER_DIGITS;
}

// 向局部有界缓冲追加一个字符，成功时推进 size / Append one char into bounded buffer,
// advancing size
