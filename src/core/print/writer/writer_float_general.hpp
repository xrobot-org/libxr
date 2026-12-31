#pragma once

// 浮点定点、科学计数法与通用格式文本辅助 / Float, scientific, and general text helpers

// 按科学计数法写入局部文本缓冲区 / Format float in scientific notation into local buffer
template <typename Float>
bool Writer::FormatScientificText(Float value, uint8_t precision, bool alternate,
                                  bool upper_case, char* out, size_t& out_size)
{
  auto rounded = RoundScientificDigits(value, precision);
  Float rounded_digits = rounded.digits;
  Float digit_scale = rounded.scale;

  out_size = 0;
  if (!AppendBufferChar(
          out, FLOAT_BUFFER_CAPACITY, out_size,
          static_cast<char>('0' + ExtractDigit(rounded_digits, digit_scale))))
  {
    return false;
  }

  if (precision != 0 || alternate)
  {
    if (!AppendBufferChar(out, FLOAT_BUFFER_CAPACITY, out_size, '.'))
    {
      return false;
    }
  }

  digit_scale /= 10;
  for (uint8_t i = 0; i < precision; ++i)
  {
    if (!AppendBufferChar(
            out, FLOAT_BUFFER_CAPACITY, out_size,
            static_cast<char>('0' + ExtractDigit(rounded_digits, digit_scale))))
    {
      return false;
    }
    digit_scale /= 10;
  }

  return AppendExponentText(out, out_size, rounded.exponent, upper_case);
}

// 按运行期浮点语义格式化到局部文本缓冲区 / Format runtime float semantic into local
// buffer
template <typename Float>
bool Writer::FormatFloatText(FormatType type, const Spec& spec, Float value, char* out,
                             size_t& out_size)
{
  out_size = 0;

  if (std::isnan(value))
  {
    return AppendBufferText(out, FLOAT_BUFFER_CAPACITY, out_size,
                            spec.UpperCase() ? "NAN" : "nan");
  }
  if (std::isinf(value))
  {
    return AppendBufferText(out, FLOAT_BUFFER_CAPACITY, out_size,
                            spec.UpperCase() ? "INF" : "inf");
  }

  uint8_t precision = spec.HasPrecision() ? spec.precision : DefaultFloatPrecision();
  switch (type)
  {
    case FormatType::FLOAT_FIXED:
    case FormatType::DOUBLE_FIXED:
    case FormatType::LONG_DOUBLE_FIXED:
      if (ExceedsFixedIntegerDigits(value, precision))
      {
        return false;
      }
      return FormatFixedText(value, precision, spec.Alternate(), out, out_size);
    case FormatType::FLOAT_SCIENTIFIC:
    case FormatType::DOUBLE_SCIENTIFIC:
    case FormatType::LONG_DOUBLE_SCIENTIFIC:
      return FormatScientificText(value, precision, spec.Alternate(), spec.UpperCase(),
                                  out, out_size);
    case FormatType::FLOAT_GENERAL:
    case FormatType::DOUBLE_GENERAL:
    case FormatType::LONG_DOUBLE_GENERAL:
    {
      uint8_t significant = precision == 0 ? 1 : precision;
      // TODO(perf): RoundScientificDigits is called here only to read .exponent,
      // and then called again inside FormatScientificText. A future refactor can
      // add an overload that accepts a pre-computed ScientificDigits to avoid
      // the redundant calculation.
      int exponent =
          RoundScientificDigits(value, static_cast<uint8_t>(significant - 1)).exponent;
      if (exponent < -4 || exponent >= significant)
      {
        if (!FormatScientificText(value, static_cast<uint8_t>(significant - 1),
                                  spec.Alternate(), spec.UpperCase(), out, out_size))
        {
          return false;
        }
      }
      else
      {
        int fractional_precision = static_cast<int>(significant) - (exponent + 1);
        if (fractional_precision < 0)
        {
          fractional_precision = 0;
        }
        if (ExceedsFixedIntegerDigits(value, static_cast<uint8_t>(fractional_precision)))
        {
          return false;
        }
        if (!FormatFixedText(value, static_cast<uint8_t>(fractional_precision),
                             spec.Alternate(), out, out_size))
        {
          return false;
        }
      }

      if (!spec.Alternate())
      {
        out_size = TrimGeneralText(out, out_size);
      }
      return true;
    }
    default:
      return false;
  }
}
