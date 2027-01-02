#pragma once

// 定点精度浮点格式化辅助 / Fixed-precision float formatting helpers

// 将通用定点浮点结果写入局部文本缓冲区 / Format generic fixed-point float into local
// buffer
template <typename Float>
bool Writer::FormatFixedText(Float value, uint8_t precision, bool alternate, char* out,
                             size_t& out_size)
{
  Float rounded = RoundDecimal(value, precision);
  if (!std::isfinite(rounded))
  {
    return false;
  }
  auto normalized = NormalizeDecimal(rounded);
  int integer_exponent = (rounded == 0) ? 0 : normalized.exponent;
  int start_pos = (integer_exponent > 0) ? integer_exponent : 0;
  Float scale = Power10<Float>(start_pos);

  out_size = 0;
  for (int pos = start_pos; pos >= 0; --pos)
  {
    if (!AppendBufferChar(out, FLOAT_BUFFER_CAPACITY, out_size,
                          static_cast<char>('0' + ExtractDigit(rounded, scale))))
    {
      return false;
    }
    scale /= 10;
  }

  if (precision != 0 || alternate)
  {
    if (!AppendBufferChar(out, FLOAT_BUFFER_CAPACITY, out_size, '.'))
    {
      return false;
    }
  }

  for (uint8_t i = 0; i < precision; ++i)
  {
    if (!AppendBufferChar(out, FLOAT_BUFFER_CAPACITY, out_size,
                          static_cast<char>('0' + ExtractDigit(rounded, scale))))
    {
      return false;
    }
    scale /= 10;
  }

  return true;
}
