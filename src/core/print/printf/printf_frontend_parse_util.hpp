#pragma once

/// 源级位置参数或顺序参数索引状态 / Source-level positional or sequential indexing state
struct IndexingState
{
  bool uses_positional =
      false;  ///< 至少有一个转换使用了 n$ 语法 / at least one conversion used n$ syntax
  bool uses_sequential = false;  ///< 至少有一个转换使用了隐式顺序参数
                                 ///< at least one conversion used implicit sequential
                                 ///< order
  size_t next_index = 0;         ///< 下一个顺序参数索引 / next sequential argument index
};

/// 判断源字节是否为 ASCII 十进制数字 / Return whether source byte is ASCII decimal digit
[[nodiscard]] constexpr bool IsDigit(char ch) { return ch >= '0' && ch <= '9'; }

/// 判断源字符串在终止前是否包含嵌入式 NUL / Return whether source contains embedded NUL
[[nodiscard]] constexpr bool HasEmbeddedNul(std::string_view source)
{
  for (char ch : source)
  {
    if (ch == '\0')
    {
      return true;
    }
  }
  return false;
}

/**
 * @brief 解析可选的前导 n$ 位置参数选择器 / Parse optional leading n$ positional selector
 * @note 仅当数字后紧跟 '$' 时才消费，普通宽度数字（如 %05d）保留给宽度解析 / Only
 * consumes digits followed by '$'; width digits such as %05d stay for width parsing
 */
[[nodiscard]] consteval Error ParseArgumentIndex(std::string_view source, size_t& pos,
                                                 IndexingState& indexing,
                                                 Conversion& conversion)
{
  if (pos >= source.size() || !IsDigit(source[pos]))
  {
    return Error::NONE;
  }

  size_t probe = pos;
  size_t index = 0;
  while (probe < source.size() && IsDigit(source[probe]))
  {
    auto digit = static_cast<size_t>(source[probe] - '0');
    if (index > (std::numeric_limits<size_t>::max() - digit) / 10)
    {
      return Error::NUMBER_OVERFLOW;
    }

    index = index * 10 + digit;
    ++probe;
  }

  if (probe >= source.size() || source[probe] != '$')
  {
    return Error::NONE;
  }

  if (!Config::ENABLE_EXPLICIT_ARGUMENT_INDEXING)
  {
    return Error::POSITIONAL_ARGUMENT_DISABLED;
  }

  if (index == 0)
  {
    return Error::INVALID_ARGUMENT_INDEX;
  }
  if (indexing.uses_sequential)
  {
    return Error::MIXED_INDEXING;
  }

  indexing.uses_positional = true;
  conversion.positional = true;
  conversion.arg_index = index - 1;
  pos = probe + 1;
  return Error::NONE;
}

/// 解析字节宽度的十进制整数字段并检查溢出 / Parse byte-sized decimal integer fragment
/// with overflow check
[[nodiscard]] consteval Error ParseByte(std::string_view source, size_t& pos,
                                        uint8_t limit, uint8_t& value)
{
  value = 0;
  if (pos >= source.size() || !IsDigit(source[pos]))
  {
    return Error::NONE;
  }

  while (pos < source.size() && IsDigit(source[pos]))
  {
    auto digit = static_cast<uint8_t>(source[pos] - '0');
    if (value > static_cast<uint8_t>((limit - digit) / 10))
    {
      return Error::NUMBER_OVERFLOW;
    }

    value = static_cast<uint8_t>(value * 10 + digit);
    ++pos;
  }

  return Error::NONE;
}
