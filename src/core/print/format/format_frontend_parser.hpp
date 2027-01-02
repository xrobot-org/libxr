#pragma once

/// brace 风格语法的源串解析辅助 / Source parser helpers for the brace-style grammar
/// 判断源字节是否为 ASCII 十进制数字 / Return whether source byte is ASCII decimal digit
[[nodiscard]] constexpr bool IsDigit(char ch) { return ch >= '0' && ch <= '9'; }

/// 判断源字符是否为合法 brace 对齐标记 / Return whether char is a valid brace align token
[[nodiscard]] constexpr bool IsAlign(char ch)
{
  return ch == '<' || ch == '>' || ch == '^';
}

/// 将 brace 对齐字符转换为前端枚举值 / Convert brace align token to frontend enum value
[[nodiscard]] constexpr Align ParseAlign(char ch)
{
  switch (ch)
  {
    case '<':
      return Align::LEFT;
    case '>':
      return Align::RIGHT;
    case '^':
      return Align::CENTER;
    default:
      return Align::NONE;
  }
}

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

/// 判断展示字符是否被 brace 前端支持 / Return whether presentation token is supported
[[nodiscard]] constexpr bool IsSupportedPresentation(char ch)
{
  switch (ch)
  {
    case 'd':
    case 'b':
    case 'B':
    case 'o':
    case 'x':
    case 'X':
    case 'c':
    case 's':
    case 'p':
    case 'f':
    case 'F':
    case 'e':
    case 'E':
    case 'g':
    case 'G':
      return true;
    default:
      return false;
  }
}

/// 解析十进制整数字段片段并检查溢出 / Parse decimal integer fragment with overflow check
template <typename UInt>
[[nodiscard]] consteval Error ParseUnsigned(std::string_view source, size_t& pos,
                                            UInt limit, UInt& value)
{
  static_assert(std::is_unsigned_v<UInt>);

  value = 0;
  if (pos >= source.size() || !IsDigit(source[pos]))
  {
    return Error::INVALID_SPECIFIER;
  }

  while (pos < source.size() && IsDigit(source[pos]))
  {
    auto digit = static_cast<UInt>(source[pos] - '0');
    if (value > static_cast<UInt>((limit - digit) / 10))
    {
      return Error::NUMBER_OVERFLOW;
    }
    value = static_cast<UInt>(value * 10 + digit);
    ++pos;
  }

  return Error::NONE;
}

/// brace 字段自动索引与手动索引状态 / Source-level auto vs manual brace indexing mode
struct IndexingState
{
  bool uses_manual = false;    ///< 正在使用手动编号 / manual field numbering is in use
  bool uses_auto = false;      ///< 正在使用自动编号 / automatic field numbering is in use
  size_t next_auto_index = 0;  ///< 下一个自动参数索引 / next automatic argument index
};

/// 解析 `:` 或 `}` 之前的字段头 / Parse field head before `:` or `}`
[[nodiscard]] consteval Error ParseFieldHead(std::string_view source, size_t& pos,
                                             IndexingState& indexing, ParsedField& field)
{
  if (pos >= source.size())
  {
    return Error::UNEXPECTED_END;
  }

  if (source[pos] == ':' || source[pos] == '}')
  {
    if (indexing.uses_manual)
    {
      return Error::MIXED_INDEXING;
    }

    indexing.uses_auto = true;
    field.arg_index = indexing.next_auto_index++;
    return Error::NONE;
  }

  if (!IsDigit(source[pos]))
  {
    return Error::INVALID_ARGUMENT_INDEX;
  }

  size_t index = 0;
  auto error = ParseUnsigned(source, pos, std::numeric_limits<size_t>::max(), index);
  if (error != Error::NONE)
  {
    return error;
  }

  if (indexing.uses_auto)
  {
    return Error::MIXED_INDEXING;
  }

  if (!Config::ENABLE_EXPLICIT_ARGUMENT_INDEXING)
  {
    return Error::MANUAL_INDEXING_DISABLED;
  }

  indexing.uses_manual = true;
  field.arg_index = index;
  return Error::NONE;
}

/// 解析 `:` 之后的可选 format-spec / Parse optional format-spec after `:`
[[nodiscard]] consteval Error ParseFormatSpec(std::string_view source, size_t& pos,
                                              ParsedField& field)
{
  if (pos >= source.size())
  {
    return Error::UNEXPECTED_END;
  }

  if (pos + 1 < source.size() && IsAlign(source[pos + 1]))
  {
    if (source[pos] == '{' || source[pos] == '}')
    {
      return Error::INVALID_SPECIFIER;
    }
    field.fill = source[pos];
    field.align = ParseAlign(source[pos + 1]);
    pos += 2;
  }
  else if (IsAlign(source[pos]))
  {
    field.align = ParseAlign(source[pos]);
    ++pos;
  }

  if (pos < source.size() &&
      (source[pos] == '+' || source[pos] == '-' || source[pos] == ' '))
  {
    if (source[pos] == '+')
    {
      field.force_sign = true;
    }
    else if (source[pos] == ' ')
    {
      field.space_sign = true;
    }
    // '-' is the default sign mode (negative values only); accepted for
    // fmt/std::format compatibility and produces the same output as omitting
    // the sign option entirely.
    ++pos;
  }

  if (pos < source.size() && source[pos] == '#')
  {
    if (!Config::ENABLE_ALTERNATE)
    {
      return Error::INVALID_SPECIFIER;
    }
    field.alternate = true;
    ++pos;
  }

  if (pos < source.size() && source[pos] == '0')
  {
    field.zero_pad = true;
    ++pos;
  }

  if (pos < source.size() && source[pos] == '{')
  {
    return Error::DYNAMIC_FIELD;
  }

  if (pos < source.size() && IsDigit(source[pos]))
  {
    if (!Config::ENABLE_WIDTH)
    {
      return Error::INVALID_SPECIFIER;
    }
    auto error =
        ParseUnsigned(source, pos, std::numeric_limits<uint8_t>::max(), field.width);
    if (error != Error::NONE)
    {
      return error;
    }
  }

  if (pos < source.size() && source[pos] == '.')
  {
    if (!Config::ENABLE_PRECISION)
    {
      return Error::INVALID_SPECIFIER;
    }

    ++pos;
    if (pos < source.size() && source[pos] == '{')
    {
      return Error::DYNAMIC_FIELD;
    }

    field.has_precision = true;
    auto error = ParseUnsigned(
        source, pos, static_cast<uint8_t>(std::numeric_limits<uint8_t>::max() - 1),
        field.precision);
    if (error != Error::NONE)
    {
      return error;
    }
  }

  if (pos < source.size() && source[pos] != '}')
  {
    field.presentation = source[pos++];
    if (!IsSupportedPresentation(field.presentation))
    {
      return Error::INVALID_PRESENTATION;
    }
  }

  return Error::NONE;
}

/// 解析从 `{` 到匹配 `}` 的完整 brace 字段 / Parse complete brace field from `{` to `}`
[[nodiscard]] consteval Error ParseField(std::string_view source, size_t& pos,
                                         IndexingState& indexing, ParsedField& field)
{
  ++pos;
  if (pos >= source.size())
  {
    return Error::UNEXPECTED_END;
  }

  auto error = ParseFieldHead(source, pos, indexing, field);
  if (error != Error::NONE)
  {
    return error;
  }

  if (pos < source.size() && source[pos] != ':' && source[pos] != '}')
  {
    return Error::INVALID_ARGUMENT_INDEX;
  }

  if (pos < source.size() && source[pos] == ':')
  {
    ++pos;
    error = ParseFormatSpec(source, pos, field);
    if (error != Error::NONE)
    {
      return error;
    }
  }

  if (pos >= source.size())
  {
    return Error::UNEXPECTED_END;
  }
  if (source[pos] != '}')
  {
    return Error::INVALID_SPECIFIER;
  }

  ++pos;
  return Error::NONE;
}
