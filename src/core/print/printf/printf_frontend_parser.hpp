#pragma once

#include "printf_frontend_parse_util.hpp"

/// 单个 printf 转换体的源级解析器 / Source parser for one printf conversion body

/// 解析转换项前导的标志位簇 / Parse leading flag cluster of one conversion
[[nodiscard]] consteval Error ParseFlags(std::string_view source, size_t& pos,
                                         Conversion& conversion)
{
  while (pos < source.size())
  {
    switch (source[pos])
    {
      case '-':
        conversion.left_align = true;
        break;
      case '+':
        conversion.force_sign = true;
        break;
      case ' ':
        conversion.space_sign = true;
        break;
      case '#':
        if (!Config::ENABLE_ALTERNATE)
        {
          return Error::INVALID_SPECIFIER;
        }
        conversion.alternate = true;
        break;
      case '0':
        conversion.zero_pad = true;
        break;
      default:
        return Error::NONE;
    }
    ++pos;
  }

  return Error::NONE;
}

/// 解析可选常量宽度字段 / Parse optional constant width field
[[nodiscard]] consteval Error ParseWidth(std::string_view source, size_t& pos,
                                         Conversion& conversion)
{
  if (pos < source.size() && source[pos] == '*')
  {
    return Error::DYNAMIC_FIELD;
  }

  if (!Config::ENABLE_WIDTH && pos < source.size() && IsDigit(source[pos]))
  {
    return Error::INVALID_SPECIFIER;
  }

  return ParseByte(source, pos, std::numeric_limits<uint8_t>::max(), conversion.width);
}

/// 解析可选常量精度字段 / Parse optional constant precision field
[[nodiscard]] consteval Error ParsePrecision(std::string_view source, size_t& pos,
                                             Conversion& conversion)
{
  if (pos >= source.size() || source[pos] != '.')
  {
    return Error::NONE;
  }

  if (!Config::ENABLE_PRECISION)
  {
    return Error::INVALID_SPECIFIER;
  }

  ++pos;
  if (pos < source.size() && source[pos] == '*')
  {
    return Error::DYNAMIC_FIELD;
  }

  if (pos < source.size() && IsDigit(source[pos]))
  {
    conversion.has_precision = true;
    return ParseByte(source, pos,
                     static_cast<uint8_t>(std::numeric_limits<uint8_t>::max() - 1),
                     conversion.precision);
  }

  conversion.has_precision = true;
  conversion.precision = 0;
  return Error::NONE;
}

/// 解析可选长度修饰符序列 / Parse optional length modifier sequence
consteval void ParseLength(std::string_view source, size_t& pos, Conversion& conversion)
{
  if (pos >= source.size())
  {
    return;
  }

  char token = source[pos];
  if (token == 'h' || token == 'l')
  {
    ++pos;
    conversion.length = (token == 'h') ? Length::SHORT : Length::LONG;
    if (pos < source.size() && source[pos] == token)
    {
      conversion.length = (token == 'h') ? Length::CHAR : Length::LONG_LONG;
      ++pos;
    }
    return;
  }

  switch (token)
  {
    case 'j':
      conversion.length = Length::INTMAX;
      ++pos;
      return;
    case 'z':
      conversion.length = Length::SIZE;
      ++pos;
      return;
    case 't':
      conversion.length = Length::PTR_DIFF;
      ++pos;
      return;
    case 'L':
      conversion.length = Length::LONG_DOUBLE;
      ++pos;
      return;
    default:
      return;
  }
}

/// 解析并校验最终转换说明符字符 / Parse and validate final conversion specifier token
[[nodiscard]] consteval Error ParseSpecifier(std::string_view source, size_t& pos,
                                             Conversion& conversion)
{
  if (pos >= source.size())
  {
    return Error::UNEXPECTED_END;
  }

  auto descriptor = FieldSelection::LookupSpecifier(source[pos]);
  if (descriptor.type == ValueKind::NONE)
  {
    return Error::INVALID_SPECIFIER;
  }
  if (!FieldSelection::LengthAllowed(descriptor.length_policy, conversion.length))
  {
    return Error::INVALID_LENGTH;
  }
  if (!FieldSelection::TypeEnabled(descriptor.gate, conversion.length))
  {
    return Error::INVALID_SPECIFIER;
  }

  conversion.type = descriptor.type;
  conversion.upper_case = conversion.upper_case || descriptor.upper_case;
  ++pos;
  return Error::NONE;
}

/// 在前导 `%` 之后解析完整 printf 转换项 / Parse complete printf conversion after `%`
[[nodiscard]] consteval Error Parse(std::string_view source, size_t& pos,
                                    IndexingState& indexing, Conversion& conversion)
{
  ++pos;
  if (pos >= source.size())
  {
    return Error::UNEXPECTED_END;
  }

  auto error = ParseArgumentIndex(source, pos, indexing, conversion);
  if (error != Error::NONE)
  {
    return error;
  }

  error = ParseFlags(source, pos, conversion);
  if (error != Error::NONE)
  {
    return error;
  }

  error = ParseWidth(source, pos, conversion);
  if (error != Error::NONE)
  {
    return error;
  }

  error = ParsePrecision(source, pos, conversion);
  if (error != Error::NONE)
  {
    return error;
  }

  ParseLength(source, pos, conversion);
  error = ParseSpecifier(source, pos, conversion);
  if (error != Error::NONE)
  {
    return error;
  }

  error = FieldSelection::ValidateConversion(conversion);
  if (error != Error::NONE)
  {
    return error;
  }

  if (!conversion.positional)
  {
    if (indexing.uses_positional)
    {
      return Error::MIXED_INDEXING;
    }

    indexing.uses_sequential = true;
    conversion.arg_index = indexing.next_index++;
  }

  return Error::NONE;
}
