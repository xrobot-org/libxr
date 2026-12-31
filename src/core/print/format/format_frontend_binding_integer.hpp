#pragma once

/// brace 前端 bool/整数/字符/字符串/指针字段辅助 / Brace-frontend non-float field helpers
namespace ArgumentResolution
{

/// 针对整数类参数解析 brace 字段 / Resolve parsed brace field for an integer-like
/// argument
[[nodiscard]] consteval ResolvedField ResolveIntegerField(const ParsedField& parsed,
                                                          bool signed_decimal,
                                                          bool uses_64bit_storage)
{
  if (!Config::ENABLE_INTEGER)
  {
    return ResolvedField{.error = Error::ARGUMENT_TYPE_MISMATCH};
  }
  if (uses_64bit_storage && !Config::ENABLE_INTEGER_64BIT)
  {
    return ResolvedField{.error = Error::ARGUMENT_TYPE_MISMATCH};
  }

  if (parsed.has_precision)
  {
    return ResolvedField{.error = Error::ARGUMENT_TYPE_MISMATCH};
  }

  if (parsed.presentation == 'c')
  {
    if (parsed.alternate || HasSignOption(parsed) || parsed.zero_pad)
    {
      return ResolvedField{.error = Error::ARGUMENT_TYPE_MISMATCH};
    }
    return ResolvedField{
        .field = MakeField(parsed, FormatType::CHARACTER, FormatPackKind::CHARACTER)};
  }

  if (IsDefaultOr(parsed.presentation, 'd'))
  {
    if (parsed.alternate)
    {
      return ResolvedField{.error = Error::ARGUMENT_TYPE_MISMATCH};
    }
    if (!signed_decimal && HasSignOption(parsed))
    {
      return ResolvedField{.error = Error::ARGUMENT_TYPE_MISMATCH};
    }

    if (signed_decimal)
    {
      return ResolvedField{
          .field = MakeField(
              parsed, uses_64bit_storage ? FormatType::SIGNED64 : FormatType::SIGNED32,
              uses_64bit_storage ? FormatPackKind::I64 : FormatPackKind::I32)};
    }

    return ResolvedField{
        .field = MakeField(
            parsed, uses_64bit_storage ? FormatType::UNSIGNED64 : FormatType::UNSIGNED32,
            uses_64bit_storage ? FormatPackKind::U64 : FormatPackKind::U32)};
  }

  if (!Config::ENABLE_INTEGER_BASE8_16 || HasSignOption(parsed))
  {
    return ResolvedField{.error = Error::ARGUMENT_TYPE_MISMATCH};
  }

  switch (parsed.presentation)
  {
    case 'b':
      return ResolvedField{
          .field = MakeField(
              parsed, uses_64bit_storage ? FormatType::BINARY64 : FormatType::BINARY32,
              uses_64bit_storage ? FormatPackKind::U64 : FormatPackKind::U32)};
    case 'B':
      return ResolvedField{
          .field = MakeField(
              parsed, uses_64bit_storage ? FormatType::BINARY64 : FormatType::BINARY32,
              uses_64bit_storage ? FormatPackKind::U64 : FormatPackKind::U32, true)};
    case 'o':
      return ResolvedField{
          .field = MakeField(
              parsed, uses_64bit_storage ? FormatType::OCTAL64 : FormatType::OCTAL32,
              uses_64bit_storage ? FormatPackKind::U64 : FormatPackKind::U32)};
    case 'x':
      return ResolvedField{
          .field = MakeField(
              parsed,
              uses_64bit_storage ? FormatType::HEX_LOWER64 : FormatType::HEX_LOWER32,
              uses_64bit_storage ? FormatPackKind::U64 : FormatPackKind::U32)};
    case 'X':
      return ResolvedField{
          .field = MakeField(
              parsed,
              uses_64bit_storage ? FormatType::HEX_UPPER64 : FormatType::HEX_UPPER32,
              uses_64bit_storage ? FormatPackKind::U64 : FormatPackKind::U32, true)};
    default:
      return ResolvedField{.error = Error::ARGUMENT_TYPE_MISMATCH};
  }
}

/// 针对 bool 参数解析 brace 字段 / Resolve parsed brace field for a bool argument
[[nodiscard]] consteval ResolvedField ResolveBoolField(const ParsedField& parsed)
{
  if (parsed.presentation == 0)
  {
    return ResolvedField{.error = Error::ARGUMENT_TYPE_MISMATCH};
  }
  return ResolveIntegerField(parsed, false, false);
}

/// 针对字符参数解析 brace 字段 / Resolve parsed brace field for a character argument
[[nodiscard]] consteval ResolvedField ResolveCharacterField(const ParsedField& parsed)
{
  if (parsed.presentation != 0 && parsed.presentation != 'c')
  {
    return ResolvedField{.error = Error::ARGUMENT_TYPE_MISMATCH};
  }
  if (parsed.alternate || HasSignOption(parsed) || parsed.zero_pad ||
      parsed.has_precision)
  {
    return ResolvedField{.error = Error::ARGUMENT_TYPE_MISMATCH};
  }
  if (!Config::ENABLE_TEXT)
  {
    return ResolvedField{.error = Error::ARGUMENT_TYPE_MISMATCH};
  }

  ParsedField adjusted = parsed;
  if (adjusted.align == Align::NONE)
  {
    adjusted.align = Align::LEFT;
  }

  return ResolvedField{
      .field = MakeField(adjusted, FormatType::CHARACTER, FormatPackKind::CHARACTER)};
}

/// 针对字符串类参数解析 brace 字段 / Resolve parsed brace field for a string-like
/// argument
[[nodiscard]] consteval ResolvedField ResolveStringField(const ParsedField& parsed)
{
  if (parsed.presentation != 0 && parsed.presentation != 's')
  {
    return ResolvedField{.error = Error::ARGUMENT_TYPE_MISMATCH};
  }
  if (parsed.alternate || HasSignOption(parsed) || parsed.zero_pad)
  {
    return ResolvedField{.error = Error::ARGUMENT_TYPE_MISMATCH};
  }
  if (!Config::ENABLE_TEXT)
  {
    return ResolvedField{.error = Error::ARGUMENT_TYPE_MISMATCH};
  }

  ParsedField adjusted = parsed;
  if (adjusted.align == Align::NONE)
  {
    adjusted.align = Align::LEFT;
  }

  return ResolvedField{
      .field = MakeField(adjusted, FormatType::STRING, FormatPackKind::STRING_VIEW)};
}

/// 针对指针类参数解析 brace 字段 / Resolve parsed brace field for a pointer-like argument
[[nodiscard]] consteval ResolvedField ResolvePointerField(const ParsedField& parsed)
{
  if (parsed.presentation != 0 && parsed.presentation != 'p')
  {
    return ResolvedField{.error = Error::ARGUMENT_TYPE_MISMATCH};
  }
  if (parsed.alternate || HasSignOption(parsed) || parsed.zero_pad ||
      parsed.has_precision)
  {
    return ResolvedField{.error = Error::ARGUMENT_TYPE_MISMATCH};
  }
  if (!Config::ENABLE_POINTER)
  {
    return ResolvedField{.error = Error::ARGUMENT_TYPE_MISMATCH};
  }

  return ResolvedField{
      .field = MakeField(parsed, FormatType::POINTER, FormatPackKind::POINTER)};
}
}  // namespace ArgumentResolution
