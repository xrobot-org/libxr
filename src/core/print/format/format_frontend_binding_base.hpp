#pragma once

/// brace 前端参数分类与字段构造辅助 / Shared brace-frontend classification and helpers
namespace ArgumentResolution
{

/// 将 C++ 参数类型归类到 brace 前端本地类别 / Classify C++ argument type into brace
/// frontend category
template <typename Arg>
[[nodiscard]] consteval ArgumentSummary ClassifyArgument()
{
  using Traits = FormatArgument::TypeTraits<Arg>;
  using Decayed = typename Traits::Decayed;
  using Normalized = typename Traits::Normalized;

  if constexpr (std::is_same_v<Decayed, bool>)
  {
    return ArgumentSummary{.kind = ArgumentKind::BOOL};
  }
  else if constexpr (std::is_same_v<Decayed, char>)
  {
    return ArgumentSummary{.kind = ArgumentKind::CHARACTER};
  }
  else if constexpr (Traits::IS_STRING_LIKE)
  {
    return ArgumentSummary{.kind = ArgumentKind::STRING};
  }
  else if constexpr (Traits::IS_POINTER_LIKE)
  {
    return ArgumentSummary{.kind = ArgumentKind::POINTER};
  }
  else if constexpr (Traits::IS_SIGNED_INTEGER)
  {
    return ArgumentSummary{
        .kind = ArgumentKind::SIGNED,
        .uses_64bit_storage = sizeof(Normalized) > sizeof(int32_t),
    };
  }
  else if constexpr (Traits::IS_UNSIGNED_INTEGER)
  {
    return ArgumentSummary{
        .kind = ArgumentKind::UNSIGNED,
        .uses_64bit_storage = sizeof(Normalized) > sizeof(uint32_t),
    };
  }
  else if constexpr (std::is_same_v<Decayed, float>)
  {
    return ArgumentSummary{.kind = ArgumentKind::FLOAT32};
  }
  else if constexpr (std::is_same_v<Decayed, double>)
  {
    return ArgumentSummary{.kind = ArgumentKind::FLOAT64};
  }
  else if constexpr (std::is_same_v<Decayed, long double>)
  {
    return ArgumentSummary{.kind = ArgumentKind::LONG_DOUBLE};
  }
  else
  {
    return ArgumentSummary{};
  }
}

/// 为 brace 前端归类整组 C++ 参数类型 / Classify full C++ argument list for brace
/// frontend
template <typename... Args>
[[nodiscard]] consteval auto ClassifyArguments()
{
  return std::array<ArgumentSummary, sizeof...(Args)>{ClassifyArgument<Args>()...};
}

/// 判断已解析字段是否请求了显式符号策略 / Return whether parsed field requested explicit
/// sign policy
[[nodiscard]] constexpr bool HasSignOption(const ParsedField& field)
{
  return field.force_sign || field.space_sign;
}

/// 返回“未指定精度”的本地哨兵值 / Return local sentinel meaning "precision not specified"
[[nodiscard]] constexpr uint8_t UnspecifiedPrecision()
{
  return std::numeric_limits<uint8_t>::max();
}

/// 由 brace 字段构造共享 FormatFlag 位集合 / Build shared FormatFlag bitset from field
[[nodiscard]] constexpr uint8_t BuildFlags(const ParsedField& parsed, bool upper_case)
{
  uint8_t flags = 0;
  if (parsed.align == Align::LEFT)
  {
    flags |= static_cast<uint8_t>(FormatFlag::LEFT_ALIGN);
  }
  if (parsed.align == Align::CENTER)
  {
    flags |= static_cast<uint8_t>(FormatFlag::CENTER_ALIGN);
  }
  if (parsed.force_sign)
  {
    flags |= static_cast<uint8_t>(FormatFlag::FORCE_SIGN);
  }
  if (parsed.space_sign)
  {
    flags |= static_cast<uint8_t>(FormatFlag::SPACE_SIGN);
  }
  if (parsed.alternate)
  {
    flags |= static_cast<uint8_t>(FormatFlag::ALTERNATE);
  }
  if (parsed.zero_pad && parsed.align == Align::NONE)
  {
    flags |= static_cast<uint8_t>(FormatFlag::ZERO_PAD);
  }
  if (upper_case)
  {
    flags |= static_cast<uint8_t>(FormatFlag::UPPER_CASE);
  }
  return flags;
}

/// 由 brace 字段属性构造共享 FormatField 记录 / Build FormatField from brace field
[[nodiscard]] constexpr FormatField MakeField(const ParsedField& parsed, FormatType type,
                                              FormatPackKind pack,
                                              bool upper_case = false)
{
  return FormatField{
      .type = type,
      .pack = pack,
      .rule = FormatArgumentRule::NONE,
      .flags = BuildFlags(parsed, upper_case),
      .fill = parsed.fill,
      .width = parsed.width,
      .precision = parsed.has_precision ? parsed.precision : UnspecifiedPrecision(),
  };
}

/// 判断展示字符是否缺省或等于目标字符 / Return whether presentation is absent or matches
/// expected
[[nodiscard]] constexpr bool IsDefaultOr(char presentation, char expected)
{
  return presentation == 0 || presentation == expected;
}

/// 判断展示字符是否选择了非十进制整数族 / Return whether presentation selects non-decimal
/// integer family
[[nodiscard]] constexpr bool IsNonDecimalPresentation(char presentation)
{
  return presentation == 'b' || presentation == 'B' || presentation == 'o' ||
         presentation == 'x' || presentation == 'X';
}

/// 选择当前功能开关下的前端默认浮点展示字符 / Choose frontend default float presentation
/// under feature gates
[[nodiscard]] constexpr char DefaultFloatPresentation()
{
  if (Config::ENABLE_FLOAT_GENERAL)
  {
    return 'g';
  }
  if (Config::ENABLE_FLOAT_FIXED)
  {
    return 'f';
  }
  if (Config::ENABLE_FLOAT_SCIENTIFIC)
  {
    return 'e';
  }
  return 0;
}
}  // namespace ArgumentResolution
