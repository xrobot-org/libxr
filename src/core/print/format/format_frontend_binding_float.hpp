#pragma once

/**
 * @brief brace 前端里处理浮点参数字段的辅助函数 / Brace-frontend helpers for fields that
 * point to float arguments
 */
namespace ArgumentResolution
{

/**
 * @brief 针对 float、double 或 long double 参数解析一个已解析的 brace 字段 / Resolve one
 * parsed brace field for a float, double, or long double argument
 * @param parsed 已解析的 brace 字段 / Parsed brace field
 * @param kind 当前字段选中的前端参数类别 / Frontend-side argument family selected for
 * this field
 * @return 返回解析后的共享字段；精度或类型不匹配时返回首个错误 / Returns the resolved
 * shared field, or the first precision or type mismatch error
 * @note double 支持关闭时，double 参数会降为 F32 存储与格式化 / When double support is
 * disabled, double arguments are reduced to F32 storage and formatting
 */
[[nodiscard]] consteval ResolvedField ResolveFloatField(const ParsedField& parsed,
                                                        ArgumentKind kind)
{
  if (parsed.has_precision && parsed.precision > Config::MAX_FLOAT_PRECISION)
  {
    return ResolvedField{.error = Error::FLOAT_PRECISION_LIMIT_EXCEEDED};
  }

  char presentation =
      parsed.presentation == 0 ? DefaultFloatPresentation() : parsed.presentation;
  if (presentation == 0)
  {
    return ResolvedField{.error = Error::ARGUMENT_TYPE_MISMATCH};
  }
  bool upper_case = presentation == 'F' || presentation == 'E' || presentation == 'G';

  FormatType type = FormatType::END;
  FormatPackKind pack = FormatPackKind::F32;

  auto pick_type = [&](FormatType f32_type, FormatType f64_type,
                       FormatType ld_type) consteval -> bool
  {
    switch (kind)
    {
      case ArgumentKind::FLOAT32:
        type = f32_type;
        pack = FormatPackKind::F32;
        return true;
      case ArgumentKind::FLOAT64:
        type = Config::ENABLE_FLOAT_DOUBLE ? f64_type : f32_type;
        pack = Config::ENABLE_FLOAT_DOUBLE ? FormatPackKind::F64 : FormatPackKind::F32;
        return true;
      case ArgumentKind::LONG_DOUBLE:
        if (!Config::ENABLE_FLOAT_LONG_DOUBLE)
        {
          return false;
        }
        type = ld_type;
        pack = FormatPackKind::LONG_DOUBLE;
        return true;
      default:
        return false;
    }
  };

  switch (presentation)
  {
    case 'f':
    case 'F':
      if (!Config::ENABLE_FLOAT_FIXED ||
          !pick_type(FormatType::FLOAT_FIXED, FormatType::DOUBLE_FIXED,
                     FormatType::LONG_DOUBLE_FIXED))
      {
        return ResolvedField{.error = Error::ARGUMENT_TYPE_MISMATCH};
      }
      break;
    case 'e':
    case 'E':
      if (!Config::ENABLE_FLOAT_SCIENTIFIC ||
          !pick_type(FormatType::FLOAT_SCIENTIFIC, FormatType::DOUBLE_SCIENTIFIC,
                     FormatType::LONG_DOUBLE_SCIENTIFIC))
      {
        return ResolvedField{.error = Error::ARGUMENT_TYPE_MISMATCH};
      }
      break;
    case 'g':
    case 'G':
      if (!Config::ENABLE_FLOAT_GENERAL ||
          !pick_type(FormatType::FLOAT_GENERAL, FormatType::DOUBLE_GENERAL,
                     FormatType::LONG_DOUBLE_GENERAL))
      {
        return ResolvedField{.error = Error::ARGUMENT_TYPE_MISMATCH};
      }
      break;
    default:
      return ResolvedField{.error = Error::ARGUMENT_TYPE_MISMATCH};
  }

  return ResolvedField{.field = MakeField(parsed, type, pack, upper_case)};
}

/**
 * @brief 先判断一个已解析 brace 字段指向哪类参数，再选择匹配的字段构造逻辑 / Check which
 * argument family a parsed brace field points to, then choose the matching field builder
 * @tparam Args 已绑定的 C++ 实参类型列表 / Bound C++ argument types
 * @param parsed 已解析的 brace 字段 / Parsed brace field
 * @return 返回解析后的共享字段；缺参或类型不支持时返回首个错误 / Returns the resolved
 * shared field, or the first missing-argument or unsupported-type error
 */
template <typename... Args>
[[nodiscard]] consteval ResolvedField ResolveField(const ParsedField& parsed)
{
  constexpr auto ARGUMENT_SUMMARIES = ClassifyArguments<Args...>();
  if (parsed.arg_index >= ARGUMENT_SUMMARIES.size())
  {
    return ResolvedField{.error = Error::MISSING_ARGUMENT};
  }

  auto argument = ARGUMENT_SUMMARIES[parsed.arg_index];
  switch (argument.kind)
  {
    case ArgumentKind::BOOL:
      return ResolveBoolField(parsed);
    case ArgumentKind::CHARACTER:
      return ResolveCharacterField(parsed);
    case ArgumentKind::SIGNED:
      return ResolveIntegerField(parsed, true, argument.uses_64bit_storage);
    case ArgumentKind::UNSIGNED:
      return ResolveIntegerField(parsed, false, argument.uses_64bit_storage);
    case ArgumentKind::STRING:
      return ResolveStringField(parsed);
    case ArgumentKind::POINTER:
      return ResolvePointerField(parsed);
    case ArgumentKind::FLOAT32:
    case ArgumentKind::FLOAT64:
    case ArgumentKind::LONG_DOUBLE:
      return ResolveFloatField(parsed, argument.kind);
    case ArgumentKind::UNSUPPORTED:
    default:
      return ResolvedField{.error = Error::UNSUPPORTED_ARGUMENT_TYPE};
  }
}
}  // namespace ArgumentResolution
