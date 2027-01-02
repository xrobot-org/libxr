#pragma once

/// brace 前端处理浮点参数字段的辅助 / Brace-frontend helpers for float-argument fields
namespace ArgumentResolution
{

/**
 * @brief 针对浮点参数解析 brace 字段 / Resolve parsed brace field for a float argument
 * @note double 关闭时降为 F32 存储与格式化 / When double is disabled, double reduces to
 * F32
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

/// 按参数类别分派并构造共享 FormatField / Dispatch argument kind and build shared
/// FormatField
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
