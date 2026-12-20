#pragma once

/**
 * @brief 为一个已解析 printf 转换选择运行期语义类型 / Choose the runtime semantic type
 * for one parsed printf conversion
 */
namespace SourceSyntax
{
namespace FieldSelection
{
/**
 * @brief 在已知参数匹配规则后，为一个已解析转换选择运行期语义类型 / Choose the runtime
 * semantic type for one parsed conversion after its argument rule is known
 * @param conversion 已解析的 printf 转换项 / Parsed printf conversion
 * @param rule 该转换项对应的编译期参数匹配规则 / Compile-time argument rule selected for
 * that conversion
 * @return 返回该转换项最终选中的运行期语义类型 / Returns the runtime semantic type
 * selected for this conversion
 */
[[nodiscard]] consteval FormatType SelectFormatType(const Conversion& conversion,
                                                    FormatArgumentRule rule)
{
  if (conversion.length == Length::LONG_DOUBLE)
  {
    if (conversion.type == ValueKind::FLOAT_FIXED)
    {
      return FormatType::LONG_DOUBLE_FIXED;
    }
    if (conversion.type == ValueKind::FLOAT_SCIENTIFIC)
    {
      return FormatType::LONG_DOUBLE_SCIENTIFIC;
    }
    if (conversion.type == ValueKind::FLOAT_GENERAL)
    {
      return FormatType::LONG_DOUBLE_GENERAL;
    }
  }

  if (conversion.type == ValueKind::SIGNED)
  {
    return RuleUses64BitStorage(rule) ? FormatType::SIGNED64 : FormatType::SIGNED32;
  }
  if (conversion.type == ValueKind::UNSIGNED)
  {
    return RuleUses64BitStorage(rule) ? FormatType::UNSIGNED64 : FormatType::UNSIGNED32;
  }
  if (conversion.type == ValueKind::BINARY)
  {
    return RuleUses64BitStorage(rule) ? FormatType::BINARY64 : FormatType::BINARY32;
  }
  if (conversion.type == ValueKind::OCTAL)
  {
    return RuleUses64BitStorage(rule) ? FormatType::OCTAL64 : FormatType::OCTAL32;
  }
  if (conversion.type == ValueKind::HEX_LOWER)
  {
    return RuleUses64BitStorage(rule) ? FormatType::HEX_LOWER64 : FormatType::HEX_LOWER32;
  }
  if (conversion.type == ValueKind::HEX_UPPER)
  {
    return RuleUses64BitStorage(rule) ? FormatType::HEX_UPPER64 : FormatType::HEX_UPPER32;
  }

  switch (conversion.type)
  {
    case ValueKind::POINTER:
      return FormatType::POINTER;
    case ValueKind::CHARACTER:
      return FormatType::CHARACTER;
    case ValueKind::STRING:
      return FormatType::STRING;
    case ValueKind::FLOAT_FIXED:
      return UsesDoubleFloatStorage() ? FormatType::DOUBLE_FIXED
                                      : FormatType::FLOAT_FIXED;
    case ValueKind::FLOAT_SCIENTIFIC:
      return UsesDoubleFloatStorage() ? FormatType::DOUBLE_SCIENTIFIC
                                      : FormatType::FLOAT_SCIENTIFIC;
    case ValueKind::FLOAT_GENERAL:
      return UsesDoubleFloatStorage() ? FormatType::DOUBLE_GENERAL
                                      : FormatType::FLOAT_GENERAL;
    case ValueKind::NONE:
    case ValueKind::SIGNED:
    case ValueKind::UNSIGNED:
    case ValueKind::BINARY:
    case ValueKind::OCTAL:
    case ValueKind::HEX_LOWER:
    case ValueKind::HEX_UPPER:
      return FormatType::END;
  }

  return FormatType::END;
}

/**
 * @brief 无效的运行期语义类型占位：非 constexpr，在常量求值中调用即编译失败 / Marker for
 * an invalid runtime semantic type: not constexpr, so calling it during constant
 * evaluation fails compilation.
 */
inline void InvalidPackKindType() noexcept {}

/**
 * @brief 为一个运行期语义类型选择参数打包存储类别 / Chooses the packed storage kind for
 * one runtime semantic type.
 * @param type 运行期语义类型 / Runtime semantic type.
 * @return 返回该运行期类型使用的参数打包存储类别。
 *         Returns the packed storage kind used by that runtime type.
 */
[[nodiscard]] consteval FormatPackKind SelectPackKind(FormatType type)
{
  switch (type)
  {
    case FormatType::SIGNED32:
      return FormatPackKind::I32;
    case FormatType::SIGNED64:
      return FormatPackKind::I64;
    case FormatType::UNSIGNED32:
    case FormatType::BINARY32:
    case FormatType::OCTAL32:
    case FormatType::HEX_LOWER32:
    case FormatType::HEX_UPPER32:
      return FormatPackKind::U32;
    case FormatType::UNSIGNED64:
    case FormatType::BINARY64:
    case FormatType::OCTAL64:
    case FormatType::HEX_LOWER64:
    case FormatType::HEX_UPPER64:
      return FormatPackKind::U64;
    case FormatType::POINTER:
      return FormatPackKind::POINTER;
    case FormatType::CHARACTER:
      return FormatPackKind::CHARACTER;
    case FormatType::STRING:
      return FormatPackKind::STRING_VIEW;
    case FormatType::FLOAT_FIXED:
    case FormatType::FLOAT_SCIENTIFIC:
    case FormatType::FLOAT_GENERAL:
      return FormatPackKind::F32;
    case FormatType::DOUBLE_FIXED:
    case FormatType::DOUBLE_SCIENTIFIC:
    case FormatType::DOUBLE_GENERAL:
      return FormatPackKind::F64;
    case FormatType::LONG_DOUBLE_FIXED:
    case FormatType::LONG_DOUBLE_SCIENTIFIC:
    case FormatType::LONG_DOUBLE_GENERAL:
      return FormatPackKind::LONG_DOUBLE;
    case FormatType::END:
    case FormatType::TEXT_INLINE:
    case FormatType::TEXT_REF:
    case FormatType::TEXT_SPACE:
      InvalidPackKindType();
      return FormatPackKind::U32;
  }

  InvalidPackKindType();
  return FormatPackKind::U32;
}

/**
 * @brief 为一个已解析转换选择它消耗的编译期参数匹配规则 / Chooses which compile-time
 * argument rule one parsed conversion consumes.
 * @param conversion 已解析的 printf 转换项 / Parsed printf conversion.
 * @return 返回该转换项消耗的编译期参数匹配规则。
 *         Returns the compile-time argument rule consumed by this conversion.
 */
[[nodiscard]] consteval FormatArgumentRule SelectArgumentRule(
    const Conversion& conversion)
{
  if (conversion.type == ValueKind::SIGNED)
  {
    return RuleFromTable(SIGNED_RULES, conversion.length);
  }

  if (IsUnsignedType(conversion.type))
  {
    return RuleFromTable(UNSIGNED_RULES, conversion.length);
  }

  switch (conversion.type)
  {
    case ValueKind::POINTER:
      return FormatArgumentRule::POINTER;
    case ValueKind::CHARACTER:
      return FormatArgumentRule::CHARACTER;
    case ValueKind::STRING:
      return FormatArgumentRule::STRING;
    case ValueKind::FLOAT_FIXED:
    case ValueKind::FLOAT_SCIENTIFIC:
    case ValueKind::FLOAT_GENERAL:
      return (conversion.length == Length::LONG_DOUBLE) ? FormatArgumentRule::LONG_DOUBLE
                                                        : FormatArgumentRule::FLOAT;
    case ValueKind::NONE:
    case ValueKind::SIGNED:
    case ValueKind::UNSIGNED:
    case ValueKind::BINARY:
    case ValueKind::OCTAL:
    case ValueKind::HEX_LOWER:
    case ValueKind::HEX_UPPER:
      break;
  }

  return FormatArgumentRule::NONE;
}

/**
 * @brief 在解析后校验与目标相关的格式选择约束 / Validates target-dependent
 * format-selection constraints after parsing.
 * @param conversion 已解析的 printf 转换项 / Parsed printf conversion.
 * @return 当前目标与配置允许该转换时返回 `Error::NONE`；否则返回首个目标相关错误。
 *         Returns `Error::NONE` when the conversion is legal on the current
 *         target/profile, otherwise the first target-dependent error.
 */
[[nodiscard]] consteval Error ValidateConversion(const Conversion& conversion)
{
  if ((conversion.type == ValueKind::FLOAT_FIXED ||
       conversion.type == ValueKind::FLOAT_SCIENTIFIC ||
       conversion.type == ValueKind::FLOAT_GENERAL) &&
      conversion.has_precision && conversion.precision > Config::MAX_FLOAT_PRECISION)
  {
    return Error::FLOAT_PRECISION_LIMIT_EXCEEDED;
  }

  if ((conversion.type == ValueKind::SIGNED || IsUnsignedType(conversion.type)) &&
      RuleUses64BitStorage(SelectArgumentRule(conversion)) &&
      !Config::ENABLE_INTEGER_64BIT)
  {
    return Error::INVALID_LENGTH;
  }

  return Error::NONE;
}

/**
 * @brief 为一个已解析 printf 转换构造共享 FormatField 记录 / Builds the shared
 * FormatField record for one parsed printf conversion.
 * @param conversion 已解析的 printf 转换项 / Parsed printf conversion.
 * @return 返回共享编译后端要消费的 `FormatField` 记录。
 *         Returns the shared `FormatField` record consumed by the compile-time backend.
 */
[[nodiscard]] consteval FormatField BuildFormatField(const Conversion& conversion)
{
  auto rule = SelectArgumentRule(conversion);
  auto type = SelectFormatType(conversion, rule);
  return FormatField{
      .type = type,
      .pack = SelectPackKind(type),
      .rule = rule,
      .flags = conversion.FlagsByte(),
      .width = conversion.width,
      .precision = conversion.PrecisionByte(),
  };
}
}  // namespace FieldSelection
}  // namespace SourceSyntax
