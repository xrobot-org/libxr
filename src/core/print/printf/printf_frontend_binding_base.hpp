#pragma once

/// printf 降级共享的描述表与策略辅助 / Shared descriptor-table and policy helpers
namespace SourceSyntax
{
namespace FieldSelection
{

/// 将归一化长度标签转换为描述表索引 / Convert normalized length tag to descriptor-table
/// index
[[nodiscard]] constexpr size_t LengthIndex(Length length)
{
  return static_cast<size_t>(length);
}

/// 判断语义族是否使用无符号存储与规则 / Return whether family uses unsigned storage/rules
[[nodiscard]] constexpr bool IsUnsignedType(ValueKind type)
{
  switch (type)
  {
    case ValueKind::UNSIGNED:
    case ValueKind::BINARY:
    case ValueKind::OCTAL:
    case ValueKind::HEX_LOWER:
    case ValueKind::HEX_UPPER:
      return true;
    default:
      return false;
  }
}

/// 在描述表中查找源级转换字符 / Look up source conversion character in descriptor table
[[nodiscard]] consteval SpecifierDescriptor LookupSpecifier(char token)
{
  for (const auto& descriptor : SPECIFIERS)
  {
    if (descriptor.token == token)
    {
      return descriptor;
    }
  }

  return {};
}

/// 判断说明符家族在当前功能开关下是否启用 / Return whether specifier family is enabled
/// under feature gates
[[nodiscard]] constexpr bool TypeEnabled(FeatureGate gate, Length length)
{
  switch (gate)
  {
    case FeatureGate::INTEGER:
      return Config::ENABLE_INTEGER;
    case FeatureGate::INTEGER_BASE8_16:
      return Config::ENABLE_INTEGER_BASE8_16;
    case FeatureGate::POINTER:
      return Config::ENABLE_POINTER;
    case FeatureGate::TEXT:
      return Config::ENABLE_TEXT;
    case FeatureGate::FLOAT_FIXED:
      return Config::ENABLE_FLOAT_FIXED &&
             (length != Length::LONG_DOUBLE || Config::ENABLE_FLOAT_LONG_DOUBLE);
    case FeatureGate::FLOAT_SCIENTIFIC:
      return Config::ENABLE_FLOAT_SCIENTIFIC &&
             (length != Length::LONG_DOUBLE || Config::ENABLE_FLOAT_LONG_DOUBLE);
    case FeatureGate::FLOAT_GENERAL:
      return Config::ENABLE_FLOAT_GENERAL &&
             (length != Length::LONG_DOUBLE || Config::ENABLE_FLOAT_LONG_DOUBLE);
  }

  return false;
}

/// 判断长度修饰符对当前说明符家族是否合法 / Return whether length modifier is legal for
/// specifier family
[[nodiscard]] constexpr bool LengthAllowed(LengthPolicy policy, Length length)
{
  switch (policy)
  {
    case LengthPolicy::INTEGER:
      return length != Length::LONG_DOUBLE;
    case LengthPolicy::NONE_ONLY:
      return length == Length::DEFAULT;
    case LengthPolicy::FLOAT:
      return length == Length::DEFAULT || length == Length::LONG_DOUBLE;
  }

  return false;
}

/// 返回归一化长度索引选中的参数匹配规则 / Return argument rule selected by normalized
/// length index
[[nodiscard]] constexpr FormatArgumentRule RuleFromTable(
    const std::array<FormatArgumentRule, LENGTH_RULE_COUNT>& rules, Length length)
{
  return rules[LengthIndex(length)];
}

/// 判断参数规则在当前目标上是否需要 64 位打包存储 / Return whether rule requires 64-bit
/// packed storage
[[nodiscard]] consteval bool RuleUses64BitStorage(FormatArgumentRule rule)
{
  switch (rule)
  {
    case FormatArgumentRule::SIGNED_LONG:
      return sizeof(long) > sizeof(int32_t);
    case FormatArgumentRule::SIGNED_LONG_LONG:
      return sizeof(long long) > sizeof(int32_t);
    case FormatArgumentRule::SIGNED_INT_MAX:
      return sizeof(intmax_t) > sizeof(int32_t);
    case FormatArgumentRule::SIGNED_SIZE:
      return sizeof(std::make_signed_t<size_t>) > sizeof(int32_t);
    case FormatArgumentRule::SIGNED_PTR_DIFF:
      return sizeof(ptrdiff_t) > sizeof(int32_t);
    case FormatArgumentRule::UNSIGNED_LONG:
      return sizeof(unsigned long) > sizeof(uint32_t);
    case FormatArgumentRule::UNSIGNED_LONG_LONG:
      return sizeof(unsigned long long) > sizeof(uint32_t);
    case FormatArgumentRule::UNSIGNED_INT_MAX:
      return sizeof(uintmax_t) > sizeof(uint32_t);
    case FormatArgumentRule::UNSIGNED_SIZE:
      return sizeof(size_t) > sizeof(uint32_t);
    case FormatArgumentRule::UNSIGNED_PTR_DIFF:
      return sizeof(std::make_unsigned_t<ptrdiff_t>) > sizeof(uint32_t);
    default:
      return false;
  }
}

/// 判断 printf 浮点转换是否降为 double 存储 / Return whether float lowers to double
[[nodiscard]] constexpr bool UsesDoubleFloatStorage()
{
  return Config::ENABLE_FLOAT_DOUBLE;
}
}  // namespace FieldSelection
}  // namespace SourceSyntax
