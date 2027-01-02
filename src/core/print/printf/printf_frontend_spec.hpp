#pragma once

/**
 * @brief 降为运行时类型前仅供前端使用的语义转换族 / Frontend-only semantic conversion
 * families before runtime lowering
 */
enum class ValueKind : uint8_t
{
  NONE,              ///< 无效或尚未解析的说明符 / invalid or unresolved specifier
  SIGNED,            ///< %d / %i 族 / %d / %i family
  UNSIGNED,          ///< %u 族 / %u family
  BINARY,            ///< %b / %B 族 / %b / %B family
  OCTAL,             ///< %o 族 / %o family
  HEX_LOWER,         ///< %x 族 / %x family
  HEX_UPPER,         ///< %X 族 / %X family
  POINTER,           ///< %p
  CHARACTER,         ///< %c
  STRING,            ///< %s
  FLOAT_FIXED,       ///< %f / %F
  FLOAT_SCIENTIFIC,  ///< %e / %E
  FLOAT_GENERAL,     ///< %g / %G
};

/// 单个 printf 转换降为共享格式前的解析结果 / Parsed printf conversion before lowering
struct Conversion
{
  size_t arg_index =
      0;  ///< 当前字段消耗的源参数索引 / source argument index consumed by this field
  ValueKind type =
      ValueKind::NONE;  ///< 转换项归一化后的语义类别 / semantic conversion category
  Length length = Length::DEFAULT;  ///< 已解析的长度修饰符 / parsed length modifier
  bool left_align = false;          ///< 已解析的 - 标志 / parsed - flag
  bool force_sign = false;          ///< 已解析的 + 标志 / parsed + flag
  bool space_sign = false;          ///< 已解析的空格正号标志 / parsed space-sign flag
  bool alternate = false;           ///< 已解析的 # 标志 / parsed # flag
  bool zero_pad = false;            ///< 已解析的 0 标志 / parsed 0 flag
  bool upper_case = false;          ///< 隐含的大写输出标志 / implied uppercase output
  bool positional =
      false;  ///< arg_index 是否来自 n$ 语法 / whether arg_index came from n$ syntax
  uint8_t width = 0;  ///< 已解析的字段宽度 / parsed field width
  bool has_precision =
      false;  ///< 是否显式提供了精度 / whether precision was explicitly provided
  uint8_t precision = 0;  ///< 已解析的精度值 / parsed precision value

  /// 将前端标志位打包成共享 `FormatFlag` 字节 / Pack frontend flags into shared
  /// `FormatFlag` byte
  [[nodiscard]] constexpr uint8_t FlagsByte() const
  {
    uint8_t flags = 0;
    if (left_align)
    {
      flags |= static_cast<uint8_t>(FormatFlag::LEFT_ALIGN);
    }
    if (force_sign)
    {
      flags |= static_cast<uint8_t>(FormatFlag::FORCE_SIGN);
    }
    if (space_sign)
    {
      flags |= static_cast<uint8_t>(FormatFlag::SPACE_SIGN);
    }
    if (alternate)
    {
      flags |= static_cast<uint8_t>(FormatFlag::ALTERNATE);
    }
    if (zero_pad)
    {
      flags |= static_cast<uint8_t>(FormatFlag::ZERO_PAD);
    }
    if (upper_case)
    {
      flags |= static_cast<uint8_t>(FormatFlag::UPPER_CASE);
    }
    return flags;
  }

  /// 返回共享精度字节；未指定时为 `0xFF` / Return shared precision byte, or `0xFF` when
  /// absent
  [[nodiscard]] constexpr uint8_t PrecisionByte() const
  {
    return has_precision ? precision : std::numeric_limits<uint8_t>::max();
  }
};

/// printf 说明符描述表使用的功能开关类别 / Feature-switch families for printf descriptors
enum class FeatureGate : uint8_t
{
  INTEGER,           ///< %d / %i / %u 整数族 / %d / %i / %u family
  INTEGER_BASE8_16,  ///< %o / %x / %X
  POINTER,           ///< %p
  TEXT,              ///< %c / %s
  FLOAT_FIXED,       ///< %f / %F
  FLOAT_SCIENTIFIC,  ///< %e / %E
  FLOAT_GENERAL,     ///< %g / %G
};

/// printf 说明符允许的长度修饰类别 / Length families accepted by one printf descriptor
enum class LengthPolicy : uint8_t
{
  INTEGER,    ///< 接受整数长度修饰，但不接受 L / integer lengths except L
  NONE_ONLY,  ///< 只接受默认无长度修饰 / only the default no-length form
  FLOAT,      ///< 只接受默认或 L / default or L
};

/// 单个源级 printf 说明符描述项 / One source-level printf specifier descriptor
struct SpecifierDescriptor
{
  char token = 0;  ///< 源格式转换字符 / source conversion character
  ValueKind type =
      ValueKind::NONE;  ///< 归一化后的语义类别 / normalized semantic category
  FeatureGate gate = FeatureGate::INTEGER;  ///< 控制该说明符的功能开关
                                            ///< feature gate controlling this specifier
  LengthPolicy length_policy =
      LengthPolicy::NONE_ONLY;  ///< 允许的长度修饰类别 / accepted length family
  bool upper_case =
      false;  ///< 说明符是否隐含大写输出 / whether the specifier implies uppercase output
};

/// 归一化 printf 长度表的宽度 / Normalized printf length-table width
inline constexpr size_t LENGTH_RULE_COUNT = static_cast<size_t>(Length::LONG_DOUBLE) + 1;

/// 按长度索引的有符号参数规则表 / Per-length signed argument-rule table
inline constexpr std::array<FormatArgumentRule, LENGTH_RULE_COUNT> SIGNED_RULES{
    FormatArgumentRule::SIGNED_ANY,
    FormatArgumentRule::SIGNED_CHAR,
    FormatArgumentRule::SIGNED_SHORT,
    FormatArgumentRule::SIGNED_LONG,
    FormatArgumentRule::SIGNED_LONG_LONG,
    FormatArgumentRule::SIGNED_INT_MAX,
    FormatArgumentRule::SIGNED_SIZE,
    FormatArgumentRule::SIGNED_PTR_DIFF,
    FormatArgumentRule::NONE,
};

/// 按归一化长度索引的无符号参数规则表 / Per-length unsigned argument-rule table
inline constexpr std::array<FormatArgumentRule, LENGTH_RULE_COUNT> UNSIGNED_RULES{
    FormatArgumentRule::UNSIGNED_ANY,
    FormatArgumentRule::UNSIGNED_CHAR,
    FormatArgumentRule::UNSIGNED_SHORT,
    FormatArgumentRule::UNSIGNED_LONG,
    FormatArgumentRule::UNSIGNED_LONG_LONG,
    FormatArgumentRule::UNSIGNED_INT_MAX,
    FormatArgumentRule::UNSIGNED_SIZE,
    FormatArgumentRule::UNSIGNED_PTR_DIFF,
    FormatArgumentRule::NONE,
};

/// 源级 printf 说明符描述表 / Source-level printf specifier descriptor table
inline constexpr std::array<SpecifierDescriptor, 17> SPECIFIERS{{
    {'d', ValueKind::SIGNED, FeatureGate::INTEGER, LengthPolicy::INTEGER, false},
    {'i', ValueKind::SIGNED, FeatureGate::INTEGER, LengthPolicy::INTEGER, false},
    {'u', ValueKind::UNSIGNED, FeatureGate::INTEGER, LengthPolicy::INTEGER, false},
    {'b', ValueKind::BINARY, FeatureGate::INTEGER_BASE8_16, LengthPolicy::INTEGER, false},
    {'B', ValueKind::BINARY, FeatureGate::INTEGER_BASE8_16, LengthPolicy::INTEGER, true},
    {'o', ValueKind::OCTAL, FeatureGate::INTEGER_BASE8_16, LengthPolicy::INTEGER, false},
    {'x', ValueKind::HEX_LOWER, FeatureGate::INTEGER_BASE8_16, LengthPolicy::INTEGER,
     false},
    {'X', ValueKind::HEX_UPPER, FeatureGate::INTEGER_BASE8_16, LengthPolicy::INTEGER,
     false},
    {'p', ValueKind::POINTER, FeatureGate::POINTER, LengthPolicy::NONE_ONLY, false},
    {'c', ValueKind::CHARACTER, FeatureGate::TEXT, LengthPolicy::NONE_ONLY, false},
    {'s', ValueKind::STRING, FeatureGate::TEXT, LengthPolicy::NONE_ONLY, false},
    {'f', ValueKind::FLOAT_FIXED, FeatureGate::FLOAT_FIXED, LengthPolicy::FLOAT, false},
    {'F', ValueKind::FLOAT_FIXED, FeatureGate::FLOAT_FIXED, LengthPolicy::FLOAT, true},
    {'e', ValueKind::FLOAT_SCIENTIFIC, FeatureGate::FLOAT_SCIENTIFIC, LengthPolicy::FLOAT,
     false},
    {'E', ValueKind::FLOAT_SCIENTIFIC, FeatureGate::FLOAT_SCIENTIFIC, LengthPolicy::FLOAT,
     true},
    {'g', ValueKind::FLOAT_GENERAL, FeatureGate::FLOAT_GENERAL, LengthPolicy::FLOAT,
     false},
    {'G', ValueKind::FLOAT_GENERAL, FeatureGate::FLOAT_GENERAL, LengthPolicy::FLOAT,
     true},
}};
