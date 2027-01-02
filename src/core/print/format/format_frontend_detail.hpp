#pragma once

/// brace 前端的编译期分析与降级入口 / Brace frontend compile-time analysis and lowering
/// entry

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string_view>
#include <type_traits>

#include "../format_argument.hpp"
#include "../format_compile.hpp"
#include "../printf.hpp"

namespace LibXR::Print::Detail::FormatFrontend
{
/// brace format 前端编译期失败类别 / Compile-time failure categories for brace frontend
enum class Error : uint8_t
{
  NONE,             ///< 成功 / success
  NUMBER_OVERFLOW,  ///< 索引、宽度或精度超出目标字段容量
                    ///< index / width / precision does not fit its target field
  FLOAT_PRECISION_LIMIT_EXCEEDED,  ///< 浮点精度超出当前配置的前端上限
                                   ///< float precision exceeds the configured frontend
                                   ///< limit
  UNEXPECTED_END,  ///< 字段尚未结束时源串已结束 / source ended in the middle of one field
  EMBEDDED_NUL,    ///< 终止字节之前出现嵌入式 NUL / embedded NUL before the terminator
  UNMATCHED_BRACE,  ///< 花括号未正确配对 / unmatched { or }
  MIXED_INDEXING,   ///< 混用了自动索引与手动索引 / automatic and manual indexing were
                    ///< mixed
  MANUAL_INDEXING_DISABLED,  ///< 显式 {0}/{1} 参数索引已被配置关闭
                             ///< explicit {0}/{1} argument indexing is disabled by
                             ///< configuration
  DYNAMIC_FIELD,             ///< 不支持宽度或精度中的嵌套替换字段
                             ///< nested replacement field in width / precision is
                             ///< unsupported
  INVALID_ARGUMENT_INDEX,    ///< 字段开头不是合法的十进制参数索引
                             ///< field head is not a valid decimal argument index
  INVALID_SPECIFIER,         ///< format-spec 语法非法 / malformed format-spec grammar
  INVALID_PRESENTATION,      ///< 不支持的展示类型字符
                             ///< unsupported presentation type character
  MISSING_ARGUMENT,          ///< 引用的参数索引超出实参数量
                             ///< referenced argument index is out of range
  ARGUMENT_TYPE_MISMATCH,    ///< 格式选项与选中的参数类型不兼容
                           ///< format options are incompatible with the selected argument
                           ///< type
  UNSUPPORTED_ARGUMENT_TYPE,  ///< 当前前端不支持该 C++ 参数类型
                              ///< C++ argument type is not supported by this frontend
  TEXT_OFFSET_OVERFLOW,       ///< 文本池偏移超出 uint16_t
                              ///< referenced text offset no longer fits in uint16_t
  TEXT_SIZE_OVERFLOW,         ///< 文本长度超出 uint16_t
                              ///< referenced text size no longer fits in uint16_t

};

/// 降为 FormatFlag 位之前的对齐方式 / Parsed alignment before lowering to FormatFlag bits
enum class Align : uint8_t
{
  NONE,    ///< 默认对齐 / default alignment
  LEFT,    ///< 左对齐 / '<'
  RIGHT,   ///< 右对齐 / '>'
  CENTER,  ///< 居中对齐 / '^'
};

/// 绑定到具体 C++ 参数前的 brace 字段解析结果 / Parsed brace field before argument
/// binding
struct ParsedField
{
  size_t arg_index = 0;       ///< 选中的源参数索引 / selected source argument index
  Align align = Align::NONE;  ///< 已解析对齐方式 / parsed alignment
  char fill = ' ';            ///< 已解析填充字符 / parsed fill character
  bool force_sign = false;    ///< 已解析正号选项 / parsed plus-sign option
  bool space_sign = false;    ///< 已解析空格符号选项 / parsed space-sign option
  bool alternate = false;     ///< 已解析备用格式选项 / parsed alternate-form option
  bool zero_pad = false;      ///< 已解析零填充选项 / parsed zero-pad option
  uint8_t width = 0;          ///< 已解析常量宽度 / parsed constant width
  bool has_precision =
      false;  ///< 是否显式给出了精度 / whether precision was explicitly present
  uint8_t precision = 0;  ///< 显式给出时的精度值 / parsed precision when present
  char presentation =
      0;  ///< 展示类型字符；缺省时为 0 / parsed presentation character, or 0 for default
};

/// 前端侧的参数类别 / Frontend-side argument categories
enum class ArgumentKind : uint8_t
{
  UNSUPPORTED,  ///< 不支持的 C++ 参数类型 / unsupported C++ argument type
  BOOL,         ///< bool
  CHARACTER,    ///< 精确 char / exact char
  SIGNED,       ///< 有符号整数 / signed integer
  UNSIGNED,     ///< 无符号整数 / unsigned integer
  STRING,       ///< 字符串类 / string-like
  POINTER,      ///< 指针类 / pointer-like
  FLOAT32,      ///< float
  FLOAT64,      ///< double
  LONG_DOUBLE,  ///< long double
};

/// 单个 C++ 参数的类别与宽度摘要 / Frontend summary of one C++ argument category
struct ArgumentSummary
{
  ArgumentKind kind =
      ArgumentKind::UNSUPPORTED;  ///< 前端侧参数类别 / frontend-side argument category
  bool uses_64bit_storage =
      false;  ///< 整数是否必须走 64 位存储 / whether integer storage must be 64-bit
};

/// 将 brace 字段解析为共享格式协议后的结果 / Result of resolving brace field to shared
/// protocol
struct ResolvedField
{
  Error error = Error::NONE;  ///< 字段解析结果 / field-resolution result
  FormatField field{};        ///< 解析后的共享字段 / resolved shared field
};

// These implementation headers form an ordered dependency chain.
// clang-format off
#include "format_frontend_source.hpp"

#include "format_frontend_binding_base.hpp"
#include "format_frontend_binding_integer.hpp"
#include "format_frontend_binding_float.hpp"
// clang-format on

/// 对单条 brace 字面量执行仅源串分析 / Run source-only analysis for one brace literal
template <Text Source>
[[nodiscard]] consteval auto Analyze()
{
  return SourceSyntax::Analyze<Source>();
}

/// 遍历 brace 字面量并产出共享 FormatField / Walk brace literal and emit FormatField
template <Text Source, typename... Args>
[[nodiscard]] consteval Error WalkSourceAsFormatFields(auto& visitor)
{
  struct ResolvingVisitor
  {
    decltype(visitor)& inner;

    [[nodiscard]] consteval Error Text(size_t offset, size_t text_size)
    {
      return inner.Text(offset, text_size);
    }

    [[nodiscard]] consteval Error Field(const ParsedField& parsed)
    {
      auto resolved = ArgumentResolution::ResolveField<Args...>(parsed);
      if (resolved.error != Error::NONE)
      {
        return resolved.error;
      }
      return inner.Field(resolved.field);
    }
  };

  ResolvingVisitor resolving{visitor};
  return SourceSyntax::WalkSource(std::string_view(Source.Data(), Source.Size()),
                                  resolving);
}

/// 将 brace 字面量绑定到具体 C++ 参数列表的前端适配器 / Frontend adapter binding brace
/// literal to C++ args
template <Text Source, typename... Args>
class Compiler
{
 public:
  using ErrorType = Error;  ///< 前端错误码类型 / Frontend error code type.

  /// 返回不含结尾零字节的源字符串指针 / Return source string pointer without NUL
  /// terminator
  [[nodiscard]] static constexpr const char* SourceData() { return Source.Data(); }
  /// 返回不含结尾零字节的源字符串长度 / Return source string length without NUL
  /// terminator
  [[nodiscard]] static constexpr size_t SourceSize() { return Source.Size(); }

  /// 遍历已绑定前端并产出文本片段与 FormatField / Walk frontend and emit spans/fields
  [[nodiscard]] static consteval ErrorType Walk(auto& visitor)
  {
    return WalkSourceAsFormatFields<Source, Args...>(visitor);
  }
};
}  // namespace LibXR::Print::Detail::FormatFrontend
