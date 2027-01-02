#pragma once

#include <array>
#include <limits>
#include <string_view>

#include "../format_compile.hpp"

namespace LibXR::Print::Detail::PrintfCompile
{
/// 把 printf 字面量降级为共享字段的编译期入口 / Compile-time entry lowering printf
/// literal
using Error = Printf::Error;
using Length = Printf::Length;

// These implementation headers form an ordered dependency chain.
// clang-format off
#include "printf_frontend_spec.hpp"

#include "printf_frontend_source.hpp"
// clang-format on

namespace FieldSelection = SourceSyntax::FieldSelection;

/// 对单条 printf 字面量执行仅源串分析 / Run source-only analysis for one printf literal
template <Text Source>
[[nodiscard]] consteval auto Analyze()
{
  return SourceSyntax::Analyze<Source>();
}

/// 遍历 printf 字面量并产出共享 FormatField / Walk printf literal and emit FormatField
template <Text Source>
[[nodiscard]] consteval Error WalkSourceAsFormatFields(auto& visitor)
{
  struct ResolvingVisitor
  {
    decltype(visitor)& inner;

    [[nodiscard]] consteval Error Text(size_t offset, size_t text_size)
    {
      return inner.Text(offset, text_size);
    }

    [[nodiscard]] consteval Error Field(const Conversion& conversion)
    {
      return inner.Field(FieldSelection::BuildFormatField(conversion));
    }
  };

  ResolvingVisitor resolving{visitor};
  return SourceSyntax::WalkSource(std::string_view(Source.Data(), Source.Size()),
                                  resolving);
}
}  // namespace LibXR::Print::Detail::PrintfCompile

namespace LibXR::Print
{
/// 单个 printf 源字符串的编译期前端 / Compile-time printf frontend for one source string
template <Text Source>
class Printf::Compiler
{
 public:
  using ErrorType = Printf::Error;  ///< 前端错误码类型 / Frontend error code type.

  /// 返回不含结尾零字节的源字符串指针 / Return source bytes pointer without NUL
  /// terminator
  [[nodiscard]] static constexpr const char* SourceData() { return Source.Data(); }
  /// 返回不含结尾零字节的源字符串长度 / Return source length without NUL terminator
  [[nodiscard]] static constexpr size_t SourceSize() { return Source.Size(); }

  /// 按源串顺序遍历并产出文本片段与 FormatField / Walk literal and emit spans/fields
  [[nodiscard]] static consteval ErrorType Walk(auto& visitor)
  {
    return Detail::PrintfCompile::WalkSourceAsFormatFields<Source>(visitor);
  }
};
}  // namespace LibXR::Print
