#pragma once

#include "printf_frontend_binding_base.hpp"
#include "printf_frontend_binding_field.hpp"

namespace SourceSyntax
{
/// 供位置参数分析使用的仅源串临时摘要 / Source-only scratch summary for positional
/// analysis
template <size_t MaxFieldCount>
struct SourceAnalysisScratch
{
  std::array<size_t, MaxFieldCount>
      order{};  ///< 按字段顺序排列的源参数索引 / field-ordered source argument indexes
  size_t field_count = 0;  ///< 已解析的转换项数量 / parsed conversion count
  size_t argument_count =
      0;  ///< 最高引用到的参数个数 / highest referenced argument count
  Error error = Error::NONE;  ///< 首个解析或分析错误 / first parse/analysis error

  /// 访问字面文本片段（分析阶段为空操作） / Visit literal text span (no-op during
  /// analysis)
  [[nodiscard]] consteval Error Text(size_t, size_t) const { return Error::NONE; }

  /// 记录已解析转换的参数引用顺序 / Record argument reference order of a parsed
  /// conversion
  [[nodiscard]] consteval Error Field(const Conversion& conversion)
  {
    order[field_count++] = conversion.arg_index;
    size_t used_argument_count = conversion.arg_index + 1;
    if (used_argument_count > argument_count)
    {
      argument_count = used_argument_count;
    }
    return Error::NONE;
  }
};

/// 最终的源级位置参数或顺序参数摘要 / Final source-level positional or sequential summary
template <size_t FieldCount, size_t ArgCount>
struct SourceAnalysis
{
  std::array<size_t, FieldCount>
      order{};  ///< 按字段顺序排列的源参数索引 / field-ordered source argument indexes
  std::array<FormatArgumentInfo, ArgCount>
      args{};  ///< 按源参数顺序排列的参数元信息 / source-ordered argument metadata
  Error error = Error::NONE;  ///< 首个解析或分析错误 / first parse/analysis error
};

/// 将已解析转换解析成源顺序参数元信息的 visitor / Visitor resolving conversions into
/// argument metadata
template <size_t FieldCount, size_t ArgCount>
struct ResolvedArgumentVisitor
{
  SourceAnalysis<FieldCount, ArgCount>&
      analysis;  ///< 待填充的源顺序参数分析结果 / Source-ordered argument analysis to
                 ///< populate.

  /// 访问字面文本片段（分析阶段为空操作） / Visit literal text span (no-op during
  /// analysis)
  [[nodiscard]] consteval Error Text(size_t, size_t) const { return Error::NONE; }

  /// 记录已解析转换的参数引用顺序 / Record argument reference order of a parsed
  /// conversion
  [[nodiscard]] consteval Error Field(const Conversion& conversion)
  {
    auto field = FieldSelection::BuildFormatField(conversion);
    auto info = FormatArgumentInfo{
        .pack = field.pack,
        .rule = field.rule,
    };
    auto& slot = analysis.args[conversion.arg_index];
    if (slot.rule != FormatArgumentRule::NONE &&
        (slot.rule != info.rule || slot.pack != info.pack))
    {
      return Error::CONFLICTING_ARGUMENT;
    }

    slot = info;
    return Error::NONE;
  }
};

#include "printf_frontend_parser.hpp"

/// 遍历 printf 源串并发射文本片段与转换项 / Walk printf source and emit spans/conversions
[[nodiscard]] consteval Error WalkSource(std::string_view source, auto& visitor)
{
  if (HasEmbeddedNul(source))
  {
    return Error::EMBEDDED_NUL;
  }

  size_t pos = 0;
  size_t text_begin = 0;
  IndexingState indexing{};

  while (pos < source.size())
  {
    if (source[pos] != '%')
    {
      ++pos;
      continue;
    }

    auto error = visitor.Text(text_begin, pos - text_begin);
    if (error != Error::NONE)
    {
      return error;
    }

    if (pos + 1 < source.size() && source[pos + 1] == '%')
    {
      error = visitor.Text(pos, 1);
      if (error != Error::NONE)
      {
        return error;
      }

      pos += 2;
      text_begin = pos;
      continue;
    }

    auto parse_pos = pos;
    Conversion conversion{};
    error = Parse(source, parse_pos, indexing, conversion);
    if (error != Error::NONE)
    {
      return error;
    }

    error = visitor.Field(conversion);
    if (error != Error::NONE)
    {
      return error;
    }

    pos = parse_pos;
    text_begin = pos;
  }

  return visitor.Text(text_begin, source.size() - text_begin);
}

/// 对 printf 字面量执行仅源串分析 / Run source-only analysis for one printf literal
template <Text Source>
[[nodiscard]] consteval auto Analyze()
{
  constexpr auto SCRATCH = []() consteval
  {
    SourceAnalysisScratch<Source.Size()> visitor{};
    visitor.error = WalkSource(std::string_view(Source.Data(), Source.Size()), visitor);
    return visitor;
  }();

  SourceAnalysis<SCRATCH.field_count, SCRATCH.argument_count> result{};
  result.error = SCRATCH.error;
  for (size_t i = 0; i < SCRATCH.field_count; ++i)
  {
    result.order[i] = SCRATCH.order[i];
  }

  if constexpr (SCRATCH.error != Error::NONE)
  {
    return result;
  }
  else
  {
    ResolvedArgumentVisitor<SCRATCH.field_count, SCRATCH.argument_count> visitor{result};
    result.error = WalkSource(std::string_view(Source.Data(), Source.Size()), visitor);
    return result;
  }
}
}  // namespace SourceSyntax
