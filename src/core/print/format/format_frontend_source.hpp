#pragma once

namespace SourceSyntax
{
/// brace 格式字面量的仅源串分析数据 / Source-only analysis data for one brace literal
template <size_t FieldCount>
struct SourceAnalysis
{
  std::array<size_t, FieldCount>
      argument_order{};  ///< 按源串顺序引用的参数索引
                         ///< source-ordered argument references
  size_t required_argument_count =
      0;  ///< 调用点至少需要的参数个数 / minimum call-site argument count
  Error error = Error::NONE;  ///< 首个仅源串解析错误 / first source-only parse error
};

/// 仅源串分析阶段的临时累加器 / Temporary accumulator during source-only analysis
template <size_t MaxFieldCount>
struct SourceAnalysisScratch
{
  std::array<size_t, MaxFieldCount> order{};  ///< 按字段顺序记录参数索引的临时缓冲区
                                              ///< conservative field-order SCRATCH buffer
  size_t field_count = 0;  ///< 已解析的替换字段数量 / parsed replacement-field count
  size_t required_argument_count =
      0;  ///< 调用点至少需要的参数个数 / minimum call-site argument count
  Error error = Error::NONE;  ///< 首个解析错误 / first parse error

  /// 访问字面文本片段（分析阶段为空操作） / Visit literal text span (no-op during
  /// analysis)
  [[nodiscard]] consteval Error Text(size_t, size_t) const { return Error::NONE; }

  /// 记录已解析字段的参数引用顺序 / Record argument reference order of a parsed field
  [[nodiscard]] consteval Error Field(const ParsedField& field)
  {
    order[field_count++] = field.arg_index;
    size_t used_argument_count = field.arg_index + 1;
    if (used_argument_count > required_argument_count)
    {
      required_argument_count = used_argument_count;
    }
    return Error::NONE;
  }
};

#include "format_frontend_parser.hpp"

/// 遍历 brace 源串并发射文本片段与已解析字段 / Walk brace source and emit spans/fields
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
    if (source[pos] == '{')
    {
      if (pos + 1 < source.size() && source[pos + 1] == '{')
      {
        auto error = visitor.Text(text_begin, pos - text_begin);
        if (error != Error::NONE)
        {
          return error;
        }
        error = visitor.Text(pos, 1);
        if (error != Error::NONE)
        {
          return error;
        }
        pos += 2;
        text_begin = pos;
        continue;
      }

      auto error = visitor.Text(text_begin, pos - text_begin);
      if (error != Error::NONE)
      {
        return error;
      }

      ParsedField field{};
      error = ParseField(source, pos, indexing, field);
      if (error != Error::NONE)
      {
        return error;
      }

      error = visitor.Field(field);
      if (error != Error::NONE)
      {
        return error;
      }

      text_begin = pos;
      continue;
    }

    if (source[pos] == '}')
    {
      if (pos + 1 < source.size() && source[pos + 1] == '}')
      {
        auto error = visitor.Text(text_begin, pos - text_begin);
        if (error != Error::NONE)
        {
          return error;
        }
        error = visitor.Text(pos, 1);
        if (error != Error::NONE)
        {
          return error;
        }
        pos += 2;
        text_begin = pos;
        continue;
      }

      return Error::UNMATCHED_BRACE;
    }

    ++pos;
  }

  return visitor.Text(text_begin, source.size() - text_begin);
}

/// 对 brace 字面量执行仅源串分析 / Run source-only analysis for one brace literal
template <Text Source>
[[nodiscard]] consteval auto Analyze()
{
  constexpr auto SCRATCH = []() consteval
  {
    SourceAnalysisScratch<Source.Size()> visitor{};
    visitor.error = WalkSource(std::string_view(Source.Data(), Source.Size()), visitor);
    return visitor;
  }();

  SourceAnalysis<SCRATCH.field_count> result{};
  result.required_argument_count = SCRATCH.required_argument_count;
  result.error = SCRATCH.error;
  for (size_t i = 0; i < SCRATCH.field_count; ++i)
  {
    result.argument_order[i] = SCRATCH.order[i];
  }
  return result;
}
}  // namespace SourceSyntax
