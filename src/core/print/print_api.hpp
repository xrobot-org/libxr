#pragma once

#include <cstddef>
#include <cstring>
#include <limits>
#include <string_view>
#include <utility>

#include "format_surface.hpp"
#include "printf.hpp"
#include "writer.hpp"

namespace LibXR::Print
{
/**
 * @brief print 便捷接口的公开返回值约定 / Public return-value contract for the print
 * convenience surface
 *
 * 像 Write()、FormatTo()、PrintfTo() 这样的 sink 写入接口只返回
 * ErrorCode，只表达成败，不暴露长度。
 * Sink-writing helpers such as Write(), FormatTo(), and PrintfTo() return
 * ErrorCode only and report success or failure without exposing a length.
 *
 * 像 FormatIntoBuffer()、PrintfIntoBuffer() 这样的有界缓冲区接口返回 int；
 * 成功时采用 snprintf 风格的完整长度语义：返回未截断时本应产生的完整字符数，
 * 不含结尾零字节，即使发生截断也如此。运行期错误（包括格式化失败，以及完整长度
 * 已无法放入 int）返回 -1。
 * Bounded-buffer helpers such as FormatIntoBuffer() and PrintfIntoBuffer()
 * return int and follow snprintf-style length semantics on success: the full
 * formatted size excluding the trailing zero byte, even when truncation
 * occurs. Runtime errors, including formatting failures and full sizes that no
 * longer fit in int, are reported as -1.
 *
 * SNPrintf() 保持同样的契约 / SNPrintf() keeps the same contract.
 */

/// @brief 将编译后的格式写入输出端（只返回 sink 写入状态） / Write compiled
/// format to sink (returns sink status only)
template <typename Sink, typename Format, typename... Args>
  requires OutputSink<Sink> && CompiledFormat<std::remove_cvref_t<Format>>
[[nodiscard]] inline ErrorCode Write(Sink& sink, const Format& format, Args&&... args)
{
  using Built = std::remove_cvref_t<Format>;
  return Writer::template RunArgumentOrder<Sink, Built, Built::ArgumentOrder()>(
      sink, format, std::forward<Args>(args)...);
}

/// @brief 将编译格式写入输出端 / Write compiled format to sink
template <OutputSink Sink, typename Format, typename... Args>
[[nodiscard]] inline ErrorCode FormatTo(Sink& sink, const Format& format, Args&&... args)
{
  return Write(sink, format, std::forward<Args>(args)...);
}

/// @brief 将编译期 brace 字面量写入输出端 / Write compile-time brace literal to sink
template <Text Source, OutputSink Sink, typename... Args>
[[nodiscard]] inline ErrorCode FormatTo(Sink& sink, Args&&... args)
{
  constexpr LibXR::Format<Source> FORMAT{};
  return FormatTo(sink, FORMAT, std::forward<Args>(args)...);
}

/// @brief 将编译期 printf 字面量写入输出端 / Write compile-time printf literal to sink
template <Text Source, OutputSink Sink, typename... Args>
[[nodiscard]] inline ErrorCode PrintfTo(Sink& sink, Args&&... args)
{
  constexpr auto FORMAT = Printf::Build<Source>();
  return FormatTo(sink, FORMAT, std::forward<Args>(args)...);
}

/**
 * @brief 将编译格式格式化到有界 char 缓冲区（snprintf 语义） / Format compiled
 *        format into bounded char buffer (snprintf semantics)
 * @return 完整字符数（不含结尾 `\0`，截断也返回完整长度）；出错或 `int` 溢出返回 `-1` /
 *         Full length excluding `\0` even on truncation, or `-1` on error/`int` overflow
 * @note `capacity > 0` 时始终写入结尾 `\0`（最多保留 `capacity - 1` 个字符）；
 *       `capacity == 0` 时 `buffer` 可为空且不写入任何字节。
 *       Always NUL-terminates when `capacity > 0`; `buffer` may be null when
 *       `capacity == 0`.
 */
[[nodiscard]] inline int FormatIntoBuffer(char* buffer, size_t capacity,
                                          const auto& format, auto&&... args)
{
  struct BufferSink
  {
    char* buffer = nullptr;
    size_t retain_limit = 0;
    size_t retained_size = 0;
    size_t total_size = 0;

    [[nodiscard]] ErrorCode Write(std::string_view chunk)
    {
      total_size += chunk.size();

      if (buffer == nullptr || retained_size >= retain_limit)
      {
        return ErrorCode::OK;
      }

      size_t writable = retain_limit - retained_size;
      size_t copy_size = chunk.size() < writable ? chunk.size() : writable;
      if (copy_size > 0)
      {
        std::memcpy(buffer + retained_size, chunk.data(), copy_size);
        retained_size += copy_size;
      }
      return ErrorCode::OK;
    }
  };

  BufferSink sink{
      .buffer = buffer,
      .retain_limit = capacity > 0 ? capacity - 1 : 0,
  };
  auto ec = Write(sink, format, std::forward<decltype(args)>(args)...);
  if (ec != ErrorCode::OK)
  {
    if (capacity > 0 && buffer != nullptr)
    {
      buffer[0] = '\0';
    }
    return -1;
  }

  if (capacity > 0 && buffer != nullptr)
  {
    buffer[sink.retained_size] = '\0';
  }

  if (sink.total_size > static_cast<size_t>(std::numeric_limits<int>::max()))
  {
    return -1;
  }

  return static_cast<int>(sink.total_size);
}

/// @brief 将编译期 brace 字面量格式化到有界缓冲区（snprintf 语义） / Format
/// compile-time brace literal into bounded buffer (snprintf semantics)
template <Text Source, typename... Args>
[[nodiscard]] inline int FormatIntoBuffer(char* buffer, size_t capacity, Args&&... args)
{
  constexpr LibXR::Format<Source> FORMAT{};
  return FormatIntoBuffer(buffer, capacity, FORMAT, std::forward<Args>(args)...);
}

/// @brief 将编译期 printf 字面量格式化到有界缓冲区（snprintf 语义） / Format
/// compile-time printf literal into bounded buffer (snprintf semantics)
template <Text Source, typename... Args>
[[nodiscard]] inline int PrintfIntoBuffer(char* buffer, size_t capacity, Args&&... args)
{
  constexpr auto FORMAT = Printf::Build<Source>();
  return FormatIntoBuffer(buffer, capacity, FORMAT, std::forward<Args>(args)...);
}

/// @brief 基于编译格式的 snprintf 包装（返回完整长度或 `-1`） / snprintf wrapper over
/// compiled format (full length or `-1`)
[[nodiscard]] inline int SNPrintf(char* buffer, size_t capacity, const auto& format,
                                  auto&&... args)
{
  return FormatIntoBuffer(buffer, capacity, format,
                          std::forward<decltype(args)>(args)...);
}

/// @brief 基于编译期 printf 字面量的 snprintf 包装 / snprintf wrapper for compile-time
/// printf literal
template <Text Source, typename... Args>
[[nodiscard]] inline int SNPrintf(char* buffer, size_t capacity, Args&&... args)
{
  constexpr auto FORMAT = Printf::Build<Source>();
  return SNPrintf(buffer, capacity, FORMAT, std::forward<Args>(args)...);
}

}  // namespace LibXR::Print
