/// `Logger` 的编译期字面量前端选择辅助 / Compile-time literal-frontend selection helpers
/// for `Logger`
namespace Detail::LoggerLiteral
{
/// Logger 字面量前端选择模式 / Logger literal frontend selection mode.
enum class Frontend : uint8_t
{
  AUTO,    ///< 自动选择 brace 或 printf / select brace or printf automatically
  FORMAT,  ///< 强制使用 brace 风格前端 / force brace-style frontend
  PRINTF,  ///< 强制使用 printf 风格前端 / force printf-style frontend

};

/// logger 字面量与可用前端的解析结果 / Result of resolving logger literal against
/// frontends.
enum class Resolution : uint8_t
{
  NONE,       ///< 两个前端都不匹配 / matches neither frontend
  FORMAT,     ///< 选择 brace 风格前端 / select brace-style frontend
  PRINTF,     ///< 选择 printf 风格前端 / select printf-style frontend
  AMBIGUOUS,  ///< 两个前端都可用且都真的使用了自己的语法
              ///< both frontends remain valid and both syntaxes are used
};

/// 判断合法 brace 字面量是否使用了 brace 语法 / Return whether brace literal uses brace
/// syntax.
template <Print::Text Source>
[[nodiscard]] consteval bool UsesFormatSyntax()
{
  for (size_t i = 0; i < Source.Size(); ++i)
  {
    if (Source.data[i] == '{' || Source.data[i] == '}')
    {
      return true;
    }
  }
  return false;
}

/// 判断合法 printf 字面量是否使用了 printf 语法 / Return whether printf literal uses
/// printf syntax.
template <Print::Text Source>
[[nodiscard]] consteval bool UsesPrintfSyntax()
{
  for (size_t i = 0; i < Source.Size(); ++i)
  {
    if (Source.data[i] == '%')
    {
      return true;
    }
  }
  return false;
}

/// 判断 brace 风格源串在源级是否合法 / Return whether brace-style source is valid.
template <Print::Text Source>
[[nodiscard]] consteval bool FormatSourceValid()
{
  return Print::Detail::FormatFrontend::Analyze<Source>().error ==
         Print::Detail::FormatFrontend::Error::NONE;
}

/// 判断 printf 风格源串在源级是否合法 / Return whether printf-style source is valid.
template <Print::Text Source>
[[nodiscard]] consteval bool PrintfSourceValid()
{
  return Print::Detail::PrintfCompile::Analyze<Source>().error ==
         Print::Printf::Error::NONE;
}

/// 判断参数是否被 brace 前端接受（含源串检查） / Return whether args match brace frontend
template <Print::Text Source, typename... Args>
[[nodiscard]] consteval bool FormatMatches()
{
  if constexpr (!FormatSourceValid<Source>())
  {
    return false;
  }
  else
  {
    return LibXR::Format<Source>::template Matches<Args...>();
  }
}

/// 判断参数是否被 printf 前端接受（含源串检查） / Return whether args match printf
/// frontend
template <Print::Text Source, typename... Args>
[[nodiscard]] consteval bool PrintfMatches()
{
  if constexpr (!PrintfSourceValid<Source>())
  {
    return false;
  }
  else
  {
    return Print::Printf::template Matches<Source, Args...>();
  }
}

/// 为 logger 字面量及实参选择前端 / Select logger frontend for literal and arguments.
template <Frontend Forced, Print::Text Source, typename... Args>
[[nodiscard]] consteval Resolution ResolveFrontend()
{
  constexpr bool FORMAT_MATCH = FormatMatches<Source, Args...>();
  constexpr bool PRINTF_MATCH = PrintfMatches<Source, Args...>();

  if constexpr (Forced == Frontend::FORMAT)
  {
    return FORMAT_MATCH ? Resolution::FORMAT : Resolution::NONE;
  }
  else if constexpr (Forced == Frontend::PRINTF)
  {
    return PRINTF_MATCH ? Resolution::PRINTF : Resolution::NONE;
  }
  else if constexpr (FORMAT_MATCH && !PRINTF_MATCH)
  {
    return Resolution::FORMAT;
  }
  else if constexpr (!FORMAT_MATCH && PRINTF_MATCH)
  {
    return Resolution::PRINTF;
  }
  else if constexpr (!FORMAT_MATCH && !PRINTF_MATCH)
  {
    return Resolution::NONE;
  }
  else
  {
    constexpr bool FORMAT_USES_SYNTAX = UsesFormatSyntax<Source>();
    constexpr bool PRINTF_USES_SYNTAX = UsesPrintfSyntax<Source>();

    if constexpr (FORMAT_USES_SYNTAX && !PRINTF_USES_SYNTAX)
    {
      return Resolution::FORMAT;
    }
    else if constexpr (!FORMAT_USES_SYNTAX && PRINTF_USES_SYNTAX)
    {
      return Resolution::PRINTF;
    }
    else if constexpr (!FORMAT_USES_SYNTAX && !PRINTF_USES_SYNTAX)
    {
      return Resolution::FORMAT;
    }
    else
    {
      return Resolution::AMBIGUOUS;
    }
  }
}

/// 校验解析结果后选择最终 logger 前端 / Select final logger frontend after validating
/// resolution.
template <Frontend Forced, Print::Text Source, typename... Args>
[[nodiscard]] consteval Frontend SelectFrontend()
{
  constexpr auto RESOLUTION = ResolveFrontend<Forced, Source, Args...>();

  if constexpr (Forced == Frontend::FORMAT)
  {
    static_assert(
        RESOLUTION == Resolution::FORMAT,
        "LibXR::Logger: XR_FMT(...) literal is not accepted by the brace frontend");
    return Frontend::FORMAT;
  }
  else if constexpr (Forced == Frontend::PRINTF)
  {
    static_assert(
        RESOLUTION == Resolution::PRINTF,
        "LibXR::Logger: XR_PRINTF(...) literal is not accepted by the printf frontend");
    return Frontend::PRINTF;
  }
  else if constexpr (RESOLUTION == Resolution::FORMAT)
  {
    return Frontend::FORMAT;
  }
  else if constexpr (RESOLUTION == Resolution::PRINTF)
  {
    return Frontend::PRINTF;
  }
  else if constexpr (RESOLUTION == Resolution::AMBIGUOUS)
  {
    static_assert(RESOLUTION != Resolution::AMBIGUOUS,
                  "LibXR::Logger: literal is ambiguous between brace and printf "
                  "frontends; use XR_FMT(...) or XR_PRINTF(...)");
    return Frontend::AUTO;
  }
  else
  {
    static_assert(RESOLUTION != Resolution::NONE,
                  "LibXR::Logger: literal matches neither brace nor printf frontend");
    return Frontend::AUTO;
  }
}
}  // namespace Detail::LoggerLiteral
