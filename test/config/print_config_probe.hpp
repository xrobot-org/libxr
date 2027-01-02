/**
 * @file print_config_probe.hpp
 * @brief 打印配置编译检查使用的默认宏与错误查询函数。 /
 * Default print config macros and error-query helpers for compile checks.
 */

#pragma once

#ifndef LIBXR_PRINT_ENABLE_INTEGER
#define LIBXR_PRINT_ENABLE_INTEGER 1
#endif
#ifndef LIBXR_PRINT_ENABLE_TEXT
#define LIBXR_PRINT_ENABLE_TEXT 1
#endif
#ifndef LIBXR_PRINT_ENABLE_POINTER
#define LIBXR_PRINT_ENABLE_POINTER 1
#endif
#ifndef LIBXR_PRINT_ENABLE_FLOAT
#define LIBXR_PRINT_ENABLE_FLOAT 1
#endif
#ifndef LIBXR_PRINT_INTEGER_ENABLE_BASE8_16
#define LIBXR_PRINT_INTEGER_ENABLE_BASE8_16 1
#endif
#ifndef LIBXR_PRINT_INTEGER_ENABLE_64BIT
#define LIBXR_PRINT_INTEGER_ENABLE_64BIT 1
#endif
#ifndef LIBXR_PRINT_FLOAT_ENABLE_FIXED
#define LIBXR_PRINT_FLOAT_ENABLE_FIXED 1
#endif
#ifndef LIBXR_PRINT_FLOAT_ENABLE_DOUBLE
#define LIBXR_PRINT_FLOAT_ENABLE_DOUBLE 1
#endif
#ifndef LIBXR_PRINT_FLOAT_ENABLE_SCIENTIFIC
#define LIBXR_PRINT_FLOAT_ENABLE_SCIENTIFIC 1
#endif
#ifndef LIBXR_PRINT_FLOAT_ENABLE_GENERAL
#define LIBXR_PRINT_FLOAT_ENABLE_GENERAL 1
#endif
#ifndef LIBXR_PRINT_FLOAT_ENABLE_LONG_DOUBLE
#define LIBXR_PRINT_FLOAT_ENABLE_LONG_DOUBLE 1
#endif
#ifndef LIBXR_PRINT_ENABLE_WIDTH
#define LIBXR_PRINT_ENABLE_WIDTH 1
#endif
#ifndef LIBXR_PRINT_ENABLE_PRECISION
#define LIBXR_PRINT_ENABLE_PRECISION 1
#endif
#ifndef LIBXR_PRINT_ENABLE_ALTERNATE
#define LIBXR_PRINT_ENABLE_ALTERNATE 1
#endif
#ifndef LIBXR_PRINT_ENABLE_EXPLICIT_ARGUMENT_INDEXING
#define LIBXR_PRINT_ENABLE_EXPLICIT_ARGUMENT_INDEXING 1
#endif

#include "print.hpp"

namespace LibXRPrintConfigTest
{
template <LibXR::Print::Text Source>
[[nodiscard]] consteval LibXR::Print::Printf::Error PrintfSourceError()
{
  return LibXR::Print::Detail::PrintfCompile::Analyze<Source>().error;
}

template <LibXR::Print::Text Source>
[[nodiscard]] consteval LibXR::Print::Detail::FormatFrontend::Error FormatSourceError()
{
  return LibXR::Print::Detail::FormatFrontend::Analyze<Source>().error;
}

template <LibXR::Print::Text Source, typename... Args>
[[nodiscard]] consteval LibXR::Print::Detail::FormatFrontend::Error FormatCompileError()
{
  using Frontend = LibXR::Print::Detail::FormatFrontend::Compiler<Source, Args...>;
  return LibXR::Print::FormatCompiler<Frontend>::Compile().compile_error;
}
}  // namespace LibXRPrintConfigTest
