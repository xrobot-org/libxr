/**
 * @file test_float_precision_limit.cpp
 * @brief 编译检查：两种格式前端按配置限制浮点精度。 /
 * Compile check: both frontends enforce the configured float precision limit.
 *
 * 接受零到两位精度，三位精度应返回指定错误。
 * Accepts precision zero through two and checks the error for precision three.
 */

#include "print_config_reset.hpp"

#define LIBXR_PRINT_ENABLE_INTEGER 1
#define LIBXR_PRINT_ENABLE_TEXT 1
#define LIBXR_PRINT_ENABLE_POINTER 1
#define LIBXR_PRINT_ENABLE_FLOAT 1
#define LIBXR_PRINT_INTEGER_ENABLE_BASE8_16 1
#define LIBXR_PRINT_INTEGER_ENABLE_64BIT 1
#define LIBXR_PRINT_FLOAT_ENABLE_FIXED 1
#define LIBXR_PRINT_FLOAT_ENABLE_DOUBLE 1
#define LIBXR_PRINT_FLOAT_ENABLE_SCIENTIFIC 1
#define LIBXR_PRINT_FLOAT_ENABLE_GENERAL 1
#define LIBXR_PRINT_FLOAT_ENABLE_LONG_DOUBLE 1
#define LIBXR_PRINT_FLOAT_MAX_PRECISION 2
#define LIBXR_PRINT_FLOAT_MAX_INTEGER_DIGITS 5
#define LIBXR_PRINT_ENABLE_WIDTH 1
#define LIBXR_PRINT_ENABLE_PRECISION 1
#define LIBXR_PRINT_ENABLE_ALTERNATE 1
#define LIBXR_PRINT_ENABLE_EXPLICIT_ARGUMENT_INDEXING 1

#include "print_config_probe.hpp"

using LibXR::Print::Printf;
using LibXR::Print::Config::MAX_FLOAT_INTEGER_DIGITS;
using LibXR::Print::Config::MAX_FLOAT_PRECISION;
using LibXR::Print::Detail::FormatFrontend::Error;
using namespace LibXRPrintConfigTest;

static_assert(MAX_FLOAT_PRECISION == 2);
static_assert(MAX_FLOAT_INTEGER_DIGITS == 5);

// Brace 前端：0..2 位精度可用，3 位精度被配置上限拒绝。
// Brace frontend: precision 0..2 is accepted; precision 3 exceeds the configured limit.
static_assert(LibXR::Format<"{:.0f}">::Matches<float>());
static_assert(LibXR::Format<"{:.2f}">::Matches<float>());
static_assert(LibXR::Format<"{:.2e}">::Matches<double>());
static_assert(LibXR::Format<"{:.2g}">::Matches<double>());
static_assert(!LibXR::Format<"{:.3f}">::Matches<float>());
static_assert(!LibXR::Format<"{:.3e}">::Matches<double>());
static_assert(!LibXR::Format<"{:.3g}">::Matches<double>());
static_assert(FormatCompileError<"{:.3f}", float>() ==
              Error::FLOAT_PRECISION_LIMIT_EXCEEDED);
static_assert(FormatCompileError<"{:.3e}", double>() ==
              Error::FLOAT_PRECISION_LIMIT_EXCEEDED);
static_assert(FormatCompileError<"{:.3g}", double>() ==
              Error::FLOAT_PRECISION_LIMIT_EXCEEDED);

// Printf 前端：同一上限应在 printf source analysis 中得到相同错误类别。
// Printf frontend: the same limit should surface as the corresponding source-analysis
// error.
static_assert(PrintfSourceError<"%.0f">() == Printf::Error::NONE);
static_assert(PrintfSourceError<"%.2f">() == Printf::Error::NONE);
static_assert(PrintfSourceError<"%.2e">() == Printf::Error::NONE);
static_assert(PrintfSourceError<"%.2g">() == Printf::Error::NONE);
static_assert(PrintfSourceError<"%.3f">() ==
              Printf::Error::FLOAT_PRECISION_LIMIT_EXCEEDED);
static_assert(PrintfSourceError<"%.3e">() ==
              Printf::Error::FLOAT_PRECISION_LIMIT_EXCEEDED);
static_assert(PrintfSourceError<"%.3g">() ==
              Printf::Error::FLOAT_PRECISION_LIMIT_EXCEEDED);
