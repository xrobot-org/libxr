/**
 * @file test_float_disabled.cpp
 * @brief 编译检查：关闭浮点打印后，两种格式前端都拒绝浮点格式。 /
 * Compile check: both frontends reject float formats when float printing is disabled.
 *
 * 同时确认整数、文本和指针格式仍可用。
 * Also checks that integer, text and pointer formats remain available.
 */

#include "print_config_reset.hpp"

#define LIBXR_PRINT_ENABLE_INTEGER 1
#define LIBXR_PRINT_ENABLE_TEXT 1
#define LIBXR_PRINT_ENABLE_POINTER 1
#define LIBXR_PRINT_ENABLE_FLOAT 0
#define LIBXR_PRINT_INTEGER_ENABLE_BASE8_16 1
#define LIBXR_PRINT_INTEGER_ENABLE_64BIT 1
#define LIBXR_PRINT_FLOAT_ENABLE_FIXED 1
#define LIBXR_PRINT_FLOAT_ENABLE_DOUBLE 1
#define LIBXR_PRINT_FLOAT_ENABLE_SCIENTIFIC 1
#define LIBXR_PRINT_FLOAT_ENABLE_GENERAL 1
#define LIBXR_PRINT_FLOAT_ENABLE_LONG_DOUBLE 1
#define LIBXR_PRINT_ENABLE_WIDTH 1
#define LIBXR_PRINT_ENABLE_PRECISION 1
#define LIBXR_PRINT_ENABLE_ALTERNATE 1
#define LIBXR_PRINT_ENABLE_EXPLICIT_ARGUMENT_INDEXING 1

#include "print_config_probe.hpp"

using LibXR::Print::Printf;
using LibXR::Print::Config::ENABLE_FLOAT;
using LibXR::Print::Config::ENABLE_FLOAT_FIXED;
using LibXR::Print::Config::ENABLE_FLOAT_GENERAL;
using LibXR::Print::Config::ENABLE_FLOAT_SCIENTIFIC;
using LibXR::Print::Detail::FormatFrontend::Error;
using namespace LibXRPrintConfigTest;

static_assert(!ENABLE_FLOAT);
static_assert(!ENABLE_FLOAT_FIXED);
static_assert(!ENABLE_FLOAT_SCIENTIFIC);
static_assert(!ENABLE_FLOAT_GENERAL);

// Brace 前端：所有浮点 presentation 都被总开关挡住。
// Brace frontend: every float presentation is blocked by the master switch.
static_assert(!LibXR::Format<"{}">::Matches<float>());
static_assert(!LibXR::Format<"{:.1f}">::Matches<float>());
static_assert(!LibXR::Format<"{:.1e}">::Matches<double>());
static_assert(!LibXR::Format<"{:g}">::Matches<double>());
static_assert(FormatCompileError<"{:.1f}", float>() == Error::ARGUMENT_TYPE_MISMATCH);
static_assert(FormatCompileError<"{:.1e}", double>() == Error::ARGUMENT_TYPE_MISMATCH);
static_assert(FormatCompileError<"{:g}", double>() == Error::ARGUMENT_TYPE_MISMATCH);

// Printf 前端：浮点说明符在 source analysis 阶段即不可用。
// Printf frontend: float specifiers are unavailable during source analysis.
static_assert(PrintfSourceError<"%f">() == Printf::Error::INVALID_SPECIFIER);
static_assert(PrintfSourceError<"%e">() == Printf::Error::INVALID_SPECIFIER);
static_assert(PrintfSourceError<"%g">() == Printf::Error::INVALID_SPECIFIER);
static_assert(PrintfSourceError<"%Lf">() == Printf::Error::INVALID_SPECIFIER);

// 非浮点格式仍可用，确认不是探针或 include 配置整体坏掉。
// Non-float formats remain usable, proving the profile and probes are otherwise live.
static_assert(LibXR::Format<"{}">::Matches<int>());
static_assert(LibXR::Format<"{:s}">::Matches<const char*>());
static_assert(LibXR::Format<"{:p}">::Matches<const void*>());
static_assert(PrintfSourceError<"%d %s %p">() == Printf::Error::NONE);
