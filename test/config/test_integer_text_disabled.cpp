#include "print_config_reset.hpp"
#define LIBXR_PRINT_ENABLE_INTEGER 0
#define LIBXR_PRINT_ENABLE_TEXT 0
#include "print_config_probe.hpp"

using LibXR::Print::Printf;
using LibXR::Print::Detail::FormatFrontend::Error;
using namespace LibXRPrintConfigTest;

static_assert(!LibXR::Format<"{}">::Matches<int>() &&
              !LibXR::Format<"{:c}">::Matches<char>() &&
              !LibXR::Format<"{:s}">::Matches<const char*>());
static_assert(FormatCompileError<"{}", int>() == Error::ARGUMENT_TYPE_MISMATCH);
static_assert(FormatCompileError<"{:c}", char>() == Error::ARGUMENT_TYPE_MISMATCH);
static_assert(FormatCompileError<"{:s}", const char*>() == Error::ARGUMENT_TYPE_MISMATCH);
static_assert(PrintfSourceError<"%d">() == Printf::Error::INVALID_SPECIFIER &&
              PrintfSourceError<"%c">() == Printf::Error::INVALID_SPECIFIER &&
              PrintfSourceError<"%s">() == Printf::Error::INVALID_SPECIFIER);
static_assert(LibXR::Format<"{:p}">::Matches<const void*>() &&
              LibXR::Format<"{:.1f}">::Matches<float>());
static_assert(PrintfSourceError<"%p">() == Printf::Error::NONE &&
              PrintfSourceError<"%.1f">() == Printf::Error::NONE);
