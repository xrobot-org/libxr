#include "print_config_reset.hpp"
#define LIBXR_PRINT_ENABLE_FLOAT 0
#include "print_config_probe.hpp"

using LibXR::Print::Printf;
using LibXR::Print::Config::ENABLE_FLOAT;
using LibXR::Print::Config::ENABLE_FLOAT_FIXED;
using LibXR::Print::Config::ENABLE_FLOAT_GENERAL;
using LibXR::Print::Config::ENABLE_FLOAT_SCIENTIFIC;
using LibXR::Print::Detail::FormatFrontend::Error;
using namespace LibXRPrintConfigTest;

static_assert(!ENABLE_FLOAT && !ENABLE_FLOAT_FIXED && !ENABLE_FLOAT_SCIENTIFIC &&
              !ENABLE_FLOAT_GENERAL);
static_assert(!LibXR::Format<"{}">::Matches<float>());
static_assert(!LibXR::Format<"{:.1f}">::Matches<float>());
static_assert(!LibXR::Format<"{:.1e}">::Matches<double>());
static_assert(!LibXR::Format<"{:g}">::Matches<double>());
static_assert(FormatCompileError<"{:.1f}", float>() == Error::ARGUMENT_TYPE_MISMATCH);
static_assert(FormatCompileError<"{:.1e}", double>() == Error::ARGUMENT_TYPE_MISMATCH);
static_assert(FormatCompileError<"{:g}", double>() == Error::ARGUMENT_TYPE_MISMATCH);
static_assert(PrintfSourceError<"%f">() == Printf::Error::INVALID_SPECIFIER);
static_assert(PrintfSourceError<"%e">() == Printf::Error::INVALID_SPECIFIER);
static_assert(PrintfSourceError<"%g">() == Printf::Error::INVALID_SPECIFIER);
static_assert(PrintfSourceError<"%Lf">() == Printf::Error::INVALID_SPECIFIER);
static_assert(LibXR::Format<"{}">::Matches<int>() &&
              LibXR::Format<"{:s}">::Matches<const char*>() &&
              LibXR::Format<"{:p}">::Matches<const void*>());
static_assert(PrintfSourceError<"%d %s %p">() == Printf::Error::NONE);
