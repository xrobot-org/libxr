#include "print_config_reset.hpp"
#define LIBXR_PRINT_FLOAT_MAX_PRECISION 2
#define LIBXR_PRINT_FLOAT_MAX_INTEGER_DIGITS 5
#include "print_config_probe.hpp"

using LibXR::Print::Printf;
using LibXR::Print::Detail::FormatFrontend::Error;
using namespace LibXRPrintConfigTest;

static_assert(LibXR::Print::Config::MAX_FLOAT_PRECISION == 2 &&
              LibXR::Print::Config::MAX_FLOAT_INTEGER_DIGITS == 5);
static_assert(LibXR::Format<"{:.0f}">::Matches<float>() &&
              LibXR::Format<"{:.2f}">::Matches<float>() &&
              LibXR::Format<"{:.2e}">::Matches<double>() &&
              LibXR::Format<"{:.2g}">::Matches<double>());
static_assert(!LibXR::Format<"{:.3f}">::Matches<float>() &&
              !LibXR::Format<"{:.3e}">::Matches<double>() &&
              !LibXR::Format<"{:.3g}">::Matches<double>());
static_assert(FormatCompileError<"{:.3f}", float>() ==
              Error::FLOAT_PRECISION_LIMIT_EXCEEDED);
static_assert(FormatCompileError<"{:.3e}", double>() ==
              Error::FLOAT_PRECISION_LIMIT_EXCEEDED);
static_assert(FormatCompileError<"{:.3g}", double>() ==
              Error::FLOAT_PRECISION_LIMIT_EXCEEDED);
static_assert(PrintfSourceError<"%.0f">() == Printf::Error::NONE &&
              PrintfSourceError<"%.2f">() == Printf::Error::NONE &&
              PrintfSourceError<"%.2e">() == Printf::Error::NONE &&
              PrintfSourceError<"%.2g">() == Printf::Error::NONE);
static_assert(PrintfSourceError<"%.3f">() ==
              Printf::Error::FLOAT_PRECISION_LIMIT_EXCEEDED);
static_assert(PrintfSourceError<"%.3e">() ==
              Printf::Error::FLOAT_PRECISION_LIMIT_EXCEEDED);
static_assert(PrintfSourceError<"%.3g">() ==
              Printf::Error::FLOAT_PRECISION_LIMIT_EXCEEDED);
