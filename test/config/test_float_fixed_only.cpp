#include "print_config_reset.hpp"
#define LIBXR_PRINT_FLOAT_ENABLE_DOUBLE 0
#define LIBXR_PRINT_FLOAT_ENABLE_SCIENTIFIC 0
#define LIBXR_PRINT_FLOAT_ENABLE_GENERAL 0
#define LIBXR_PRINT_FLOAT_ENABLE_LONG_DOUBLE 0
#include "print_config_probe.hpp"

using LibXR::Print::FormatPackKind;
using LibXR::Print::Printf;
using LibXR::Print::Detail::FormatFrontend::Error;
using namespace LibXRPrintConfigTest;

static_assert(!LibXR::Print::Config::ENABLE_FLOAT_DOUBLE);
static_assert(LibXR::Format<"{}">::Matches<float>() &&
              LibXR::Format<"{:.2f}">::Matches<float>() &&
              LibXR::Format<"{:.2F}">::Matches<double>());
static_assert(!LibXR::Format<"{:.2e}">::Matches<float>() &&
              !LibXR::Format<"{:g}">::Matches<double>() &&
              !LibXR::Format<"{:.2f}">::Matches<long double>());
static_assert(FormatCompileError<"{:.2e}", float>() == Error::ARGUMENT_TYPE_MISMATCH);
static_assert(FormatCompileError<"{:g}", double>() == Error::ARGUMENT_TYPE_MISMATCH);
static_assert(FormatCompileError<"{:.2f}", long double>() ==
              Error::ARGUMENT_TYPE_MISMATCH);
static_assert(PrintfSourceError<"%f">() == Printf::Error::NONE &&
              PrintfSourceError<"%F">() == Printf::Error::NONE);
static_assert(PrintfSourceError<"%e">() == Printf::Error::INVALID_SPECIFIER &&
              PrintfSourceError<"%g">() == Printf::Error::INVALID_SPECIFIER &&
              PrintfSourceError<"%Lf">() == Printf::Error::INVALID_SPECIFIER);
static_assert(Printf::Matches<"%f", float>() && Printf::Matches<"%f", double>());

using BraceDoubleFixed = LibXR::Format<"{:.2f}">::Compiled<double>;
using PrintfDoubleFixed = decltype(Printf::Build<"%f">());
static_assert(BraceDoubleFixed::ArgumentList()[0].pack == FormatPackKind::F32);
static_assert(PrintfDoubleFixed::ArgumentList()[0].pack == FormatPackKind::F32);
