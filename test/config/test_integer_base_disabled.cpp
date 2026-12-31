#include "print_config_reset.hpp"
#define LIBXR_PRINT_INTEGER_ENABLE_BASE8_16 0
#include "print_config_probe.hpp"

using LibXR::Print::Printf;
using LibXR::Print::Detail::FormatFrontend::Error;
using namespace LibXRPrintConfigTest;

static_assert(LibXR::Format<"{}">::Matches<int>() &&
              LibXR::Format<"{:d}">::Matches<unsigned int>());
static_assert(!LibXR::Format<"{:b}">::Matches<unsigned int>() &&
              !LibXR::Format<"{:o}">::Matches<unsigned int>() &&
              !LibXR::Format<"{:x}">::Matches<unsigned int>());
static_assert(FormatCompileError<"{:b}", unsigned int>() ==
              Error::ARGUMENT_TYPE_MISMATCH);
static_assert(FormatCompileError<"{:o}", unsigned int>() ==
              Error::ARGUMENT_TYPE_MISMATCH);
static_assert(FormatCompileError<"{:x}", unsigned int>() ==
              Error::ARGUMENT_TYPE_MISMATCH);
static_assert(PrintfSourceError<"%d">() == Printf::Error::NONE &&
              PrintfSourceError<"%u">() == Printf::Error::NONE);
static_assert(PrintfSourceError<"%b">() == Printf::Error::INVALID_SPECIFIER &&
              PrintfSourceError<"%o">() == Printf::Error::INVALID_SPECIFIER &&
              PrintfSourceError<"%x">() == Printf::Error::INVALID_SPECIFIER);
