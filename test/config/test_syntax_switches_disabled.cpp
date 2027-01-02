#include "print_config_reset.hpp"
#define LIBXR_PRINT_ENABLE_WIDTH 0
#define LIBXR_PRINT_ENABLE_PRECISION 0
#define LIBXR_PRINT_ENABLE_ALTERNATE 0
#define LIBXR_PRINT_ENABLE_EXPLICIT_ARGUMENT_INDEXING 0
#include "print_config_probe.hpp"

using LibXR::Print::Printf;
using LibXR::Print::Detail::FormatFrontend::Error;
using namespace LibXRPrintConfigTest;

static_assert(LibXR::Format<"{}">::Matches<int>() &&
              LibXR::Format<"{:d}">::Matches<int>() &&
              LibXR::Format<"{:f}">::Matches<float>() &&
              PrintfSourceError<"%d %f %%">() == Printf::Error::NONE);
static_assert(FormatSourceError<"{:5d}">() == Error::INVALID_SPECIFIER &&
              FormatSourceError<"{:.2f}">() == Error::INVALID_SPECIFIER &&
              FormatSourceError<"{:#x}">() == Error::INVALID_SPECIFIER &&
              FormatSourceError<"{0}">() == Error::MANUAL_INDEXING_DISABLED &&
              FormatSourceError<"{1:d}">() == Error::MANUAL_INDEXING_DISABLED);
static_assert(PrintfSourceError<"%5d">() == Printf::Error::INVALID_SPECIFIER &&
              PrintfSourceError<"%.2f">() == Printf::Error::INVALID_SPECIFIER &&
              PrintfSourceError<"%#x">() == Printf::Error::INVALID_SPECIFIER &&
              PrintfSourceError<"%1$d">() == Printf::Error::POSITIONAL_ARGUMENT_DISABLED);
