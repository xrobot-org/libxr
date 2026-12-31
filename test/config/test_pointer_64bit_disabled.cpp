#include "print_config_reset.hpp"
#define LIBXR_PRINT_ENABLE_POINTER 0
#define LIBXR_PRINT_INTEGER_ENABLE_64BIT 0
#include <cstdint>

#include "print_config_probe.hpp"

using LibXR::Print::Printf;
using LibXR::Print::Detail::FormatFrontend::Error;
using namespace LibXRPrintConfigTest;

static_assert(sizeof(unsigned long long) > sizeof(uint32_t));
static_assert(!LibXR::Format<"{}">::Matches<const void*>() &&
              !LibXR::Format<"{:p}">::Matches<const void*>() &&
              !LibXR::Format<"{}">::Matches<unsigned long long>() &&
              !LibXR::Format<"{:x}">::Matches<unsigned long long>());
static_assert(FormatCompileError<"{}", const void*>() == Error::ARGUMENT_TYPE_MISMATCH);
static_assert(FormatCompileError<"{:p}", const void*>() == Error::ARGUMENT_TYPE_MISMATCH);
static_assert(FormatCompileError<"{}", unsigned long long>() ==
              Error::ARGUMENT_TYPE_MISMATCH);
static_assert(FormatCompileError<"{:x}", unsigned long long>() ==
              Error::ARGUMENT_TYPE_MISMATCH);
static_assert(PrintfSourceError<"%p">() == Printf::Error::INVALID_SPECIFIER &&
              PrintfSourceError<"%llu">() == Printf::Error::INVALID_LENGTH &&
              PrintfSourceError<"%llx">() == Printf::Error::INVALID_LENGTH);
static_assert(LibXR::Format<"{}">::Matches<int32_t>() &&
              LibXR::Format<"{:x}">::Matches<uint32_t>() &&
              PrintfSourceError<"%d %u %x">() == Printf::Error::NONE);
