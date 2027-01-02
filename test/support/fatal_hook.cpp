/**
 * @file fatal_hook.cpp
 * @brief 宿主测试致命错误拦截钩子实现 / Implementation of the host-test fatal hook.
 */

#if defined(LIBXR_TEST_FATAL_HOOK_SHARED)
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <dlfcn.h>
#endif

#include <unistd.h>

#include <atomic>
#include <cstdint>

#include "fatal_hook.hpp"
#include "test_assert.hpp"

namespace
{
std::atomic<int> fatal_exit_code{-1};
}  // namespace

namespace LibXR::TestFatalHook
{
void ArmExitOnFatal(int exit_code) noexcept
{
  TEST_ASSERT(exit_code > 0 && exit_code <= 255);
  fatal_exit_code.store(exit_code, std::memory_order_release);
}

void DisarmExitOnFatal() noexcept
{
  fatal_exit_code.store(-1, std::memory_order_release);
}
}  // namespace LibXR::TestFatalHook

#if defined(LIBXR_TEST_FATAL_HOOK_SHARED)

namespace
{
using FatalEntryFn = void (*)(const char*, uint32_t, bool);

void DispatchShared(const char* symbol_name, const char* file, uint32_t line, bool in_isr)
{
  const int code = fatal_exit_code.load(std::memory_order_acquire);
  if (code >= 0)
  {
    _exit(code);
  }
  const auto real_fn = reinterpret_cast<FatalEntryFn>(dlsym(RTLD_NEXT, symbol_name));
  if (real_fn != nullptr)
  {
    real_fn(file, line, in_isr);
  }
  _exit(127);
}
}  // namespace

extern "C" void libxr_fatal_error(const char* file, uint32_t line, bool in_isr)
{
  DispatchShared("libxr_fatal_error", file, line, in_isr);
}

extern "C" void libxr_fatal_error_and_print(const char* file, uint32_t line, bool in_isr)
{
  DispatchShared("libxr_fatal_error_and_print", file, line, in_isr);
}

#else

extern "C" void __real_libxr_fatal_error(const char* file, uint32_t line, bool in_isr);
extern "C" void __real_libxr_fatal_error_and_print(const char* file, uint32_t line,
                                                   bool in_isr);

extern "C" void __wrap_libxr_fatal_error(const char* file, uint32_t line, bool in_isr)
{
  const int code = fatal_exit_code.load(std::memory_order_acquire);
  if (code >= 0)
  {
    _exit(code);
  }
  __real_libxr_fatal_error(file, line, in_isr);
}

extern "C" void __wrap_libxr_fatal_error_and_print(const char* file, uint32_t line,
                                                   bool in_isr)
{
  const int code = fatal_exit_code.load(std::memory_order_acquire);
  if (code >= 0)
  {
    _exit(code);
  }
  __real_libxr_fatal_error_and_print(file, line, in_isr);
}

#endif
