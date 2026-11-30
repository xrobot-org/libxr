/**
 * @file fatal_hook.cpp
 * @brief 宿主测试致命错误拦截钩子实现 / Implementation of the host-test fatal hook.
 */

#include "fatal_hook.hpp"

#include <unistd.h>

#include <atomic>
#include <cstdint>

namespace
{
std::atomic<int> g_exit_code{-1};
}  // namespace

namespace LibXR::TestFatalHook
{
void ArmExitOnFatal(int exit_code) noexcept
{
  g_exit_code.store(exit_code, std::memory_order_release);
}

void DisarmExitOnFatal() noexcept { g_exit_code.store(-1, std::memory_order_release); }
}  // namespace LibXR::TestFatalHook

extern "C" void __real_libxr_fatal_error(const char* file, uint32_t line, bool in_isr);
extern "C" void __real_libxr_fatal_error_and_print(const char* file, uint32_t line,
                                                   bool in_isr);

extern "C" void __wrap_libxr_fatal_error(const char* file, uint32_t line, bool in_isr)
{
  const int code = g_exit_code.load(std::memory_order_acquire);
  if (code >= 0)
  {
    _exit(code);
  }
  __real_libxr_fatal_error(file, line, in_isr);
}

extern "C" void __wrap_libxr_fatal_error_and_print(const char* file, uint32_t line,
                                                   bool in_isr)
{
  const int code = g_exit_code.load(std::memory_order_acquire);
  if (code >= 0)
  {
    _exit(code);
  }
  __real_libxr_fatal_error_and_print(file, line, in_isr);
}
