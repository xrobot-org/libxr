/**
 * @file contract_test_common.hpp
 * @brief 子进程 REQUIRE 契约检查辅助 / Fork-isolated REQUIRE contract helper.
 */

#pragma once

#include <cerrno>
#include <cstdint>
#include <cstdio>

#include "libxr_assert.hpp"
#include "test_assert.hpp"

#if defined(LIBXR_SYSTEM_POSIX_HOST)
#include <sys/wait.h>
#include <unistd.h>
#endif

namespace LibXRTest
{
#if defined(LIBXR_SYSTEM_POSIX_HOST)
inline int WaitChild(pid_t child)
{
  int status = 0;
  pid_t waited = 0;
  do
  {
    waited = waitpid(child, &status, 0);
  } while (waited == -1 && errno == EINTR);
  TEST_ASSERT(waited == child);
  return status;
}

template <typename Fn>
inline void ExpectRequireFailure(Fn&& fn)
{
  constexpr int EXIT_REQUIRE_HIT = 43;
  constexpr int EXIT_UNEXPECTED = 44;

  std::fflush(nullptr);
  const pid_t child = fork();
  TEST_ASSERT(child >= 0);
  if (child == 0)
  {
    auto cb = LibXR::Assert::FatalCallback::Create(
        [](bool in_isr, int, const char* file, uint32_t line)
        {
          const bool is_require = (!in_isr && file == nullptr && line == 0U);
          _exit(is_require ? EXIT_REQUIRE_HIT : EXIT_UNEXPECTED);
        },
        0);
    LibXR::Assert::RegisterFatalErrorCallback(cb);
    fn();
    _exit(0);
  }

  const int status = WaitChild(child);
  TEST_ASSERT(WIFEXITED(status) && WEXITSTATUS(status) == EXIT_REQUIRE_HIT);
}

template <typename Fn>
inline void ExpectCallbackFatal(bool expect_fatal, Fn&& fn)
{
  constexpr int EXIT_FATAL_HIT = 42;

  std::fflush(nullptr);
  const pid_t child = fork();
  TEST_ASSERT(child >= 0);
  if (child == 0)
  {
    auto cb = LibXR::Assert::FatalCallback::Create(
        [](bool, int code, const char*, uint32_t) { _exit(code); }, EXIT_FATAL_HIT);
    LibXR::Assert::RegisterFatalErrorCallback(cb);
    fn();
    _exit(0);
  }

  const int status = WaitChild(child);
  TEST_ASSERT(WIFEXITED(status) &&
              WEXITSTATUS(status) == (expect_fatal ? EXIT_FATAL_HIT : 0));
}
#endif
}  // namespace LibXRTest
