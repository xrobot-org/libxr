/**
 * @file contract_test_common.hpp
 * @brief 子进程 REQUIRE 契约检查辅助 / Fork-isolated REQUIRE contract helper.
 */

#pragma once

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

  int status = 0;
  TEST_ASSERT(waitpid(child, &status, 0) == child);
  TEST_ASSERT(WIFEXITED(status) && WEXITSTATUS(status) == EXIT_REQUIRE_HIT);
}
#endif
}  // namespace LibXRTest
