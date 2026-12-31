/**
 * @file test_runner.hpp
 * @brief 测试执行器公共实现 / Shared test runner implementation.
 *
 * 支持按名称选择、子进程隔离和跳过 PlatformInit，并把断言失败传回 CTest。
 * Supports case selection, fork+exec isolation, skipping PlatformInit, and propagating
 * assertion failures back to CTest.
 */

#pragma once

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "driver_async_condition.hpp"
#include "libxr.hpp"
#include "test_assert.hpp"

#if defined(LIBXR_SYSTEM_POSIX_HOST)
#include <sys/wait.h>
#include <unistd.h>
#endif

namespace LibXRTest
{

struct TestCase
{
  const char* name;
  int (*function)();
  // 常驻线程或全局状态会影响后续用例时，设为 true，在 exec 后的新进程中运行。
  // Run in a fresh process when permanent workers or global state affect later cases.
  bool isolated = false;
  // 内部要 fork 或接管 STDIO 写端的用例跳过 PlatformInit。
  // Skip PlatformInit for cases that fork internally or hijack the STDIO writer.
  bool platform_init = true;
  // 默认运行是否包含；Fuzz/Replay 等独立 CTest 用例设为 false。
  // Included in default no-arg run; false for cases registered as separate CTests.
  bool in_default = true;
};

struct GroupedTestCase
{
  const char* group;
  TestCase test_case;
};

template <void (*Fn)()>
int RunVoidEntry()
{
  Fn();
  return 0;
}

inline const char* current_test_name = nullptr;

inline void RunCaseEntry(const TestCase& test_case, bool direct, bool allow_platform_init)
{
  current_test_name = test_case.name;

  if (direct || !test_case.isolated)
  {
    static bool initialized = false;
    if (allow_platform_init && test_case.platform_init && !initialized)
    {
      LibXR::PlatformInit();
      initialized = true;
    }
    TEST_ASSERT(test_case.function() == 0);
    return;
  }

#if defined(LIBXR_SYSTEM_POSIX_HOST)
  std::fflush(nullptr);
  const pid_t child = fork();
  TEST_ASSERT(child >= 0);

  if (child == 0)
  {
    if (!allow_platform_init || !test_case.platform_init)
    {
      execl("/proc/self/exe", "test", "--direct-case", test_case.name,
            "--no-platform-init", static_cast<char*>(nullptr));
    }
    else
    {
      execl("/proc/self/exe", "test", "--direct-case", test_case.name,
            static_cast<char*>(nullptr));
    }
    _exit(127);
  }

  int status = 0;
  pid_t waited = 0;
  do
  {
    waited = waitpid(child, &status, 0);
  } while (waited == -1 && errno == EINTR);
  TEST_ASSERT(waited == child);
  TEST_ASSERT(WIFEXITED(status));
  TEST_ASSERT(WEXITSTATUS(status) == 0);
#else
  TEST_ASSERT(false);
#endif
}

template <size_t N>
int RunTestMain(int argc, char** argv, const GroupedTestCase (&cases)[N],
                const char* suite_label)
{
  constexpr size_t MAX_FILTERS = 32;
  bool direct = false;
  bool allow_platform_init = true;
  bool run_all = false;
  const char* selected[MAX_FILTERS] = {};
  size_t selected_count = 0;
  const char* excluded[MAX_FILTERS] = {};
  size_t excluded_count = 0;

  for (int i = 1; i < argc; ++i)
  {
    if (std::strcmp(argv[i], "--no-platform-init") == 0)
    {
      allow_platform_init = false;
    }
    else if (std::strcmp(argv[i], "--all") == 0)
    {
      run_all = true;
    }
    else if (std::strcmp(argv[i], "--case") == 0 && i + 1 < argc)
    {
      if (selected_count >= MAX_FILTERS)
      {
        std::fprintf(stderr, "Too many --case filters (max %zu)\n", MAX_FILTERS);
        return 2;
      }
      selected[selected_count++] = argv[++i];
    }
    else if (std::strcmp(argv[i], "--exclude-case") == 0 && i + 1 < argc)
    {
      if (excluded_count >= MAX_FILTERS)
      {
        std::fprintf(stderr, "Too many --exclude-case filters (max %zu)\n", MAX_FILTERS);
        return 2;
      }
      excluded[excluded_count++] = argv[++i];
    }
    else if (std::strcmp(argv[i], "--direct-case") == 0 && i + 1 < argc)
    {
      direct = true;
      selected_count = 1;
      selected[0] = argv[++i];
    }
    else
    {
      std::fprintf(stderr,
                   "Usage: %s [--case NAME | --exclude-case NAME | --all] "
                   "[--no-platform-init]\n",
                   argv[0]);
      return 2;
    }
  }

  auto err_cb = LibXR::Assert::FatalCallback::Create(
      [](bool in_isr, void* arg, const char* file, uint32_t line)
      {
        UNUSED(in_isr);
        UNUSED(arg);
        std::fprintf(stderr, "%s:%u: product assertion failed in [%s].\n",
                     file ? file : "(no location)", static_cast<unsigned>(line),
                     current_test_name ? current_test_name : "startup");
        std::fflush(stderr);
        std::abort();
      },
      reinterpret_cast<void*>(0));

  LibXR::Assert::RegisterFatalErrorCallback(err_cb);
  LibXR::DriverAsyncCondition::RegisterTickSource();

  if (!direct)
  {
    std::fprintf(stderr, "Running %s...\n", suite_label);
    std::fflush(stderr);
  }

  unsigned executed = 0;
  const char* current_group = nullptr;
  for (const auto& entry : cases)
  {
    if (selected_count > 0)
    {
      bool matched = false;
      for (size_t i = 0; i < selected_count; ++i)
      {
        if (std::strcmp(selected[i], entry.test_case.name) == 0)
        {
          matched = true;
          break;
        }
      }
      if (!matched)
      {
        continue;
      }
    }
    else if (!run_all && !entry.test_case.in_default)
    {
      continue;
    }

    if (excluded_count > 0)
    {
      bool excluded_match = false;
      for (size_t i = 0; i < excluded_count; ++i)
      {
        if (std::strcmp(excluded[i], entry.test_case.name) == 0)
        {
          excluded_match = true;
          break;
        }
      }
      if (excluded_match)
      {
        continue;
      }
    }

    if (!direct &&
        (current_group == nullptr || std::strcmp(current_group, entry.group) != 0))
    {
      current_group = entry.group;
      std::fprintf(stderr, "Test Group [%s]\n", current_group);
      std::fflush(stderr);
    }

    RunCaseEntry(entry.test_case, direct, allow_platform_init);
    if (direct)
    {
      std::exit(0);
    }
    ++executed;
    std::fprintf(stderr, "\tTest [%s] Passed.\n", entry.test_case.name);
    std::fflush(stderr);
  }

  if (executed == 0)
  {
    std::fprintf(stderr, "Unknown test case: %s\n",
                 selected_count > 0 ? selected[0] : "");
    return 2;
  }

  std::fprintf(stderr, "All %u tests completed.\n", executed);
  std::fflush(stderr);
  std::exit(0);
}

}  // namespace LibXRTest
