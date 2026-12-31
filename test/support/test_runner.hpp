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
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "driver_async_condition.hpp"
#include "libxr_assert.hpp"
#include "libxr_def.hpp"
#include "libxr_system.hpp"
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
  bool platform_init = false;
  // 默认运行是否包含；Fuzz/Replay 等独立 CTest 用例设为 false。
  // Included in default no-arg run; false for cases registered as separate CTests.
  bool in_default = true;
};

struct CaseOptions
{
  bool isolated = false;
  bool platform_init = false;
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

template <void (*Fn)()>
constexpr GroupedTestCase Case(const char* group, const char* name, CaseOptions opts = {})
{
  return {group,
          {name, &RunVoidEntry<Fn>, opts.isolated, opts.platform_init, opts.in_default}};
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
  const char* selected_cases[MAX_FILTERS] = {};
  size_t selected_case_count = 0;
  const char* excluded_cases[MAX_FILTERS] = {};
  size_t excluded_case_count = 0;
  const char* selected_groups[MAX_FILTERS] = {};
  size_t selected_group_count = 0;
  const char* excluded_groups[MAX_FILTERS] = {};
  size_t excluded_group_count = 0;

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
      if (selected_case_count >= MAX_FILTERS)
      {
        std::fprintf(stderr, "Too many --case filters (max %zu)\n", MAX_FILTERS);
        return 2;
      }
      selected_cases[selected_case_count++] = argv[++i];
    }
    else if (std::strcmp(argv[i], "--exclude-case") == 0 && i + 1 < argc)
    {
      if (excluded_case_count >= MAX_FILTERS)
      {
        std::fprintf(stderr, "Too many --exclude-case filters (max %zu)\n", MAX_FILTERS);
        return 2;
      }
      excluded_cases[excluded_case_count++] = argv[++i];
    }
    else if (std::strcmp(argv[i], "--group") == 0 && i + 1 < argc)
    {
      if (selected_group_count >= MAX_FILTERS)
      {
        std::fprintf(stderr, "Too many --group filters (max %zu)\n", MAX_FILTERS);
        return 2;
      }
      selected_groups[selected_group_count++] = argv[++i];
    }
    else if (std::strcmp(argv[i], "--exclude-group") == 0 && i + 1 < argc)
    {
      if (excluded_group_count >= MAX_FILTERS)
      {
        std::fprintf(stderr, "Too many --exclude-group filters (max %zu)\n", MAX_FILTERS);
        return 2;
      }
      excluded_groups[excluded_group_count++] = argv[++i];
    }
    else if (std::strcmp(argv[i], "--direct-case") == 0 && i + 1 < argc)
    {
      direct = true;
      selected_case_count = 1;
      selected_cases[0] = argv[++i];
    }
    else
    {
      std::fprintf(stderr,
                   "Usage: %s [--case NAME | --exclude-case NAME | --group GROUP | "
                   "--exclude-group GROUP | --all] [--no-platform-init]\n",
                   argv[0]);
      return 2;
    }
  }

  auto contains = [](const char* const* list, size_t count, const char* value) -> bool
  {
    for (size_t i = 0; i < count; ++i)
    {
      if (std::strcmp(list[i], value) == 0)
      {
        return true;
      }
    }
    return false;
  };

  auto case_exists = [&](const char* name) -> bool
  {
    for (const auto& entry : cases)
    {
      if (std::strcmp(entry.test_case.name, name) == 0)
      {
        return true;
      }
    }
    return false;
  };

  auto group_exists = [&](const char* group) -> bool
  {
    for (const auto& entry : cases)
    {
      if (std::strcmp(entry.group, group) == 0)
      {
        return true;
      }
    }
    return false;
  };

  for (size_t i = 0; i < selected_case_count; ++i)
  {
    if (!case_exists(selected_cases[i]))
    {
      std::fprintf(stderr, "Unknown test case: %s\n", selected_cases[i]);
      return 2;
    }
  }
  for (size_t i = 0; i < excluded_case_count; ++i)
  {
    if (!case_exists(excluded_cases[i]))
    {
      std::fprintf(stderr, "Unknown test case: %s\n", excluded_cases[i]);
      return 2;
    }
  }
  for (size_t i = 0; i < selected_group_count; ++i)
  {
    if (!group_exists(selected_groups[i]))
    {
      std::fprintf(stderr, "Unknown test group: %s\n", selected_groups[i]);
      return 2;
    }
  }
  for (size_t i = 0; i < excluded_group_count; ++i)
  {
    if (!group_exists(excluded_groups[i]))
    {
      std::fprintf(stderr, "Unknown test group: %s\n", excluded_groups[i]);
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

  const bool has_selection = (selected_case_count > 0 || selected_group_count > 0);
  unsigned executed = 0;
  const char* current_group = nullptr;
  for (const auto& entry : cases)
  {
    if (has_selection)
    {
      const bool case_match =
          contains(selected_cases, selected_case_count, entry.test_case.name);
      const bool group_match =
          contains(selected_groups, selected_group_count, entry.group);
      if (!case_match && !group_match)
      {
        continue;
      }
    }
    else if (!run_all && !entry.test_case.in_default)
    {
      continue;
    }

    if (contains(excluded_cases, excluded_case_count, entry.test_case.name) ||
        contains(excluded_groups, excluded_group_count, entry.group))
    {
      continue;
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
    std::fprintf(stderr, "No matching test cases selected.\n");
    return 2;
  }

  std::fprintf(stderr, "All %u tests completed.\n", executed);
  std::fflush(stderr);
  std::exit(0);
}

}  // namespace LibXRTest
