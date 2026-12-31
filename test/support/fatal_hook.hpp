#pragma once

/**
 * @file fatal_hook.hpp
 * @brief 宿主测试致命错误拦截钩子 / Host-test fatal-error interception hook.
 *
 * 通过链接器 `--wrap`（静态/OBJECT 构建）或动态符号插桩（共享库构建）拦截
 * `libxr_fatal_error` 与 `libxr_fatal_error_and_print`：在子进程触发预设退出码时
 * 直接 `_exit`，未启用时转发至真实实现。
 * Intercepts `libxr_fatal_error` and `libxr_fatal_error_and_print` via linker
 * `--wrap` (static/OBJECT builds) or dynamic symbol interposition (shared builds):
 * `_exit` with the armed code when enabled in a test child, otherwise forwards to the
 * real implementation.
 */

#if defined(LIBXR_SYSTEM_POSIX_HOST)
#include <sys/wait.h>
#include <unistd.h>

#include <cerrno>
#include <cstdio>
#include <utility>

#include "test_assert.hpp"
#endif

namespace LibXR::TestFatalHook
{
/**
 * @brief 启用致命入口拦截，并在命中时以指定退出码退出 / Arm fatal-entry exit.
 * @param exit_code 命中时传递给 `_exit` 的退出码，范围为 `[1, 255]` / Exit code
 *                  passed to `_exit` on fatal hit, in `[1, 255]`.
 */
void ArmExitOnFatal(int exit_code) noexcept;

/**
 * @brief 关闭致命入口拦截，恢复转发至真实实现 / Disarm fatal-entry interception.
 */
void DisarmExitOnFatal() noexcept;

#if defined(LIBXR_SYSTEM_POSIX_HOST)
template <typename Fn>
inline bool EndsWithHookFatal(Fn&& fn)
{
  constexpr int FATAL_EXIT = 77;
  std::fflush(nullptr);
  const pid_t child = fork();
  TEST_ASSERT(child >= 0);
  if (child == 0)
  {
    ArmExitOnFatal(FATAL_EXIT);
    fn();
    _exit(0);
  }

  int status = 0;
  pid_t waited = 0;
  do
  {
    waited = waitpid(child, &status, 0);
  } while (waited == -1 && errno == EINTR);
  TEST_ASSERT(waited == child);
  return WIFEXITED(status) && WEXITSTATUS(status) == FATAL_EXIT;
}

template <typename Fn>
inline void ExpectHookFatal(Fn&& fn)
{
  TEST_ASSERT(EndsWithHookFatal(std::forward<Fn>(fn)));
}
#endif
}  // namespace LibXR::TestFatalHook
