/**
 * @file test_assert.cpp
 * @brief 检查致命错误回调的注册、调用次数、位置和 ISR 标记及致命入口。 /
 * Tests fatal callback registration, dispatch and library fatal entries.
 */

#include "test_assert.hpp"

#include <sys/wait.h>
#include <unistd.h>

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string_view>

#include "libxr_assert.hpp"
#include "libxr_def.hpp"

namespace
{
constexpr int LOCATION_EXIT = 42, NO_LOCATION_EXIT = 43, UNEXPECTED_EXIT = 44;
constexpr const char* DEMO_FILE = "demo.cpp";
constexpr uint32_t DEMO_LINE = 7;

int FatalLocationSeenByCallback(void (*fail)())
{
  std::fflush(nullptr);
  const pid_t child = fork();
  TEST_ASSERT(child >= 0);
  if (child == 0)
  {
    auto cb = LibXR::Assert::FatalCallback::Create(
        [](bool in_isr, int, const char* file, uint32_t line)
        {
          if (in_isr)
          {
            _exit(UNEXPECTED_EXIT);
          }
          if (file == nullptr && line == 0U)
          {
            _exit(NO_LOCATION_EXIT);
          }
          _exit(
              (file != nullptr && std::strcmp(file, DEMO_FILE) == 0 && line == DEMO_LINE)
                  ? LOCATION_EXIT
                  : UNEXPECTED_EXIT);
        },
        0);
    LibXR::Assert::RegisterFatalErrorCallback(cb);
    fail();
    _exit(0);
  }
  int status = 0;
  TEST_ASSERT(waitpid(child, &status, 0) == child && WIFEXITED(status));
  return WEXITSTATUS(status);
}
}  // namespace

void test_assert()
{
  auto old_callback = LibXR::Assert::FatalErrorCallback();
  struct FatalProbe
  {
    int hit_count = 0;
    bool in_isr = true;
    std::string_view file;
    uint32_t line = 0;
  } probe;

  auto callback = LibXR::Assert::FatalCallback::Create(
      [](bool in_isr, FatalProbe* p, const char* file, uint32_t line)
      {
        p->hit_count++;
        p->in_isr = in_isr;
        p->file = file;
        p->line = line;
      },
      &probe);

  LibXR::Assert::RegisterFatalErrorCallback(callback);
  TEST_ASSERT(!LibXR::Assert::FatalErrorCallback().Empty());
  LibXR::Assert::RunFatalErrorCallback(false, "test_assert.cpp", 42);
  TEST_ASSERT(probe.hit_count == 1 && !probe.in_isr && probe.file == "test_assert.cpp" &&
              probe.line == 42);
  LibXR::Assert::RegisterFatalErrorCallback(old_callback);

  TEST_ASSERT(FatalLocationSeenByCallback([] { REQUIRE(false); }) == NO_LOCATION_EXIT);
  TEST_ASSERT(FatalLocationSeenByCallback(
                  []
                  { libxr_fatal_error(DEMO_FILE, DEMO_LINE, false); }) == LOCATION_EXIT);
  TEST_ASSERT(FatalLocationSeenByCallback(
                  [] { libxr_fatal_error_and_print(DEMO_FILE, DEMO_LINE, false); }) ==
              LOCATION_EXIT);
}
