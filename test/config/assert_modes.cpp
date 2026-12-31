/**
 * @file assert_modes.cpp
 * @brief 检查四种断言开关组合下的求值、失败分发和测试断言。 /
 * Tests evaluation, failure dispatch and TEST_ASSERT in four assertion modes.
 */

#include <sys/wait.h>
#include <unistd.h>

#include <csignal>
#include <cstring>

#include "libxr_def.hpp"
#include "test_assert.hpp"

namespace
{
int fatal_count = 0;
bool fatal_in_isr = false, fatal_print = false;
const char* fatal_file = nullptr;
uint32_t fatal_line = 0;
}  // namespace

extern "C" void libxr_fatal_error(const char* file, uint32_t line, bool in_isr)
{
  ++fatal_count;
  fatal_print = false;
  fatal_file = file;
  fatal_line = line;
  fatal_in_isr = in_isr;
}

extern "C" void libxr_fatal_error_and_print(const char* file, uint32_t line, bool in_isr)
{
  ++fatal_count;
  fatal_print = true;
  fatal_file = file;
  fatal_line = line;
  fatal_in_isr = in_isr;
}

int main()
{
  int evals = 0;
  ASSERT(++evals == 1);
  TEST_ASSERT(evals == 1);
  const uint32_t assert_line = __LINE__ + 1;
  ASSERT(false);
#ifdef LIBXR_DEBUG_BUILD
  TEST_ASSERT(fatal_count == 1 && fatal_print && !fatal_in_isr &&
              fatal_line == assert_line && std::strcmp(fatal_file, __FILE__) == 0);
#else
  UNUSED(assert_line);
  TEST_ASSERT(fatal_count == 0);
#endif

  fatal_count = evals = 0;
  DEV_ASSERT(++evals == 1);
  const uint32_t dev_line = __LINE__ + 1;
  DEV_ASSERT(false);
#ifdef LIBXR_DEV_ASSERT_BUILD
  TEST_ASSERT(evals == 1 && fatal_count == 1 && fatal_print && !fatal_in_isr &&
              fatal_line == dev_line && std::strcmp(fatal_file, __FILE__) == 0);
#else
  UNUSED(dev_line);
  TEST_ASSERT(evals == 0 && fatal_count == 0);
  DEV_ASSERT(no_such_identifier);
  DEV_ASSERT_FROM_CALLBACK(no_such_condition, no_such_context);
#endif

  fatal_count = evals = 0;
  REQUIRE(++evals == 1);
  REQUIRE_FROM_CALLBACK(false, true);
  TEST_ASSERT(evals == 1 && fatal_count == 1 && fatal_in_isr && !fatal_print &&
              fatal_file == nullptr && fatal_line == 0U);
  REQUIRE(false);
  TEST_ASSERT(fatal_count == 2 && !fatal_in_isr && !fatal_print &&
              fatal_file == nullptr && fatal_line == 0U);

  fatal_count = 0;
  ASSERT_FROM_CALLBACK(false, true);
#ifdef LIBXR_DEBUG_BUILD
  TEST_ASSERT(fatal_count == 1 && fatal_in_isr && fatal_print);
#else
  TEST_ASSERT(fatal_count == 0);
#endif
  fatal_count = 0;
  DEV_ASSERT_FROM_CALLBACK(false, true);
#ifdef LIBXR_DEV_ASSERT_BUILD
  TEST_ASSERT(fatal_count == 1 && fatal_in_isr && fatal_print);
#else
  TEST_ASSERT(fatal_count == 0);
#endif

  const pid_t child = fork();
  TEST_ASSERT(child >= 0);
  if (child == 0)
  {
    TEST_ASSERT(false);
    _exit(0);
  }
  int status = 0;
  TEST_ASSERT(waitpid(child, &status, 0) == child && WIFSIGNALED(status) &&
              WTERMSIG(status) == SIGABRT);
  return 0;
}
