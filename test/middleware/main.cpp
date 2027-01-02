/**
 * @file main.cpp
 * @brief xr_test_middleware 测试入口 / Test runner for xr_test_middleware.
 */

#include "test_runner.hpp"

void test_database();
void test_event();
void test_linux_database_raw();
void test_linux_database_sequential();
void test_linux_shm_topic();
void test_logger();
void test_message_packet();
void test_message_runtime();
void test_message_topic();
void test_message_topic_contract();
void test_ramfs();
void test_terminal();
void test_terminal_command();
void test_terminal_display();
void test_terminal_input();

namespace
{
using LibXRTest::Case;
using LibXRTest::GroupedTestCase;

constexpr GroupedTestCase MIDDLEWARE_TEST_CASES[] = {
    Case<test_ramfs>("middleware", "ramfs"),
    Case<test_event>("middleware", "event"),
    Case<test_message_topic>("middleware", "message_topic"),
    Case<test_message_topic_contract>("middleware", "message_topic_contract",
                                      {.isolated = true}),
    Case<test_message_packet>("middleware", "message_packet"),
    Case<test_message_runtime>("middleware", "message_runtime"),
    Case<test_database>("middleware", "database"),
    Case<test_logger>("middleware", "logger", {.isolated = true}),
    Case<test_linux_database_sequential>("middleware", "linux_database_sequential",
                                         {.isolated = true, .in_default = false}),
    Case<test_linux_database_raw>("middleware", "linux_database_raw",
                                  {.isolated = true, .in_default = false}),
    Case<test_linux_shm_topic>("middleware", "linux_shm_topic",
                               {.isolated = true, .in_default = false}),

    Case<test_terminal_command>("terminal", "terminal_command", {.isolated = true}),
    Case<test_terminal_display>("terminal", "terminal_display", {.platform_init = true}),
    Case<test_terminal_input>("terminal", "terminal_input", {.isolated = true}),
    Case<test_terminal>("terminal", "terminal", {.isolated = true}),
};
}  // namespace

int main(int argc, char** argv)
{
  return LibXRTest::RunTestMain(argc, argv, MIDDLEWARE_TEST_CASES,
                                "LibXR Middleware Tests");
}
