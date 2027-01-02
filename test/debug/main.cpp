/**
 * @file main.cpp
 * @brief xr_test_debug 测试入口 / Test runner for xr_test_debug.
 */

#include "test_runner.hpp"

void test_dap_fuzz();
void test_dap_replay();
void test_jtag_general_gpio();
void test_jtag_protocol();
void test_jtag_target();
void test_swd_general_gpio();
void test_swd_protocol();
void test_swd_target();
void test_usb_dap();

namespace
{
using LibXRTest::Case;
using LibXRTest::GroupedTestCase;

constexpr GroupedTestCase DEBUG_TEST_CASES[] = {
    Case<test_usb_dap>("debug", "dap"),
    Case<test_swd_protocol>("debug", "swd_protocol"),
    Case<test_jtag_protocol>("debug", "jtag_protocol"),
    Case<test_swd_general_gpio>("debug", "swd_general_gpio"),
    Case<test_jtag_general_gpio>("debug", "jtag_general_gpio"),
    Case<test_swd_target>("debug", "swd_target"),
    Case<test_jtag_target>("debug", "jtag_target"),
    Case<test_dap_fuzz>("debug_sim", "dap_fuzz", {.isolated = true, .in_default = false}),
    Case<test_dap_replay>("debug_sim", "dap_replay",
                          {.isolated = true, .in_default = false}),
};
}  // namespace

int main(int argc, char** argv)
{
  return LibXRTest::RunTestMain(argc, argv, DEBUG_TEST_CASES, "LibXR Debug & DAP Tests");
}
