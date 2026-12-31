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
using LibXRTest::GroupedTestCase;
using LibXRTest::RunVoidEntry;

constexpr GroupedTestCase DEBUG_TEST_CASES[] = {
    {"debug", {"dap", &RunVoidEntry<test_usb_dap>, false}},
    {"debug", {"swd_protocol", &RunVoidEntry<test_swd_protocol>, false}},
    {"debug", {"jtag_protocol", &RunVoidEntry<test_jtag_protocol>, false}},
    {"debug", {"swd_general_gpio", &RunVoidEntry<test_swd_general_gpio>, false}},
    {"debug", {"jtag_general_gpio", &RunVoidEntry<test_jtag_general_gpio>, false}},
    {"debug", {"swd_target", &RunVoidEntry<test_swd_target>, false}},
    {"debug", {"jtag_target", &RunVoidEntry<test_jtag_target>, false}},
    {"debug_sim", {"dap_fuzz", &RunVoidEntry<test_dap_fuzz>, true, false, false}},
    {"debug_sim", {"dap_replay", &RunVoidEntry<test_dap_replay>, true, false, false}},
};
}  // namespace

int main(int argc, char** argv)
{
  return LibXRTest::RunTestMain(argc, argv, DEBUG_TEST_CASES, "LibXR Debug & DAP Tests");
}
