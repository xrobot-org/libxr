/**
 * @file main.cpp
 * @brief xr_test_usb 测试入口 / Test runner for xr_test_usb.
 */

#include "test_runner.hpp"

void test_usb_cdc();
void test_usb_core_contracts();
void test_usb_detach_timer();
void test_usb_detach_timer_fatal();
void test_usb_dev_core();
void test_usb_dfu();
void test_usb_ep();
void test_usb_ep_pool();
void test_usb_ep_slots();
void test_usb_fsdev();
void test_usb_gsusb();
void test_usb_gsusb_user_id();
void test_usb_hid();
void test_usb_uac();

namespace
{
using LibXRTest::Case;
using LibXRTest::GroupedTestCase;

constexpr GroupedTestCase USB_TEST_CASES[] = {
    Case<test_usb_ep_slots>("usb_core", "usb_ep_slots", {.isolated = true}),
    Case<test_usb_ep>("usb_core", "usb_ep", {.isolated = true, .in_default = false}),
    Case<test_usb_ep_pool>("usb_core", "usb_ep_pool"),
    Case<test_usb_dev_core>("usb_core", "usb_dev_core"),
    Case<test_usb_fsdev>("usb_core", "usb_fsdev"),
    Case<test_usb_detach_timer>("usb_core", "usb_detach_timer"),
    Case<test_usb_detach_timer_fatal>("usb_core", "usb_detach_timer_fatal",
                                      {.isolated = true}),
    Case<test_usb_core_contracts>("usb_core", "usb_core_contracts", {.isolated = true}),

    Case<test_usb_cdc>("usb_class", "usb_cdc"),
    Case<test_usb_dfu>("usb_class", "usb_dfu"),
    Case<test_usb_gsusb>("usb_class", "usb_gsusb"),
    // 改动全局定时任务列表 / Replaces the global timer task list
    Case<test_usb_gsusb_user_id>("usb_class", "usb_gsusb_user_id", {.isolated = true}),
    Case<test_usb_hid>("usb_class", "usb_hid"),
    Case<test_usb_uac>("usb_class", "usb_uac"),
};
}  // namespace

int main(int argc, char** argv)
{
  return LibXRTest::RunTestMain(argc, argv, USB_TEST_CASES, "LibXR USB Tests");
}
