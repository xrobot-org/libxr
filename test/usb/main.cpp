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
using LibXRTest::GroupedTestCase;
using LibXRTest::RunVoidEntry;

constexpr GroupedTestCase USB_TEST_CASES[] = {
    {"usb_core", {"usb_ep_slots", &RunVoidEntry<test_usb_ep_slots>, false}},
    {"usb_core", {"usb_ep", &RunVoidEntry<test_usb_ep>, false}},
    {"usb_core", {"usb_ep_pool", &RunVoidEntry<test_usb_ep_pool>, false}},
    {"usb_core", {"usb_dev_core", &RunVoidEntry<test_usb_dev_core>, false}},
    {"usb_core", {"usb_fsdev", &RunVoidEntry<test_usb_fsdev>, false}},
    {"usb_core", {"usb_detach_timer", &RunVoidEntry<test_usb_detach_timer>, false}},
    {"usb_core",
     {"usb_detach_timer_fatal", &RunVoidEntry<test_usb_detach_timer_fatal>, true, false}},
    {"usb_core",
     {"usb_core_contracts", &RunVoidEntry<test_usb_core_contracts>, true, false}},

    {"usb_class", {"usb_cdc", &RunVoidEntry<test_usb_cdc>, false}},
    {"usb_class", {"usb_dfu", &RunVoidEntry<test_usb_dfu>, false}},
    {"usb_class", {"usb_gsusb", &RunVoidEntry<test_usb_gsusb>, false}},
    // 改动全局定时任务列表 / Replaces the global timer task list
    {"usb_class", {"usb_gsusb_user_id", &RunVoidEntry<test_usb_gsusb_user_id>, true}},
    {"usb_class", {"usb_hid", &RunVoidEntry<test_usb_hid>, false}},
    {"usb_class", {"usb_uac", &RunVoidEntry<test_usb_uac>, false}},
};
}  // namespace

int main(int argc, char** argv)
{
  return LibXRTest::RunTestMain(argc, argv, USB_TEST_CASES, "LibXR USB Tests");
}
