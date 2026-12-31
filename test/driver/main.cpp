/**
 * @file main.cpp
 * @brief xr_test_driver 测试入口 / Test runner for xr_test_driver.
 */

#include "test_runner.hpp"

void test_bus();
#if defined(LIBXR_TEST_HAS_LINUX_CAN_ERROR)
void test_linux_can_error();
#endif
void test_driver_async_condition();
void test_hardware_id();
void test_linux_flash();
void test_linux_gpio();
void test_linux_uart_block_timeout();
void test_linux_uart_callback_write();
void test_linux_uart_initial_open_recovery();
void test_linux_uart_partial_disconnect();
void test_linux_uart_reconnect();
void test_linux_uart_rx_backpressure();
void test_linux_uart_stream_config();
void test_linux_uart_tx_backpressure();
void test_power();
void test_shared_resource();
void test_timebase();

namespace
{
using LibXRTest::Case;
using LibXRTest::GroupedTestCase;

constexpr GroupedTestCase DRIVER_TEST_CASES[] = {
    Case<test_bus>("driver", "bus"),
#if defined(LIBXR_TEST_HAS_LINUX_CAN_ERROR)
    Case<test_linux_can_error>("driver", "linux_can_error"),
#endif
    Case<test_driver_async_condition>("driver", "driver_async_condition"),
    Case<test_hardware_id>("driver", "hardware_id"),
    Case<test_power>("driver", "power", {.isolated = true}),
    Case<test_shared_resource>("driver", "shared_resource", {.isolated = true}),
    Case<test_linux_gpio>("driver", "linux_gpio"),
    Case<test_timebase>("driver", "timebase", {.isolated = true, .in_default = false}),
    Case<test_linux_flash>("driver", "linux_flash",
                           {.isolated = true, .in_default = false}),

    Case<test_linux_uart_rx_backpressure>("uart", "uart_rx_space",
                                          {.isolated = true, .in_default = false}),
    Case<test_linux_uart_tx_backpressure>("uart", "uart_tx_partial",
                                          {.isolated = true, .in_default = false}),
    Case<test_linux_uart_block_timeout>("uart", "uart_block_timeout",
                                        {.isolated = true, .in_default = false}),
    Case<test_linux_uart_callback_write>("uart", "uart_callback_write",
                                         {.isolated = true, .in_default = false}),
    Case<test_linux_uart_stream_config>("uart", "uart_stream_config",
                                        {.isolated = true, .in_default = false}),
    Case<test_linux_uart_reconnect>("uart", "uart_reconnect",
                                    {.isolated = true, .in_default = false}),
    Case<test_linux_uart_partial_disconnect>("uart", "uart_partial_disconnect",
                                             {.isolated = true, .in_default = false}),
    Case<test_linux_uart_initial_open_recovery>("uart", "uart_initial_recovery",
                                                {.isolated = true, .in_default = false}),
};
}  // namespace

int main(int argc, char** argv)
{
  return LibXRTest::RunTestMain(argc, argv, DRIVER_TEST_CASES, "LibXR Driver Tests");
}
