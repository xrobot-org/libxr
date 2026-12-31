/**
 * @file main.cpp
 * @brief xr_test_driver 测试入口 / Test runner for xr_test_driver.
 */

#include "test_runner.hpp"

void test_bus();
#if defined(LIBXR_TEST_HAS_LINUX_CAN_ERROR)
void test_linux_can_error();
#endif
void test_database();
void test_driver_async_condition();
void test_event();
void test_hardware_id();
void test_linux_database_raw();
void test_linux_database_sequential();
void test_linux_flash();
void test_linux_gpio();
void test_linux_shm_topic();
void test_linux_uart_block_timeout();
void test_linux_uart_callback_write();
void test_linux_uart_initial_open_recovery();
void test_linux_uart_partial_disconnect();
void test_linux_uart_reconnect();
void test_linux_uart_rx_backpressure();
void test_linux_uart_stream_config();
void test_linux_uart_tx_backpressure();
void test_logger();
void test_message_packet();
void test_message_runtime();
void test_message_topic();
void test_message_topic_contract();
void test_power();
void test_ramfs();
void test_shared_resource();
void test_terminal();
void test_terminal_command();
void test_terminal_display();
void test_terminal_input();
void test_timebase();

namespace
{
using LibXRTest::GroupedTestCase;
using LibXRTest::RunVoidEntry;

constexpr GroupedTestCase DRIVER_TEST_CASES[] = {
    {"driver", {"bus", &RunVoidEntry<test_bus>, false}},
#if defined(LIBXR_TEST_HAS_LINUX_CAN_ERROR)
    {"driver", {"linux_can_error", &RunVoidEntry<test_linux_can_error>, false}},
#endif
    {"driver",
     {"driver_async_condition", &RunVoidEntry<test_driver_async_condition>, false}},
    {"driver", {"hardware_id", &RunVoidEntry<test_hardware_id>, false}},
    {"driver", {"power", &RunVoidEntry<test_power>, true, false}},
    {"driver", {"shared_resource", &RunVoidEntry<test_shared_resource>, true, false}},
    {"driver", {"timebase", &RunVoidEntry<test_timebase>, true}},
    {"driver", {"linux_flash", &RunVoidEntry<test_linux_flash>, true, false}},
    {"driver", {"linux_gpio", &RunVoidEntry<test_linux_gpio>, false}},
    {"uart", {"uart_rx_space", &RunVoidEntry<test_linux_uart_rx_backpressure>, true}},
    {"uart", {"uart_tx_partial", &RunVoidEntry<test_linux_uart_tx_backpressure>, true}},
    {"uart", {"uart_block_timeout", &RunVoidEntry<test_linux_uart_block_timeout>, true}},
    {"uart",
     {"uart_callback_write", &RunVoidEntry<test_linux_uart_callback_write>, true}},
    {"uart", {"uart_stream_config", &RunVoidEntry<test_linux_uart_stream_config>, true}},
    {"uart", {"uart_reconnect", &RunVoidEntry<test_linux_uart_reconnect>, true}},
    {"uart",
     {"uart_partial_disconnect", &RunVoidEntry<test_linux_uart_partial_disconnect>,
      true}},
    {"uart",
     {"uart_initial_recovery", &RunVoidEntry<test_linux_uart_initial_open_recovery>,
      true}},

    {"middleware", {"ramfs", &RunVoidEntry<test_ramfs>, false}},
    {"middleware", {"event", &RunVoidEntry<test_event>, false}},
    {"middleware", {"message_topic", &RunVoidEntry<test_message_topic>, false}},
    {"middleware",
     {"message_topic_contract", &RunVoidEntry<test_message_topic_contract>, true, false}},
    {"middleware", {"message_packet", &RunVoidEntry<test_message_packet>, false}},
    {"middleware", {"message_runtime", &RunVoidEntry<test_message_runtime>, false}},
    {"middleware", {"database", &RunVoidEntry<test_database>, false}},
    {"middleware",
     {"linux_database_sequential", &RunVoidEntry<test_linux_database_sequential>, true,
      false}},
    {"middleware",
     {"linux_database_raw", &RunVoidEntry<test_linux_database_raw>, true, false}},
    {"middleware", {"logger", &RunVoidEntry<test_logger>, true, false}},
    {"middleware", {"linux_shm_topic", &RunVoidEntry<test_linux_shm_topic>, true, false}},
    {"middleware",
     {"terminal_command", &RunVoidEntry<test_terminal_command>, true, false}},
    {"middleware", {"terminal_display", &RunVoidEntry<test_terminal_display>, false}},
    {"middleware", {"terminal_input", &RunVoidEntry<test_terminal_input>, true, false}},
    {"middleware", {"terminal", &RunVoidEntry<test_terminal>, true, false}},
};
}  // namespace

int main(int argc, char** argv)
{
  return LibXRTest::RunTestMain(argc, argv, DRIVER_TEST_CASES,
                                "LibXR Driver & Middleware Tests");
}
