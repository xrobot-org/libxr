/**
 * @file test_linux_gpio.cpp
 * @brief LinuxGPIO uAPI 宏与无硬件生命周期测试 / LinuxGPIO uAPI macro and
 *        hardware-free lifecycle tests.
 */

#include <linux/gpio.h>

#include "linux_gpio.hpp"
#include "test_assert.hpp"

#if !defined(XR_LINUX_GPIO_DISABLE_V2) &&                                        \
    (!defined(GPIO_V2_GET_LINEINFO_IOCTL) || !defined(GPIO_V2_GET_LINE_IOCTL) || \
     !defined(GPIO_V2_LINE_SET_CONFIG_IOCTL) ||                                  \
     !defined(GPIO_V2_LINE_GET_VALUES_IOCTL) || !defined(GPIO_V2_LINE_SET_VALUES_IOCTL))
#error "Expected Linux GPIO chardev v2 ioctl macros in <linux/gpio.h>"
#endif

namespace
{

void TestUnavailableChipLifecycle(const char* chip_path,
                                  LibXR::ErrorCode expected_cfg_err)
{
  using LibXR::ErrorCode;
  using LibXR::GPIO;
  using LibXR::LinuxGPIO;

  LinuxGPIO gpio(chip_path, 0U);
  static int dummy = 0;
  static auto cb = GPIO::Callback::Create([](bool, int*) {}, &dummy);
  gpio.RegisterCallback(cb);

  TEST_ASSERT(!gpio.Read());
  gpio.Write(true);
  TEST_ASSERT(gpio.EnableInterrupt() == ErrorCode::STATE_ERR);
  TEST_ASSERT(gpio.DisableInterrupt() == ErrorCode::STATE_ERR);
  TEST_ASSERT(gpio.SetConfig({GPIO::Direction::RISING_INTERRUPT, GPIO::Pull::NONE}) ==
              expected_cfg_err);
  TEST_ASSERT(gpio.EnableInterrupt() == ErrorCode::STATE_ERR);
}

}  // namespace

void test_linux_gpio()
{
  TestUnavailableChipLifecycle("/dev/nonexistent_libxr_gpiochip",
                               LibXR::ErrorCode::INIT_ERR);
  TestUnavailableChipLifecycle("/dev/null", LibXR::ErrorCode::FAILED);
}
