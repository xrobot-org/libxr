#pragma once

#include <cstdint>

#include "driver/gpio.h"
#include "esp_def.hpp"
#include "gpio.hpp"
#include "hal/gpio_hal.h"

static inline gpio_dev_t* LibXREspGpioHw() { return GPIO_HAL_GET_HW(0); }

namespace LibXR
{
/**
 * @brief ESP32 GPIO 驱动实现 / ESP32 GPIO driver implementation
 */
class ESP32GPIO : public GPIO
{
 public:
  /**
   * @brief 构造 GPIO 对象 / Construct GPIO object
   * @param gpio_num GPIO 编号 / GPIO number
   */
  explicit ESP32GPIO(gpio_num_t gpio_num) : gpio_num_(gpio_num)
  {
    const bool valid = (gpio_num_ >= 0) && (gpio_num_ < GPIO_NUM_MAX);
    ASSERT(valid);
    if (valid)
    {
      map_[gpio_num_] = this;
    }
  }

  bool Read() override
  {
    const bool valid = (gpio_num_ >= 0) && (gpio_num_ < GPIO_NUM_MAX);
    ASSERT(valid);
    if (!valid)
    {
      return false;
    }

    gpio_hal_context_t hal = {.dev = LibXREspGpioHw()};
    return gpio_hal_get_level(&hal, gpio_num_) != 0;
  }

  void Write(bool value) override
  {
    const bool valid = (gpio_num_ >= 0) && (gpio_num_ < GPIO_NUM_MAX);
    ASSERT(valid);
    if (!valid)
    {
      return;
    }

    gpio_hal_context_t hal = {.dev = LibXREspGpioHw()};
    gpio_hal_set_level(&hal, gpio_num_, value ? 1 : 0);
  }

  ErrorCode EnableInterrupt() override;

  ErrorCode DisableInterrupt() override;

  ErrorCode SetConfig(Configuration config) override;

  /**
   * @brief GPIO 公共 ISR 分发入口 / Shared GPIO ISR dispatcher entry.
   * @param arg 通过 `uintptr_t` 编码的 `gpio_num_t` 引脚编号（`GPIO_NUM_0`
   * 对应空指针编码）/ `gpio_num_t` pin number encoded via `uintptr_t` (`GPIO_NUM_0`
   * encodes as a null pointer).
   */
  static void InterruptDispatcher(void* arg);

 private:
  static void ApplyPull(gpio_hal_context_t* hal, gpio_num_t gpio_num, Pull pull);
  gpio_num_t gpio_num_;
  static inline ESP32GPIO* map_[GPIO_NUM_MAX];
};

}  // namespace LibXR
