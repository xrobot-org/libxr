#pragma once

#include <cstdint>

#include "gpio.hpp"
#include "hc32_def.hpp"

namespace LibXR
{

/**
 * @class HC32GPIO
 * @brief HC32F401 GPIO 驱动 / HC32F401 GPIO driver.
 *
 * 构造时不改变引脚配置，保留 BSP 设置的模式和电平。中断模式使用对应的 EXTI 线；
 * 同一线号只能由一个引脚占用。
 * Construction keeps the mode and level set by the BSP. Interrupt modes use the
 * matching EXTI line, and each line number can be owned by only one pin.
 */
class HC32GPIO : public GPIO
{
 public:
  /**
   * @brief 构造 GPIO 实例 / Construct a GPIO instance.
   * @param port GPIO 端口 / GPIO port.
   * @param pin 单个引脚的位掩码 / Bitmask of a single pin.
   * @param irq_priority EXTI 中断优先级，必须大于 0 / EXTI IRQ priority, above 0.
   */
  HC32GPIO(GPIO_TypeDef& port, uint16_t pin, uint32_t irq_priority);

  bool Read() override;
  void Write(bool value) override;
  ErrorCode EnableInterrupt() override;
  ErrorCode DisableInterrupt() override;
  ErrorCode SetConfig(Configuration config) override;

  /**
   * @brief 分发 EXTI 中断 / Dispatch EXTI interrupts.
   * @param lines 该中断入口覆盖的 EXTI 线掩码 / EXTI lines served by the vector.
   */
  static void OnInterrupt(uint32_t lines);

 private:
  ErrorCode ConfigureInterrupt(Direction direction);
  void ReleaseInterrupt();

  GPIO_TypeDef& port_;
  const uint16_t pin_;
  const uint8_t index_;
  const uint8_t port_index_;
  const uint32_t irq_priority_;
  bool interrupt_mode_ = false;
};

}  // namespace LibXR
