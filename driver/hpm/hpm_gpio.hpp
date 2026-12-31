#pragma once

/**
 * @file hpm_gpio.hpp
 * @brief HPM GPIO 驱动适配头文件 / Adapter header for the HPM GPIO driver.
 */

#include "gpio.hpp"
#include "hpm_gpio_drv.h"
#include "hpm_plic_drv.h"
#include "hpm_soc.h"

namespace LibXR
{
/**
 * @class HPMGPIO
 * @brief HPM 平台 GPIO 驱动实现 / GPIO driver implementation for HPM platform.
 * @note 驱动已定义端口中断入口并按 port/pin 分发，应用无需自建 ISR。同 port 引脚共享
 *       PLIC IRQ 引用计数；`HPM_FGPIO` 不支持中断，相关请求返回 `NOT_SUPPORT`。
 *       Port ISRs are defined by the driver and dispatch via `CheckInterrupt()`. Pins
 *       on the same port share a PLIC IRQ reference count; `HPM_FGPIO` does not
 *       support interrupts and returns `NOT_SUPPORT`.
 */
class HPMGPIO final : public GPIO
{
 public:
  /**
   * @brief 构造 HPM GPIO 对象 / Construct an HPM GPIO object.
   * @param gpio GPIO 控制器基地址 / GPIO controller base address.
   * @param port GPIO 端口号 / GPIO port index.
   * @param pin GPIO 引脚号 / GPIO pin index.
   * @param irq 端口 PLIC IRQ 号（无中断需求可留默认）/ Port PLIC IRQ number.
   * @param pad_index IOC PAD 编号（默认自动推导）/ IOC PAD index (auto-resolved).
   * @param irq_priority PLIC 优先级（`>= 1U` 且不超过目标 PLIC 上界）；同 port 共享 IRQ
   *                     线请传入一致优先级 / PLIC priority (`>= 1U`, up to target PLIC
   *                     max priority); pass matching priority per port.
   */
  HPMGPIO(GPIO_Type* gpio, uint32_t port, uint8_t pin, uint32_t irq = INVALID_IRQ,
          uint16_t pad_index = INVALID_PAD_INDEX, uint32_t irq_priority = 1U);

  /// 读取引脚电平 / Read current pin level.
  inline bool Read() override
  {
    const uint32_t level = gpio_read_pin(gpio_, port_, pin_);
    return level == 1u;
  }

  /// 写引脚电平 / Write output pin level.
  inline void Write(bool value) override
  {
    gpio_write_pin(gpio_, port_, pin_, value ? 1u : 0u);
  }

  /// 使能当前引脚中断（同 port 首个 pin 使能时打开 PLIC 路由）/
  /// Enable pin interrupt (opens shared port PLIC route on first enabled pin).
  ErrorCode EnableInterrupt() override;

  /// 失能当前引脚中断（同 port 最后 pin 失能后关闭 PLIC 路由）/
  /// Disable pin interrupt (closes shared port PLIC route on last disabled pin).
  ErrorCode DisableInterrupt() override;

  /// 配置引脚模式（切换 PAD 为 GPIO 并开启 loopback 以支持输出回读）/
  /// Configure GPIO mode (forces GPIO pad mux and enables loopback when resolved).
  ErrorCode SetConfig(Configuration config) override;

  /// 将 PAD 配为模拟高阻并维护中断引用计数 /
  /// Configure pad to analog high-impedance and update shared IRQ refcount.
  ErrorCode SetAnalogHighImpedance();

  /// 分发端口 GPIO 中断回调并清除触发标志 / Dispatch port GPIO callbacks and clear flags.
  static void CheckInterrupt(uint32_t port);

 private:
#if defined(GPIO_DI_GPIOZ)
  static constexpr uint32_t PORT_COUNT =
      GPIO_DI_GPIOZ + 1u;  ///< 支持的端口数量 / Supported port count.
#elif defined(GPIO_DI_GPIOY)
  static constexpr uint32_t PORT_COUNT =
      GPIO_DI_GPIOY + 1u;  ///< 支持的端口数量 / Supported port count.
#elif defined(GPIO_DI_GPIOX)
  static constexpr uint32_t PORT_COUNT =
      GPIO_DI_GPIOX + 1u;  ///< 支持的端口数量 / Supported port count.
#elif defined(GPIO_DI_GPIOF)
  static constexpr uint32_t PORT_COUNT =
      GPIO_DI_GPIOF + 1u;  ///< 支持的端口数量 / Supported port count.
#elif defined(GPIO_DI_GPIOE)
  static constexpr uint32_t PORT_COUNT =
      GPIO_DI_GPIOE + 1u;  ///< 支持的端口数量 / Supported port count.
#elif defined(GPIO_DI_GPIOD)
  static constexpr uint32_t PORT_COUNT =
      GPIO_DI_GPIOD + 1u;  ///< 支持的端口数量 / Supported port count.
#elif defined(GPIO_DI_GPIOC)
  static constexpr uint32_t PORT_COUNT =
      GPIO_DI_GPIOC + 1u;  ///< 支持的端口数量 / Supported port count.
#else
  static constexpr uint32_t PORT_COUNT = 15u;  ///< 支持的端口数量 / Supported port count.
#endif
  static constexpr uint32_t PIN_COUNT = 32;  ///< 每个端口引脚数 / Pins per port.
  static constexpr uint32_t INVALID_IRQ =
      0xFFFFFFFFu;  ///< 无效 IRQ 标记 / Invalid IRQ marker.
  static constexpr uint16_t INVALID_PAD_INDEX =
      0xFFFFu;  ///< 无效 PAD 标记 / Invalid PAD marker.

  /// 端口级 IRQ 路由状态 / Shared port-level IRQ routing state.
  struct PortIrqRouteState
  {
    GPIO_Type* controller = nullptr;
    uint32_t irq = INVALID_IRQ;
    uint32_t enabled_pin_count = 0u;
  };

  /// 根据控制器与端口引脚推导 IOC PAD 编号 / Resolve IOC PAD index.
  static uint16_t ResolvePadIndex(GPIO_Type* gpio, uint32_t port, uint8_t pin);

  static HPMGPIO* map[PORT_COUNT][PIN_COUNT];  ///< 中断分发表 / Interrupt dispatch map.
  static GPIO_Type* port_controller_map[PORT_COUNT];
  static PortIrqRouteState port_irq_route_map[PORT_COUNT];

  GPIO_Type* gpio_;
  uint32_t port_;
  uint8_t pin_;
  uint32_t irq_;
  uint16_t pad_index_;
  uint32_t irq_priority_ = 1U;
  bool interrupt_enabled_ = false;
};

}  // namespace LibXR

/// GPIO 中断分发的 C 接口 / C entry for GPIO interrupt dispatch.
extern "C" void libxr_hpm_gpio_check_interrupt(uint32_t port);
