#pragma once

#include <cstdint>
#include <optional>

#include "gpio.hpp"
#include "libxr_def.hpp"

#include DEF2STR(LIBXR_CH32_CONFIG_FILE)

namespace LibXR
{

/**
 * @brief CH32 GPIO 端口分组索引 / CH32 GPIO port group index
 */
typedef enum
{
#if defined(GPIOA)
  CH32_GPIOA,  ///< GPIOA 端口 / GPIOA port.
#endif
#if defined(GPIOB)
  CH32_GPIOB,  ///< GPIOB 端口 / GPIOB port.
#endif
#if defined(GPIOC)
  CH32_GPIOC,  ///< GPIOC 端口 / GPIOC port.
#endif
#if defined(GPIOD)
  CH32_GPIOD,  ///< GPIOD 端口 / GPIOD port.
#endif
#if defined(GPIOE)
  CH32_GPIOE,  ///< GPIOE 端口 / GPIOE port.
#endif
#if defined(GPIOF)
  CH32_GPIOF,  ///< GPIOF 端口 / GPIOF port.
#endif
#if defined(GPIOG)
  CH32_GPIOG,  ///< GPIOG 端口 / GPIOG port.
#endif
#if defined(GPIOH)
  CH32_GPIOH,  ///< GPIOH 端口 / GPIOH port.
#endif
#if defined(GPIOI)
  CH32_GPIOI,  ///< GPIOI 端口 / GPIOI port.
#endif
  CH32_GPIO_NUMBER  ///< 可用 GPIO 端口数量 / Number of available GPIO ports.
} ch32_gpio_group_t;

/**
 * @brief 根据 GPIO 端口指针获取对应的 RCC APB2 外设时钟掩码
 *        Get the RCC APB2 peripheral clock mask for a GPIO port.
 * @param port GPIO 端口寄存器指针 / Pointer to the GPIO port registers.
 * @return RCC 外设时钟位掩码 / RCC peripheral clock bitmask.
 */
uint32_t ch32_get_gpio_periph(GPIO_TypeDef* port);

/**
 * @brief CH32 GPIO 驱动实现 / CH32 GPIO driver implementation
 */
class CH32GPIO final : public GPIO
{
 public:
  /**
   * @brief 构造 GPIO 对象 / Construct GPIO object
   * @param port GPIO 端口 / GPIO port.
   * @param pin 引脚掩码（EXTI/IRQ 注册及引脚配置路径须为单引脚掩码，`PIN_0 | PIN_1`
   *            无效） /
   *            Pin bitmask (single-pin bitmask required for EXTI/IRQ registration and pin
   *            configuration paths; `PIN_0 | PIN_1` is invalid).
   * @param direction 引脚方向 / Pin direction.
   * @param pull 上下拉配置 / Pull configuration.
   * @param irq 外部中断线 / EXTI interrupt line.
   * @param irq_priority 可选 PFIC 原始 `IPRIOR` 编码字节（非逻辑等级；有效位主要在
   *                     `[7:5]`，抢占/子优先级划分取决于芯片与嵌套配置）。写入作用于整条
   *                     EXTI IRQ 线（共享该 EXTI 线的多个 GPIO 无每引脚独立优先级）；
   *                     留空（`std::nullopt`）保持 BSP 当前配置。 /
   *                     Optional raw PFIC `IPRIOR` byte (not an unshifted level;
   *                     effective bits are mainly `[7:5]`, split per chip/nesting
   *                     config). Applies to the entire EXTI IRQ line (shared EXTI pins
   *                     have no per-pin priority); `std::nullopt` keeps BSP settings.
   */
  CH32GPIO(GPIO_TypeDef* port, uint16_t pin,
           GPIO::Direction direction = GPIO::Direction::OUTPUT_PUSH_PULL,
           GPIO::Pull pull = GPIO::Pull::NONE, IRQn_Type irq = NonMaskableInt_IRQn,
           std::optional<uint8_t> irq_priority = std::nullopt);

  inline bool Read() override { return (port_->INDR & pin_) != (uint32_t)Bit_RESET; }

  inline void Write(bool value) override
  {
    if (value)
    {
      port_->BSHR = pin_;
    }
    else
    {
      port_->BCR = pin_;
    }
  }

  ErrorCode EnableInterrupt() override;

  ErrorCode DisableInterrupt() override;

  inline ErrorCode SetConfig(Configuration config) override
  {
    GPIO_InitTypeDef gpio_init = {};
    gpio_init.GPIO_Pin = pin_;
    gpio_init.GPIO_Speed = GPIO_Speed_50MHz;

    switch (config.direction)
    {
      case Direction::INPUT:
      case Direction::RISING_INTERRUPT:
      case Direction::FALL_INTERRUPT:
      case Direction::FALL_RISING_INTERRUPT:
        gpio_init.GPIO_Mode = (config.pull == Pull::UP)     ? GPIO_Mode_IPU
                              : (config.pull == Pull::DOWN) ? GPIO_Mode_IPD
                                                            : GPIO_Mode_IN_FLOATING;
        break;

      case Direction::OUTPUT_PUSH_PULL:
        gpio_init.GPIO_Mode = GPIO_Mode_Out_PP;
        break;

      case Direction::OUTPUT_OPEN_DRAIN:
        gpio_init.GPIO_Mode = GPIO_Mode_Out_OD;
        break;
    }

    GPIO_Init(port_, &gpio_init);

    switch (config.direction)
    {
      case Direction::RISING_INTERRUPT:
        ConfigureEXTI(EXTI_Trigger_Rising);
        break;
      case Direction::FALL_INTERRUPT:
        ConfigureEXTI(EXTI_Trigger_Falling);
        break;
      case Direction::FALL_RISING_INTERRUPT:
        ConfigureEXTI(EXTI_Trigger_Rising_Falling);
        break;
      default:
        break;
    }

    return ErrorCode::OK;
  }

  /**
   * @brief 在外部中断触发时调用当前实例的回调 / Invoke the instance callback on EXTI
   *        interrupt.
   */
  void OnInterrupt();

  /**
   * @brief 根据单线 EXTI 位掩码检查并分发 GPIO 中断 / Check and dispatch GPIO
   *        interrupt by single-line EXTI bitmask.
   * @param line 单线 EXTI 位掩码（如 `EXTI_Line1`，而非 `0..15` 索引） /
   *             Single-line EXTI bitmask (e.g. `EXTI_Line1`, not a `0..15` index).
   */
  static void CheckInterrupt(uint32_t line);

  /// EXTI 线路映射表 / EXTI line map
  static inline CH32GPIO* map_[16] = {nullptr};

 private:
  GPIO_TypeDef* port_;
  uint16_t pin_;
  IRQn_Type irq_;
  std::optional<uint8_t> irq_priority_;

  void ConfigureEXTI(EXTITrigger_TypeDef trigger);

  static uint8_t GetEXTIID(uint16_t pin);
};

}  // namespace LibXR
