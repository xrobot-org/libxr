#pragma once

#include "main.h"

namespace LibXR
{

/**
 * @brief 确认链接器对 HAL_I2C_EV/ER_IRQHandler 的 --wrap 已生效 /
 *        Verify that the linker wrap of HAL_I2C_EV/ER_IRQHandler is in effect.
 * @note I2C 在途超时看门狗依靠 stm32_i2c_wrap.cpp 在对应 EV/ER 中断上下文仲裁并回收传输；
 *       与 stm32_uart_wrap.cpp 相同，须在开启 LTO 时将 hal_i2c.c 与本单元排除在 LTO
 * 之外。 The I2C watchdog relies on stm32_i2c_wrap.cpp to arbitrate and retire timed-out
 *       transfers in the peripheral IRQ context; like stm32_uart_wrap.cpp, both hal_i2c.c
 *       and this wrapper stay out of LTO.
 */
void STM32I2CRequireWrap();

}  // namespace LibXR
