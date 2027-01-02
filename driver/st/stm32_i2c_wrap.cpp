#include "stm32_i2c_wrap.hpp"

#include "libxr_def.hpp"
#include "main.h"

#if defined(HAL_I2C_MODULE_ENABLED)

// NOLINTBEGIN(bugprone-reserved-identifier,readability-identifier-naming)
extern "C" void __real_HAL_I2C_EV_IRQHandler(I2C_HandleTypeDef* hi2c);
extern "C" void __real_HAL_I2C_ER_IRQHandler(I2C_HandleTypeDef* hi2c);

extern "C" void libxr_stm32_i2c_irq_dispatch(I2C_HandleTypeDef* hi2c,
                                             void (*real_handler)(I2C_HandleTypeDef*))
    __attribute__((weak));

extern "C" void __wrap_HAL_I2C_EV_IRQHandler(I2C_HandleTypeDef* hi2c)
{
  if (libxr_stm32_i2c_irq_dispatch != nullptr)
  {
    libxr_stm32_i2c_irq_dispatch(hi2c, &__real_HAL_I2C_EV_IRQHandler);
    return;
  }
  __real_HAL_I2C_EV_IRQHandler(hi2c);
}

extern "C" void __wrap_HAL_I2C_ER_IRQHandler(I2C_HandleTypeDef* hi2c)
{
  if (libxr_stm32_i2c_irq_dispatch != nullptr)
  {
    libxr_stm32_i2c_irq_dispatch(hi2c, &__real_HAL_I2C_ER_IRQHandler);
    return;
  }
  __real_HAL_I2C_ER_IRQHandler(hi2c);
}
// NOLINTEND(bugprone-reserved-identifier,readability-identifier-naming)

void LibXR::STM32I2CRequireWrap()
{
  void (*volatile ev_handler)(I2C_HandleTypeDef*) = &HAL_I2C_EV_IRQHandler;
  void (*volatile er_handler)(I2C_HandleTypeDef*) = &HAL_I2C_ER_IRQHandler;
  REQUIRE(ev_handler == &__wrap_HAL_I2C_EV_IRQHandler);
  REQUIRE(er_handler == &__wrap_HAL_I2C_ER_IRQHandler);
}

#endif
