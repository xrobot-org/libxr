#include "stm32_power.hpp"

using namespace LibXR;

STM32PowerManager::STM32PowerManager() = default;

STM32PowerManager::STM32PowerManager(std::uintptr_t app_addr) : PowerManager(app_addr) {}

void STM32PowerManager::Reset() { NVIC_SystemReset(); }

void STM32PowerManager::Shutdown() { HAL_PWR_EnterSTANDBYMode(); }
