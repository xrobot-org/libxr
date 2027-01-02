#pragma once

#include "main.h"
#include "power.hpp"

extern void __NVIC_SystemReset(void);

namespace LibXR
{

/**
 * @brief STM32 电源管理实现 / STM32 power manager implementation
 */
class STM32PowerManager : public PowerManager
{
 public:
  explicit STM32PowerManager();

  /**
   * @brief 构造并配置应用入口地址 / Construct with an application entry address
   * @param app_addr 应用入口或向量表地址；为 `0` 表示未配置 /
   *                 Application entry or vector table address; `0` leaves it unset
   */
  explicit STM32PowerManager(std::uintptr_t app_addr);

  void Reset() override;

  void Shutdown() override;
};

}  // namespace LibXR
