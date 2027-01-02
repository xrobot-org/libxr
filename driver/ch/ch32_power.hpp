#pragma once

#include "power.hpp"

#include DEF2STR(LIBXR_CH32_CONFIG_FILE)

namespace LibXR
{

/**
 * @brief CH32 平台电源管理基类实现 / CH32 power-manager base implementation
 */
class CH32PowerManager : public PowerManager
{
 public:
  CH32PowerManager() = default;

  /**
   * @brief 构造并配置应用入口地址 / Construct with an application entry address
   * @param app_addr 应用入口或向量表地址；为 `0` 表示未配置 /
   *                 Application entry or vector table address; `0` leaves it unset
   */
  explicit CH32PowerManager(std::uintptr_t app_addr) : PowerManager(app_addr) {}

  void Reset() override;

  void Shutdown() override;
};

}  // namespace LibXR
