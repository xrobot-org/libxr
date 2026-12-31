#pragma once

/**
 * @file hpm_dma.hpp
 * @brief HPM DMA 管理内部 helper（依赖 `CONFIG_DMA_MGR=1`）/
 *        Internal HPM DMA management helper (requires `CONFIG_DMA_MGR=1`).
 */

#if !__has_include("hpm_dma_mgr.h")
#error "LibXR HPM 驱动需要 SDK dma_mgr：在 find_package(hpm-sdk) 前 set(CONFIG_DMA_MGR 1)"
#error \
    "LibXR HPM drivers need dma_mgr: set(CONFIG_DMA_MGR 1) before find_package(hpm-sdk)"
#endif

#include "hpm_dma_mgr.h"

namespace LibXR
{

/**
 * @class HPMDmaManager
 * @brief HPM SDK `dma_mgr` 一次性初始化入口 / One-time `dma_mgr` init entry.
 * @note 驱动与应用均应调用 `EnsureInitialized()`，勿直接调用 `dma_mgr_init()`。
 *       Both drivers and apps must call `EnsureInitialized()`, not `dma_mgr_init()`.
 */
class HPMDmaManager
{
 public:
  HPMDmaManager() = delete;

  /**
   * @brief 确保 `dma_mgr_init()` 仅执行一次 / Ensure `dma_mgr_init()` runs once.
   * @note 不可在 ISR 中调用；线程安全依赖 SDK 初始化期间 `MSTATUS.MIE` 保持屏蔽，且
   *       一次性状态以独立链接镜像为单位。 /
   *       Never call from an ISR; thread-safety relies on `MSTATUS.MIE` staying
   *       masked during SDK init, and one-time state is per linked image.
   */
  static void EnsureInitialized();
};

}  // namespace LibXR
