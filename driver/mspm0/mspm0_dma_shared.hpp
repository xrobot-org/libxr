#pragma once

#include <ti/driverlib/dl_dma.h>

#include <cstdint>

#include "libxr_def.hpp"
#include "shared_resource.hpp"

namespace LibXR::MSPM0DmaShared
{

static_assert(DMA_SYS_N_DMA_CHANNEL > 0U, "MSPM0 DMA channel count must be non-zero");

/**
 * @brief MSPM0 全局 DMA 通道独占登记表（32 位原子 CAS 并发安全） /
 *        Global atomic-CAS thread-safe exclusive DMA channel registry for MSPM0.
 *
 * 基于各通道独立的 32 位原子状态字与 CAS 抢占（无互斥锁或软件自旋锁），
 * 不同外设构造（SPI/UART/I2C）在多线程或跨任务初始化下并发申请通道无数据竞争。
 * Uses per-channel 32-bit atomic states with atomic CAS (`compare_exchange_strong`)
 * without mutexes or software spinlocks so concurrent peripheral constructors
 * (`MSPM0SPI`/`MSPM0UART`/`MSPM0I2C`) claim channels safely across tasks.
 */
constinit inline IndexedResourceRegistry<DMA_SYS_N_DMA_CHANNEL> g_dma_channels{};

/**
 * @brief 独占登记一个 MSPM0 DMA 通道，越界或已被占用时致命失败 /
 *        Claim one MSPM0 DMA channel exclusively; fails fatally if out of range or
 * already claimed.
 *
 * @param channel DMA 通道号 / DMA channel index.
 */
inline void ClaimChannel(uint8_t channel)
{
  REQUIRE(channel < DMA_SYS_N_DMA_CHANNEL);
  g_dma_channels.Claim(static_cast<uint32_t>(channel), ResourceMode::EXCLUSIVE);
}

}  // namespace LibXR::MSPM0DmaShared
