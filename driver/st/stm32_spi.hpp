#pragma once

#include <cstring>

#include "main.h"

#ifdef HAL_SPI_MODULE_ENABLED

#ifdef SPI
#undef SPI
#endif

#include "libxr_def.hpp"
#include "libxr_rw.hpp"
#include "spi.hpp"

typedef enum
{
#ifdef SPI1
  STM32_SPI1,
#endif
#ifdef SPI2
  STM32_SPI2,
#endif
#ifdef SPI3
  STM32_SPI3,
#endif
#ifdef SPI4
  STM32_SPI4,
#endif
#ifdef SPI5
  STM32_SPI5,
#endif
#ifdef SPI6
  STM32_SPI6,
#endif
#ifdef SPI7
  STM32_SPI7,
#endif
#ifdef SPI8
  STM32_SPI8,
#endif
  STM32_SPI_NUMBER,
  STM32_SPI_ID_ERROR
} stm32_spi_id_t;

stm32_spi_id_t STM32_SPI_GetID(SPI_TypeDef* addr);  // NOLINT

namespace LibXR
{
/**
 * @brief STM32 SPI 驱动实现 / STM32 SPI driver implementation
 */
class STM32SPI : public SPI
{
 public:
  /**
   * @brief 构造 SPI 对象 / Construct SPI object
   * @param spi_handle HAL SPI 句柄（仅支持 8-bit 数据帧） / HAL SPI handle (8-bit frame
   *                   only).
   * @param dma_buff_rx 接收 DMA 缓冲区（带 D-Cache 芯片且启用接收 DMA 时须缓存行对齐且
   *                    长度为整数倍） / RX DMA buffer (cache-line aligned address and
   *                    size multiple when RX DMA is enabled on D-Cache MCUs).
   * @param dma_buff_tx 发送 DMA 缓冲区（带 D-Cache 芯片且启用发送 DMA 时须缓存行对齐且
   *                    长度为整数倍） / TX DMA buffer (cache-line aligned address and
   *                    size multiple when TX DMA is enabled on D-Cache MCUs).
   * @param dma_enable_min_size 触发 DMA/IT 的最小字节阈值（低速 SCK 下如需始终异步，
   *                            设为 0；轮询超时还要求 SysTick 优先级高于调用方 ISR）。
   *                            缺少本次传输所需的任一 DMA 句柄（如仅配 RX DMA 的两线
   *                            接收）且长度超过该阈值（默认 `> 3 B`）时将进入 HAL
   *                            `_IT` 中断传输；实际启动 `_IT`（或依赖 EOT 中断的 DMA
   *                            路径）时通过 `REQUIRE` 校验 SPI NVIC 中断已使能且须接入
   *                            `HAL_SPI_IRQHandler`。 /
   *                            Min transfer bytes for DMA/IT (set to 0 on low-SCK buses
   *                            for always-async; polling timeouts also require SysTick to
   *                            preempt caller ISRs). Transfers lacking any DMA handle
   *                            required for the transfer (e.g. 2-line RX with RX DMA
   *                            only) above this threshold (`> 3 B` default) enter HAL
   *                            `_IT` mode; when `_IT` (or EOT-dependent DMA) starts,
   *                            `REQUIRE` checks that the SPI NVIC IRQ is enabled (wire
   *                            `HAL_SPI_IRQHandler`).
   */
  STM32SPI(SPI_HandleTypeDef* spi_handle, RawData dma_buff_rx, RawData dma_buff_tx,
           uint32_t dma_enable_min_size = 3);

  ErrorCode ReadAndWrite(RawData read_data, ConstRawData write_data, Callback callback,
                         bool in_isr) override;

  ErrorCode SetConfig(SPI::Configuration config) override;

  uint32_t GetMaxBusSpeed() const override;

  Prescaler GetMinPrescaler() const override;

  Prescaler GetMaxPrescaler() const override;

  ErrorCode Transfer(bool second, size_t size, Callback callback, bool in_isr) override;

  SPI_HandleTypeDef* spi_handle_;  ///< HAL SPI 句柄 / HAL SPI handle.

  stm32_spi_id_t id_ =
      STM32_SPI_ID_ERROR;  ///< STM32 SPI 实例编号 / STM32 SPI instance ID.

  uint32_t dma_enable_min_size_ =
      3;  ///< 启用 DMA 的最小传输字节数 / Minimum transfer size for DMA.

  Callback completion_;  ///< 当前传输完成回调 / Active transfer completion callback.
  RawData transfer_rx_;  ///< 当前传输接收缓冲 / Active transfer receive buffer.
  bool transfer_active_ = false;  ///< 传输进行中标志 / Active transfer flag.
  bool dma_read_ = false;         ///< 是否使用 DMA 接收 / Whether RX used DMA.

  RawData read_buff_;  ///< 用户接收目标缓冲区 / User receive destination buffer.

  /**
   * @brief 完成并结算当前 SPI 传输 / Finish and settle the active SPI transfer.
   * @param in_isr 是否处于中断上下文 / Whether running in ISR context.
   * @param result 传输结果状态 / Transfer completion result.
   */
  void FinishTransfer(bool in_isr, ErrorCode result);

  static STM32SPI* map[STM32_SPI_NUMBER];  ///< 按实例 ID 索引的驱动映射表 / Driver map
                                           ///< indexed by SPI ID. NOLINT

 private:
  ErrorCode StartTransfer(RawData rx, ConstRawData tx, bool shared, bool second,
                          size_t size, Callback callback, bool in_isr);

  /**
   * @brief DMA 启动失败后恢复 HAL 句柄
   *        Recover the HAL handle after a failed DMA start
   * @param st DMA 启动函数的返回值 / Return value of the DMA start call
   * @note 多个 STM32 HAL 系列（其中有 F1、F3、F4、F7、G0）在 DMA
   *       通道启动失败时返回 HAL_ERROR，但不把句柄状态改回 READY，
   *       之后每次传输都会返回 BUSY。这里中止该次传输，让下一次传输可以启动。
   *       Several STM32 HAL families (F1, F3, F4, F7 and G0 among them) return
   *       HAL_ERROR when a DMA channel fails to start but leave the handle state
   *       busy, so every later transfer returns BUSY. This aborts that transfer so
   *       the next one can start.
   */
  void RecoverFailedDmaStart(HAL_StatusTypeDef st);
};

}  // namespace LibXR

#endif
