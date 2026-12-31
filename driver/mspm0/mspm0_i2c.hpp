#pragma once

#include <ti/driverlib/dl_i2c.h>

#include "i2c.hpp"
#include "ti_msp_dl_config.h"

namespace LibXR
{

/**
 * @class MSPM0I2C
 * @brief TI MSPM0 I2C 主机驱动实现，支持 DMA 与中断传输
 *        TI MSPM0 I2C master driver supporting DMA and interrupt transfers.
 */
class MSPM0I2C : public I2C
{
 public:
  /**
   * @brief MSPM0 I2C 硬件资源描述 / MSPM0 I2C hardware resource descriptor.
   */
  struct Resources
  {
    I2C_Regs* instance;   ///< I2C 外设寄存器指针 / I2C peripheral register pointer.
    IRQn_Type irqn;       ///< I2C 中断号 / I2C interrupt number.
    uint32_t clock_freq;  ///< 外设输入时钟频率（Hz） / Peripheral clock frequency (Hz).
    uint32_t default_bus_speed_hz;  ///< 默认 I2C 总线速率（Hz） / Default I2C bus
                                    ///< frequency (Hz).
    uint8_t index;                  ///< 内部实例表索引 / Internal instance table index.
  };

  /**
   * @brief 构造 MSPM0I2C 主机驱动实例 / Construct an `MSPM0I2C` master driver instance.
   * @param res 硬件资源描述 / Hardware resource descriptor.
   * @param stage_buffer 多段写拼接暂存缓冲区（无 DMA 或单段场景可传空；非空时须在
   *                     驱动生命周期内保持有效、由本实例独占，且不得与调用方 TX/RX
   *                     负载缓冲区重叠） / Optional staging buffer for multi-segment
   *                     DMA writes (may be empty; when provided, must stay valid and
   *                     exclusively owned by this driver without overlapping caller
   *                     TX/RX payload buffers).
   * @param config 初始 I2C 总线配置 / Initial I2C configuration.
   * @param irq_priority NVIC 中断优先级（默认 `1`，范围 `1..((1<<__NVIC_PRIO_BITS)-1)`）
   * / NVIC interrupt priority (default `1`).
   */
  MSPM0I2C(Resources res, RawData stage_buffer = {}, I2C::Configuration config = {100000},
           uint32_t irq_priority = 1);

  /// 外部 ISR 分发入口 / External ISR dispatch entry point.
  static void OnInterrupt(uint8_t index);

  ErrorCode Read(uint16_t slave_addr, RawData read_data, Callback callback,
                 bool in_isr = false) override;

  ErrorCode Write(uint16_t slave_addr, ConstRawData prefix, ConstRawData write_data,
                  Callback callback, bool in_isr = false) override;

  ErrorCode WriteRead(uint16_t slave_addr, ConstRawData write_data, RawData read_data,
                      Callback callback, bool in_isr = false) override;

  ErrorCode SetConfig(Configuration config) override;

  /**
   * @brief 根据 I2C 中断号解析内部实例索引 / Resolve the internal instance index from an
   *        I2C IRQn.
   * @param irqn MSPM0 I2C 中断号 / MSPM0 I2C interrupt number.
   * @return 对应实例索引 / Resolved instance index.
   */
  static constexpr uint8_t ResolveIndex(IRQn_Type irqn)
  {
    switch (irqn)
    {
#if defined(I2C0_BASE)
      case I2C0_INT_IRQn:
        return 0;
#endif
#if defined(I2C1_BASE)
      case I2C1_INT_IRQn:
        return 1;
#endif
#if defined(I2C2_BASE)
      case I2C2_INT_IRQn:
        return 2;
#endif
#if defined(I2C3_BASE)
      case I2C3_INT_IRQn:
        return 3;
#endif
      default:
        return INVALID_INSTANCE_INDEX;
    }
  }

 private:
  static constexpr uint8_t MAX_I2C_INSTANCES = 4;
  static constexpr uint8_t INVALID_INSTANCE_INDEX = 0xFF;

  enum class AsyncState : uint8_t
  {
    IDLE = 0,
    TX_DATA,
    RX_DATA,
    WRITE_READ_TX,
    WRITE_READ_RX
  };

  bool HasMoreTxBytes() const;
  size_t FillTxFifoFromSegments();
  void HandleInterrupt();
  void FinishAsync(bool in_isr, ErrorCode result);
  ErrorCode StartAsyncTransfer(uint16_t addr7, ConstRawData prefix,
                               ConstRawData write_data, RawData read_data, bool read,
                               Callback callback, bool in_isr);
  void StartRxStage(uint16_t addr7, uint8_t* rx_ptr, size_t rx_len, bool use_dma);

  ErrorCode CheckControllerError() const;

  static MSPM0I2C* instance_map_[MAX_I2C_INSTANCES];

  Resources res_;
  RawData stage_buffer_;
  bool dma_enabled_ = false;
  bool async_busy_ = false;
  AsyncState async_state_ = AsyncState::IDLE;
  Callback completion_{};
  uint16_t async_slave_addr_ = 0U;
  const uint8_t* async_tx_segs_[2] = {nullptr, nullptr};
  size_t async_tx_lens_[2] = {0U, 0U};
  uint8_t async_tx_seg_idx_ = 0U;
  size_t async_tx_seg_off_ = 0U;
  uint8_t* async_rx_ptr_ = nullptr;
  size_t async_rx_len_ = 0U;
  size_t async_rx_received_ = 0U;
  bool async_dma_tx_ = false;
  bool async_dma_rx_ = false;
  bool async_rx_stop_seen_ = false;
  bool async_rx_dma_done_ = false;
};

/**
 * @brief 由 SysConfig 宏生成 MSPM0I2C 构造参数 / MSPM0I2C constructor arguments from
 *        SysConfig macros.
 * @param name SysConfig 中定义的 I2C 外设名称前缀 / Peripheral macro prefix defined in
 * SysConfig.
 * @param clock_hz I2C 输入时钟，即该实例所在电源域的 BUSCLK（PD0 为 ULPCLK，PD1 为
 *        MCLK）；SysConfig 不导出该频率 / I2C input clock, the BUSCLK of the instance's
 *        power domain (ULPCLK for PD0, MCLK for PD1); SysConfig does not export it.
 * @param stage_addr 多段写暂存缓冲区地址（可为 `nullptr`） / Staging buffer pointer
 * (nullable).
 * @param stage_size 多段写暂存缓冲区字节数（可为 `0`） / Staging buffer size in bytes
 * (may be `0`).
 */
#define MSPM0_I2C_INIT(name, clock_hz, stage_addr, stage_size)                         \
  ::LibXR::MSPM0I2C::Resources{name##_INST, name##_INST_INT_IRQN,                      \
                               static_cast<uint32_t>(clock_hz),                        \
                               static_cast<uint32_t>(name##_BUS_SPEED_HZ),             \
                               ::LibXR::MSPM0I2C::ResolveIndex(name##_INST_INT_IRQN)}, \
      ::LibXR::RawData                                                                 \
  {                                                                                    \
    (stage_addr), (stage_size)                                                         \
  }

}  // namespace LibXR
