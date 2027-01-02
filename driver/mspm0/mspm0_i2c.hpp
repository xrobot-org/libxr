#pragma once

#include <ti/driverlib/dl_i2c.h>

#include "i2c.hpp"
#include "ti_msp_dl_config.h"

namespace LibXR
{

/**
 * @class MSPM0I2C
 * @brief TI MSPM0 I2C 主机驱动实现，支持纯 FIFO 中断与 DMA 传输
 *        TI MSPM0 I2C master driver supporting FIFO-IRQ-only and DMA transfers.
 */
class MSPM0I2C : public I2C
{
 public:
  /// 表示未绑定 DMA 通道的无 DMA 哨兵值 / Sentinel indicating no DMA channel assigned.
  static constexpr uint8_t INVALID_DMA_CHANNEL = 0xFFU;

  /**
   * @brief MSPM0 I2C 基础硬件资源描述（纯 FIFO 中断模式） /
   *        Base MSPM0 I2C hardware resource descriptor (FIFO-IRQ-only mode).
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
   * @brief MSPM0 I2C 带 DMA 硬件资源描述 /
   *        MSPM0 I2C hardware resource descriptor with explicit DMA channels.
   */
  struct DmaResources
  {
    I2C_Regs* instance;   ///< I2C 外设寄存器指针 / I2C peripheral register pointer.
    IRQn_Type irqn;       ///< I2C 中断号 / I2C interrupt number.
    uint32_t clock_freq;  ///< 外设输入时钟频率（Hz） / Peripheral clock frequency (Hz).
    uint32_t default_bus_speed_hz;  ///< 默认 I2C 总线速率（Hz） / Default I2C bus
                                    ///< frequency (Hz).
    uint8_t index;                  ///< 内部实例表索引 / Internal instance table index.
    uint8_t dma_rx_channel;         ///< RX DMA 通道号 / RX DMA channel index.
    uint8_t dma_tx_channel;         ///< TX DMA 通道号 / TX DMA channel index.
  };

  /**
   * @brief 构造纯 FIFO 中断模式的 MSPM0I2C 主机驱动实例 /
   *        Construct a FIFO-IRQ-only `MSPM0I2C` master driver instance.
   *
   * 该构造函数不引用任何 DMA 实现或触发器表，链接器启用 `--gc-sections` 时
   * 可完全裁剪 DMA 代码。
   * This constructor references no DMA helpers or trigger tables, allowing
   * `--gc-sections` to strip all DMA code in IRQ-only builds.
   *
   * @param res 基础硬件资源描述 / Base hardware resource descriptor.
   * @param config 初始 I2C 总线配置 / Initial I2C configuration.
   * @param irq_priority NVIC 中断优先级（默认 `1`，范围 `1..((1<<__NVIC_PRIO_BITS)-1)`）
   * / NVIC interrupt priority (default `1`).
   */
  explicit MSPM0I2C(Resources res, I2C::Configuration config = {100000},
                    uint32_t irq_priority = 1);

  /**
   * @brief 构造带 DMA 的 MSPM0I2C 主机驱动实例 /
   *        Construct a DMA-capable `MSPM0I2C` master driver instance.
   * @param res 含显式 RX/TX DMA 通道的硬件资源描述 / Hardware resource descriptor with
   *            explicit RX/TX DMA channels.
   * @param stage_buffer 多段写拼接暂存缓冲区（单段场景可传空；非空时须在驱动生命周期内
   *                     保持有效、由本实例独占，且不得与调用方 TX/RX 负载缓冲区重叠） /
   *                     Optional staging buffer for multi-segment DMA writes (may be
   *                     empty; when provided, must stay valid and exclusively owned by
   *                     this driver without overlapping caller TX/RX payload buffers).
   * @param config 初始 I2C 总线配置 / Initial I2C configuration.
   * @param irq_priority NVIC 中断优先级（默认 `1`，范围 `1..((1<<__NVIC_PRIO_BITS)-1)`）
   * / NVIC interrupt priority (default `1`).
   */
  MSPM0I2C(DmaResources res, RawData stage_buffer = {},
           I2C::Configuration config = {100000}, uint32_t irq_priority = 1);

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
  /// DMA 操作虚表（仅 DMA 构造函数绑定） / DMA operations table (bound only by the DMA
  /// ctor).
  struct DmaOps
  {
    bool (*configure)(I2C_Regs* instance, uint8_t tx_ch,
                      uint8_t rx_ch);  ///< 配置 DMA 通道 / Configure DMA channels.
    void (*start_tx)(I2C_Regs* instance, uint8_t tx_ch, const uint8_t* src,
                     size_t len);  ///< 启动 TX DMA / Start TX DMA.
    void (*start_rx)(I2C_Regs* instance, uint8_t rx_ch, uint8_t* dst,
                     size_t len);  ///< 启动 RX DMA / Start RX DMA.
    void (*stop)(I2C_Regs* instance, uint8_t tx_ch,
                 uint8_t rx_ch);     ///< 停止 DMA / Stop DMA channels.
    bool (*tx_done)(uint8_t tx_ch);  ///< 查询 TX DMA 完成 / Check TX DMA completion.
    bool (*rx_done)(uint8_t rx_ch);  ///< 查询 RX DMA 完成 / Check RX DMA completion.
  };

  static const DmaOps DMA_OPS;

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

  void InitCommon(I2C::Configuration config, uint32_t irq_priority);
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
  RawData stage_buffer_{};
  const DmaOps* dma_ops_ = nullptr;
  uint8_t dma_rx_channel_ = INVALID_DMA_CHANNEL;
  uint8_t dma_tx_channel_ = INVALID_DMA_CHANNEL;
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
 * @brief 由 SysConfig 宏生成带实例级 DMA 通道的 MSPM0I2C 构造参数 /
 *        MSPM0I2C constructor arguments with explicit per-instance DMA channels.
 * @param name SysConfig 中定义的 I2C 外设名称前缀 / Peripheral macro prefix defined in
 * SysConfig.
 * @param clock_hz I2C 输入时钟，即该实例所在电源域的 BUSCLK（PD0 为 ULPCLK，PD1 为
 *        MCLK）；SysConfig 不导出该频率 / I2C input clock, the BUSCLK of the instance's
 *        power domain (ULPCLK for PD0, MCLK for PD1); SysConfig does not export it.
 * @param dma_rx_name RX DMA 通道宏前缀 / RX DMA channel macro prefix.
 * @param dma_tx_name TX DMA 通道宏前缀 / TX DMA channel macro prefix.
 * @param stage_addr 多段写暂存缓冲区地址（可为 `nullptr`） / Staging buffer pointer
 * (nullable).
 * @param stage_size 多段写暂存缓冲区字节数（可为 `0`） / Staging buffer size in bytes
 * (may be `0`).
 */
#define MSPM0_I2C_DMA_INIT(name, clock_hz, dma_rx_name, dma_tx_name, stage_addr,         \
                           stage_size)                                                   \
  ::LibXR::MSPM0I2C::DmaResources{name##_INST,                                           \
                                  name##_INST_INT_IRQN,                                  \
                                  static_cast<uint32_t>(clock_hz),                       \
                                  static_cast<uint32_t>(name##_BUS_SPEED_HZ),            \
                                  ::LibXR::MSPM0I2C::ResolveIndex(name##_INST_INT_IRQN), \
                                  static_cast<uint8_t>(dma_rx_name##_CHAN_ID),           \
                                  static_cast<uint8_t>(dma_tx_name##_CHAN_ID)},          \
      ::LibXR::RawData                                                                   \
  {                                                                                      \
    (stage_addr), (stage_size)                                                           \
  }

/**
 * @brief MSPM0I2C 默认 DMA 构造宏（与 `MSPM0_SPI_INIT` 对称的 `MSPM0_I2C_DMA_INIT` 别名）
 * / Alias of `MSPM0_I2C_DMA_INIT` (symmetric with `MSPM0_SPI_INIT`).
 */
#define MSPM0_I2C_INIT(name, clock_hz, dma_rx_name, dma_tx_name, stage_addr, stage_size) \
  MSPM0_I2C_DMA_INIT(name, clock_hz, dma_rx_name, dma_tx_name, stage_addr, stage_size)

/**
 * @brief 由 SysConfig 宏生成纯 FIFO 中断模式的 MSPM0I2C 构造参数 /
 *        MSPM0I2C constructor arguments for FIFO-IRQ-only mode (no DMA).
 * @param name SysConfig 中定义的 I2C 外设名称前缀 / Peripheral macro prefix defined in
 * SysConfig.
 * @param clock_hz I2C 输入时钟（所在电源域 BUSCLK） / I2C input clock (power domain
 * BUSCLK).
 */
#define MSPM0_I2C_IRQ_INIT(name, clock_hz)                              \
  ::LibXR::MSPM0I2C::Resources                                          \
  {                                                                     \
    name##_INST, name##_INST_INT_IRQN, static_cast<uint32_t>(clock_hz), \
        static_cast<uint32_t>(name##_BUS_SPEED_HZ),                     \
        ::LibXR::MSPM0I2C::ResolveIndex(name##_INST_INT_IRQN)           \
  }

}  // namespace LibXR
