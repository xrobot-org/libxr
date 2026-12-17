#pragma once

#include <ti/driverlib/dl_dma.h>
#include <ti/driverlib/dl_spi.h>

#include "spi.hpp"
#include "ti_msp_dl_config.h"

namespace LibXR
{

/**
 * @brief MSPM0 SPI 控制器 / MSPM0 SPI controller.
 *
 * @note 构造时禁用 SPI 中断、设置 RX 与 TX FIFO 触发阈值均为 1 帧，并按
 *       `irq_priority`（默认 1，低于 SysTick 时基 0）设置 SPI 中断优先级；异步传输
 *       按需开启 `DMA_DONE_RX`/FIFO 及错误中断；SysConfig 中该实例的中断、FIFO 阈值和
 *       优先级设置会被覆盖。
 *       The constructor disables SPI interrupts, sets both the RX and TX FIFO
 *       thresholds to 1 frame, and configures NVIC `irq_priority` (default 1, below
 *       SysTick timebase priority 0), while async transfers enable `DMA_DONE_RX`/FIFO
 *       and error interrupts on demand; SysConfig interrupt, FIFO threshold, and
 *       priority settings for the instance are overridden.
 */
class MSPM0SPI : public SPI
{
 public:
  /// 表示未绑定 DMA 通道的无 DMA 哨兵值 / Sentinel indicating no DMA channel assigned.
  static constexpr uint8_t INVALID_DMA_CHANNEL = 0xFFU;

  /**
   * @brief MSPM0 SPI 硬件资源描述 / MSPM0 SPI hardware resource descriptor.
   */
  struct Resources
  {
    SPI_Regs* instance;   ///< SPI 外设寄存器指针 / SPI peripheral register pointer.
    IRQn_Type irqn;       ///< SPI 中断号 / SPI interrupt number.
    uint32_t clock_freq;  ///< 外设输入时钟频率（Hz） / Peripheral clock frequency (Hz).
    uint8_t index;        ///< 内部实例表索引 / Internal instance index.
    uint8_t dma_rx_channel =
        INVALID_DMA_CHANNEL;  ///< RX DMA 通道号 / RX DMA channel index.
    uint8_t dma_tx_channel =
        INVALID_DMA_CHANNEL;  ///< TX DMA 通道号 / TX DMA channel index.
  };

  /**
   * @brief 构造 MSPM0SPI 主机驱动实例 / Construct an `MSPM0SPI` master driver instance.
   * @param res 硬件资源描述；若 `dma_rx_channel` 与 `dma_tx_channel` 同为
   *            `INVALID_DMA_CHANNEL` 则禁用 DMA 并使用 SPI FIFO 中断异步 /
   *            Hardware resource descriptor; setting both DMA channels to
   *            `INVALID_DMA_CHANNEL` disables DMA and uses SPI FIFO IRQ async.
   * @param dma_rx_buffer RX DMA 缓冲区（无 DMA 时可传空） / RX DMA buffer (may be empty
   * without DMA).
   * @param dma_tx_buffer TX DMA 缓冲区（无 DMA 时可传空） / TX DMA buffer (may be empty
   * without DMA).
   * @param dma_enable_min_size 启用 DMA/中断异步的最小传输字节数（不大于该值时轮询；
   *                            低速 SCK 下如需避免短传输轮询，可设为 `0`） /
   *                            Minimum transfer size for DMA/IRQ async transfers (set to
   *                            `0` on low-SCK buses to avoid polling transfers).
   * @param config 初始 SPI 总线配置 / Initial SPI bus configuration.
   * @param irq_priority SPI 中断优先级（默认 `1U`；必须 `>= 1U` 且
   *                     `< (1U << __NVIC_PRIO_BITS)`，低于时基优先级 `0`） /
   *                     SPI interrupt priority (default `1U`; must be `>= 1U` and
   *                     `< (1U << __NVIC_PRIO_BITS)`, below timebase priority `0`).
   */
  MSPM0SPI(Resources res, RawData dma_rx_buffer, RawData dma_tx_buffer,
           uint32_t dma_enable_min_size = 3,
           SPI::Configuration config = {SPI::ClockPolarity::LOW, SPI::ClockPhase::EDGE_1,
                                        SPI::Prescaler::DIV_4, false},
           uint32_t irq_priority = 1U);

  ErrorCode ReadAndWrite(RawData read_data, ConstRawData write_data, Callback callback,
                         bool in_isr = false) override;

  ErrorCode SetConfig(SPI::Configuration config) override;

  uint32_t GetMaxBusSpeed() const override;

  Prescaler GetMinPrescaler() const override;

  Prescaler GetMaxPrescaler() const override;

  ErrorCode Transfer(bool second, size_t size, Callback callback,
                     bool in_isr = false) override;

  /**
   * @brief 分发指定 SPI 实例的 DMA/外设中断 / Dispatch interrupt events for an SPI
   * instance.
   * @param index SPI 实例索引 / SPI instance index.
   */
  static void OnInterrupt(uint8_t index);

  /**
   * @brief 根据 SPI 中断号解析内部实例索引 / Resolve the internal instance index from an
   *        SPI IRQn.
   * @param irqn MSPM0 SPI 中断号 / MSPM0 SPI interrupt number.
   * @return 对应实例索引 / Resolved instance index.
   */
  static constexpr uint8_t ResolveIndex(IRQn_Type irqn)
  {
    switch (irqn)
    {
#if defined(SPI0_BASE)
      case SPI0_INT_IRQn:
        return 0;
#endif
#if defined(SPI1_BASE)
      case SPI1_INT_IRQn:
        return 1;
#endif
#if defined(SPI2_BASE)
      case SPI2_INT_IRQn:
        return 2;
#endif
      default:
        return INVALID_INSTANCE_INDEX;
    }
  }

 private:
  enum class DmaMode : uint8_t
  {
    DUPLEX,
    RX_ONLY
  };

#if defined(SPI2_BASE)
  static constexpr uint8_t MAX_SPI_INSTANCES = 3;
#elif defined(SPI1_BASE)
  static constexpr uint8_t MAX_SPI_INSTANCES = 2;
#else
  static constexpr uint8_t MAX_SPI_INSTANCES = 1;
#endif
  static constexpr uint8_t INVALID_INSTANCE_INDEX = 0xFF;
  static constexpr uint32_t RX_ONLY_REPEAT_TX_MAX_FRAMES = 256U;

  ErrorCode PollingTransfer(uint8_t* rx, uint32_t rx_len, const uint8_t* tx,
                            uint32_t tx_len, uint32_t len, bool in_isr);

  void FinishTransfer(bool in_isr, ErrorCode result);

  void StartDmaDuplex(uint32_t count);

  void StartDmaRxOnly(uint32_t offset, uint32_t count);

  void StopDma();

  void StartItTransfer(uint8_t* rx, uint32_t rx_len, const uint8_t* tx, uint32_t tx_len,
                       uint32_t total, Callback callback);

  void PumpItFifos();

  void HandleInterrupt();

  bool Busy() const;

  Resources res_;
  uint32_t dma_enable_min_size_;
  bool dma_enabled_ = false;
  Callback completion_;
  bool transfer_second_ = false;
  RawData read_buff_;
  DmaMode dma_mode_ = DmaMode::DUPLEX;
  uint32_t rx_only_offset_ = 0;
  uint32_t rx_only_remaining_ = 0;
  uint8_t* it_rx_ptr_ = nullptr;
  const uint8_t* it_tx_ptr_ = nullptr;
  uint32_t it_rx_len_ = 0U;
  uint32_t it_tx_len_ = 0U;
  uint32_t it_rx_idx_ = 0U;
  uint32_t it_tx_idx_ = 0U;
  uint32_t it_total_ = 0U;
  bool it_active_ = false;
  bool dma_wait_idle_ = false;
  volatile bool busy_ = false;

  static MSPM0SPI* instance_map_[MAX_SPI_INSTANCES];
};

/**
 * @brief 由 SysConfig 宏生成 MSPM0SPI 构造参数 / MSPM0SPI constructor arguments from
 *        SysConfig macros.
 * @param clock_hz SPI 输入时钟，即该实例所在电源域的 BUSCLK（PD0 为 ULPCLK，PD1 为
 *        MCLK）；SysConfig 在 SYSCFG_DL_NAME_init 的注释中给出该值 / SPI input clock,
 *        the BUSCLK of the instance's power domain (ULPCLK for PD0, MCLK for PD1);
 *        SysConfig states it in a comment of SYSCFG_DL_NAME_init.
 */
#define MSPM0_SPI_INIT(name, clock_hz, dma_rx_name, dma_tx_name, rx_buffer_addr,      \
                       rx_buffer_size, tx_buffer_addr, tx_buffer_size, dma_min_size)  \
  ::LibXR::MSPM0SPI::Resources{name##_INST,                                           \
                               name##_INST_INT_IRQN,                                  \
                               static_cast<uint32_t>(clock_hz),                       \
                               ::LibXR::MSPM0SPI::ResolveIndex(name##_INST_INT_IRQN), \
                               static_cast<uint8_t>(dma_rx_name##_CHAN_ID),           \
                               static_cast<uint8_t>(dma_tx_name##_CHAN_ID)},          \
      ::LibXR::RawData{(rx_buffer_addr), (rx_buffer_size)},                           \
      ::LibXR::RawData{(tx_buffer_addr), (tx_buffer_size)}, (dma_min_size)

}  // namespace LibXR
