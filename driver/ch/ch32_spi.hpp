#pragma once

#include <cstdint>
#include <cstring>
#include <optional>

#include "libxr_def.hpp"
#include DEF2STR(LIBXR_CH32_CONFIG_FILE)

#ifdef SPI
#undef SPI
#endif

#include "ch32_spi_def.hpp"
#include "libxr_rw.hpp"
#include "spi.hpp"

namespace LibXR
{

/**
 * @brief CH32 SPI 驱动实现 / CH32 SPI driver implementation
 */
class CH32SPI : public SPI
{
 public:
  /**
   * @brief 构造 SPI 对象 / Construct SPI object
   * @param id SPI 外设编号 / SPI peripheral ID.
   * @param dma_rx 接收 DMA 缓冲区 / RX DMA buffer.
   * @param dma_tx 发送 DMA 缓冲区 / TX DMA buffer.
   * @param sck_port SCK 端口 / SCK GPIO port.
   * @param sck_pin SCK 引脚 / SCK GPIO pin.
   * @param miso_port MISO 端口 / MISO GPIO port.
   * @param miso_pin MISO 引脚 / MISO GPIO pin.
   * @param mosi_port MOSI 端口 / MOSI GPIO port.
   * @param mosi_pin MOSI 引脚 / MOSI GPIO pin.
   * @param pin_remap 引脚重映射 / Pin remap configuration.
   * @param master_mode 是否为主机模式 / Master mode flag.
   * @param firstbit_msb 是否高位先行 / MSB first flag.
   * @param prescaler 波特率分频 / Baud rate prescaler.
   * @param dma_enable_min_size 启用 DMA/中断异步传输的最小传输长度（不大于该值时轮询；
   *                            低速 SCK 下如需避免短传输轮询，可设为 `0`） /
   *                            Minimum size to enable DMA/IRQ async transfer (set to `0`
   *                            on low-SCK buses to avoid polling transfers).
   * @param config 初始 SPI 配置 / Initial SPI configuration.
   * @param irq_priority 可选 PFIC 原始 `IPRIOR` 编码字节（非逻辑等级；有效位主要在
   *                     `[7:5]`，抢占/子优先级划分取决于芯片与嵌套配置），用于所启用的
   *                     DMA 或 SPI 中断线；留空（`std::nullopt`）保持 BSP 当前配置。 /
   *                     Optional raw PFIC `IPRIOR` byte (not an unshifted level;
   *                     effective bits are mainly `[7:5]`, split per chip/nesting
   *                     config) for enabled DMA or SPI IRQs; `std::nullopt` keeps BSP
   *                     settings.
   * @param enable_dma 是否启用 DMA（false 时超过阈值使用纯 SPI 中断异步） / Whether to
   *                   enable DMA (when false, transfers above threshold use SPI IRQ).
   */
  CH32SPI(ch32_spi_id_t id, RawData dma_rx, RawData dma_tx, GPIO_TypeDef* sck_port,
          uint16_t sck_pin, GPIO_TypeDef* miso_port, uint16_t miso_pin,
          GPIO_TypeDef* mosi_port, uint16_t mosi_pin, uint32_t pin_remap = 0,
          bool master_mode = true, bool firstbit_msb = true,
          uint16_t prescaler = SPI_BaudRatePrescaler_64, uint32_t dma_enable_min_size = 3,
          SPI::Configuration config = {SPI::ClockPolarity::LOW, SPI::ClockPhase::EDGE_1},
          std::optional<uint8_t> irq_priority = std::nullopt, bool enable_dma = true);

  /// SPI 接口实现 / SPI interface overrides
  ErrorCode ReadAndWrite(RawData read_data, ConstRawData write_data, Callback callback,
                         bool in_isr) override;
  ErrorCode SetConfig(SPI::Configuration config) override;

  ErrorCode Transfer(bool second, size_t size, Callback callback, bool in_isr) override;
  uint32_t GetMaxBusSpeed() const override;
  SPI::Prescaler GetMinPrescaler() const override;
  SPI::Prescaler GetMaxPrescaler() const override;

  /// DMA 接收中断回调 / DMA RX interrupt callback
  void RxDmaIRQHandler();
  /// DMA 发送中断回调 / DMA TX interrupt callback
  void TxDmaIRQHandler();
  /// SPI 外设中断回调（无 DMA 异步路径） / SPI IRQ handler for no-DMA async transfers.
  void SpiIRQHandler();

  /// 轮询传输辅助函数 / Polling transfer helper
  ErrorCode PollingTransfer(uint8_t* rx, uint32_t rx_len, const uint8_t* tx,
                            uint32_t tx_len, uint32_t len, bool in_isr);

  static CH32SPI* map_[CH32_SPI_NUMBER];  ///< 按 SPI 外设 ID 索引的实例映射表 / Driver
                                          ///< instance map indexed by SPI ID.

 private:
  inline bool Busy() const
  {
    return busy_ ||
           (mode_ == SPI_Mode_Master &&
            SPI_I2S_GetFlagStatus(instance_, SPI_I2S_FLAG_BSY) != RESET) ||
           (enable_dma_ &&
            ((dma_rx_channel_->CNTR != 0) || (dma_tx_channel_->CNTR != 0)));
  }

  void StartDmaDuplex(uint32_t count);
  void StopDma();
  void StartItDuplex(uint8_t* rx, uint32_t rx_len, const uint8_t* tx, uint32_t tx_len,
                     uint32_t total, Callback completion);
  uint8_t NextItTxByte();
  ErrorCode WaitTransferIdle(bool in_isr = false);

  void PrepareTxBuffer(ConstRawData write_data, uint32_t need_len);

  static SPI::Prescaler MapCH32PrescalerToEnum(uint16_t p);
  static bool MapEnumToCH32Prescaler(SPI::Prescaler p, uint16_t& out);

 public:
  SPI_TypeDef* instance_;  ///< CH32 SPI 外设寄存器基址 / SPI peripheral registers.
  DMA_Channel_TypeDef* dma_rx_channel_;  ///< RX DMA 通道 / RX DMA channel.
  DMA_Channel_TypeDef* dma_tx_channel_;  ///< TX DMA 通道 / TX DMA channel.
  ch32_spi_id_t id_;                     ///< SPI 实例编号 / SPI instance ID.
  uint32_t dma_enable_min_size_;  ///< 启用 DMA/中断异步的最小字节数 / Minimum transfer
                                  ///< size for DMA/IRQ async.
  bool enable_dma_ = true;        ///< 是否启用 DMA / DMA enable flag.

  Callback completion_;  ///< 当前异步传输完成回调 / Active transfer completion callback.
  bool transfer_second_ = false;  ///< 是否使用第二槽位缓冲 / Use second buffer slot flag.
  RawData read_buff_;             ///< 当前接收缓冲区 / Active receive buffer.
  bool busy_ = false;             ///< 传输忙碌标志 / Active transfer busy flag.
  uint8_t* it_rx_ptr_ = nullptr;  ///< 中断模式接收指针 / IRQ-mode RX pointer.
  const uint8_t* it_tx_ptr_ = nullptr;  ///< 中断模式发送指针 / IRQ-mode TX pointer.
  uint32_t it_rx_len_ = 0U;  ///< 中断模式有效接收长度 / IRQ-mode valid RX length.
  uint32_t it_tx_len_ = 0U;  ///< 中断模式有效发送长度 / IRQ-mode valid TX length.
  uint32_t it_rx_idx_ = 0U;  ///< 中断模式已接收字节数 / IRQ-mode RX index.
  uint32_t it_tx_idx_ = 0U;  ///< 中断模式已发送字节数 / IRQ-mode TX index.
  uint32_t it_total_ = 0U;   ///< 中断模式总字节数 / IRQ-mode total transfer length.

  uint16_t mode_;       ///< 主从模式配置（SPI_Mode_Master / Slave） / SPI_Mode_Master /
                        ///< SPI_Mode_Slave
  uint16_t datasize_;   ///< 数据位宽（默认 8 位） / SPI_DataSize_8b by default
  uint16_t firstbit_;   ///< 位序（MSB/LSB） / SPI_FirstBit_MSB / SPI_FirstBit_LSB
  uint16_t prescaler_;  ///< 分频配置 / SPI_BaudRatePrescaler_x
  uint16_t nss_ = SPI_NSS_Soft;  ///< 片选管理模式 / NSS management mode.

  GPIO_TypeDef* sck_port_;   ///< SCK 引脚端口 / SCK GPIO port.
  uint16_t sck_pin_;         ///< SCK 引脚掩码 / SCK GPIO pin mask.
  GPIO_TypeDef* miso_port_;  ///< MISO 引脚端口 / MISO GPIO port.
  uint16_t miso_pin_;        ///< MISO 引脚掩码 / MISO GPIO pin mask.
  GPIO_TypeDef* mosi_port_;  ///< MOSI 引脚端口 / MOSI GPIO port.
  uint16_t mosi_pin_;        ///< MOSI 引脚掩码 / MOSI GPIO pin mask.
};

}  // namespace LibXR
