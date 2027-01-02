#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "double_buffer.hpp"
#include "driver/gpio.h"
#include "esp_def.hpp"
#include "esp_intr_alloc.h"
#include "esp_private/critical_section.h"
#include "hal/uart_hal.h"
#include "hal/uart_types.h"
#include "serialized_service.hpp"
#include "soc/periph_defs.h"
#include "soc/soc_caps.h"
#include "uart.hpp"

#if SOC_GDMA_SUPPORTED && SOC_UHCI_SUPPORTED
#include "esp_private/gdma.h"
#include "esp_private/gdma_link.h"
#include "hal/uhci_hal.h"
#endif

namespace LibXR
{

class ESP32UART;

/// ESP32 UART 读端口：上层出队后回调后端继续排空硬件 FIFO /
/// ESP32 UART read port: notifies backend to drain hardware FIFO on queue space.
class ESP32UARTReadPort : public ReadPort
{
 public:
  /**
   * @brief 构造读端口 / Construct the read port.
   * @param size RX 队列容量（字节）/ RX queue capacity in bytes.
   * @param owner 所属 UART 后端 / Owning UART backend.
   */
  explicit ESP32UARTReadPort(size_t size, ESP32UART& owner)
      : ReadPort(size), owner_(owner)
  {
  }

 protected:
  void OnReadQueueSpaceAvailable(bool in_isr) override;

 private:
  ESP32UART& owner_;
};

/**
 * @brief 支持 FIFO 和 GDMA 的 ESP UART 后端 / ESP UART backend with FIFO and GDMA.
 *
 * FIFO 按硬件实际接收量消费 WriteQueue；GDMA 将完整请求复制到发送半区后完成请求，
 * DMA 完成仅释放半区。接收通过 ReadQueue 发布，配置和中断进展由同一处理器串行执行。
 * FIFO consumes actual accepted prefixes; GDMA completes requests after copying them
 * into TX halves, with DMA completion only releasing storage. RX uses ReadQueue;
 * one service serializes configuration and interrupt progress.
 *
 * @note UART 使用普通中断，Flash 擦写导致缓存关闭时暂缓执行；持续接收可能溢出。
 *       UART interrupts are deferred while flash operations disable cache; sustained
 *       input may overflow hardware storage.
 * @note 接收 FIFO 满时保留数据等待软件空间；GDMA 则回收已完成描述符，丢弃放不下的尾部。
 *       FIFO RX retains bytes until software space is available; GDMA recycles completed
 *       descriptors and discards excess bytes that do not fit.
 */
class ESP32UART : public UART
{
  friend class ESP32UARTReadPort;

 public:
  static constexpr int PIN_NO_CHANGE =
      -1;  ///< 保持引脚映射不变 / Keep pin mapping unchanged.

  /**
   * @brief 构造并初始化 ESP UART / Construct and initialize an ESP UART.
   * @param uart_num UART 外设编号 / UART peripheral number.
   * @param tx_pin 发送 GPIO / TX GPIO.
   * @param rx_pin 接收 GPIO / RX GPIO.
   * @param rts_pin RTS GPIO，PIN_NO_CHANGE 表示不修改 / RTS GPIO, or PIN_NO_CHANGE.
   * @param cts_pin CTS GPIO，PIN_NO_CHANGE 表示不修改 / CTS GPIO, or PIN_NO_CHANGE.
   * @param rx_buffer_size 接收软件队列容量 / RX software queue capacity.
   * @param tx_buffer_size 发送软件队列和单个 DMA 半区容量 / TX queue and DMA half
   * capacity.
   * @param tx_queue_size 写请求队列容量，须大于零 / Positive write request capacity.
   * @param config 初始帧格式和波特率 / Initial framing and baud rate.
   * @param enable_dma 在芯片支持时使用 GDMA，否则使用 FIFO / Use GDMA if supported, else
   * FIFO.
   */
  ESP32UART(uart_port_t uart_num, int tx_pin, int rx_pin, int rts_pin = PIN_NO_CHANGE,
            int cts_pin = PIN_NO_CHANGE, size_t rx_buffer_size = 1024,
            size_t tx_buffer_size = 512, uint32_t tx_queue_size = 5,
            UART::Configuration config = {115200, UART::Parity::NO_PARITY, 8, 1},
            bool enable_dma = true);

  /**
   * @brief 提交帧格式和波特率配置 / Submit framing and baud configuration.
   * @param config 目标配置 / Requested configuration.
   * @param in_isr 当前是否在中断中 / Whether called in an ISR.
   * @return `OK` 表示配置已接纳（于传输边界异步生效）；`BUSY` 表示配置槽已被占用；
   *         `ARG_ERR` 表示参数无效；`STATE_ERR` 表示硬件未初始化。 /
   *         `OK` if admitted (applied asynchronously at the transfer boundary); `BUSY`
   *         if the config slot is occupied; `ARG_ERR` for invalid parameters;
   *         `STATE_ERR` if hardware is uninitialized.
   * @note GDMA 等已有半区结束，FIFO 等队列与硬件空；源时钟频率须保持不变。
   *       GDMA waits for claimed halves; FIFO waits for drain. Keep source clock fixed.
   */
  ErrorCode SetConfig(UART::Configuration config, bool in_isr = false) override;

  /// 切换 UART 内部环回模式 / Toggle UART internal loopback.
  ErrorCode SetLoopback(bool enable);

  /// `WritePort` 使用的队列驱动 TX 入口 / Queue-driven TX entry for `WritePort`.
  static void WriteFun(WritePort& port, bool in_isr);

 private:
  static uint8_t* AllocateTxStorage(size_t size);
  static ErrorCode ResolveUartPeriph(uart_port_t uart_num, periph_module_t& out);
  static bool ResolveWordLength(uint8_t data_bits, uart_word_length_t& out);
  static bool ResolveStopBits(uint8_t stop_bits, uart_stop_bits_t& out);
  static uart_parity_t ResolveParity(UART::Parity parity);
  static void UartIsrEntry(void* arg);

#if SOC_GDMA_SUPPORTED && SOC_UHCI_SUPPORTED
  static bool DmaTxEofCallback(gdma_channel_handle_t dma_chan,
                               gdma_event_data_t* event_data, void* user_data);
  static bool DmaTxDescrErrCallback(gdma_channel_handle_t dma_chan,
                                    gdma_event_data_t* event_data, void* user_data);
  static bool DmaRxDoneCallback(gdma_channel_handle_t dma_chan,
                                gdma_event_data_t* event_data, void* user_data);
  static bool DmaRxDescrErrCallback(gdma_channel_handle_t dma_chan,
                                    gdma_event_data_t* event_data, void* user_data);
#endif

  ErrorCode InitUartHardware();
  ErrorCode ConfigurePins();
  ErrorCode InstallUartIsr();
  void ConfigureRxInterruptPath();

#if SOC_GDMA_SUPPORTED && SOC_UHCI_SUPPORTED
  ErrorCode InitDmaBackend();
  bool StartDmaTx();
  void HandleDmaRxDone(gdma_event_data_t* event_data, bool in_isr);
  void HandleDmaRxError(bool in_isr);
  void StopDmaRx(bool in_isr);
  void ResetDmaRxDescriptors(bool in_isr);
  void StartDmaRx(bool in_isr);
  void HandleDmaTxError(bool in_isr);
#endif

  ErrorCode TryStartTx(bool in_isr);
  bool LoadActiveTxFromQueue(bool in_isr);
  bool LoadPendingTxFromQueue(bool in_isr);
  bool PromotePendingTxToActive();
  bool StartActiveTransfer(bool in_isr);
  bool StartAndReportActive(bool in_isr);
  void ClearActiveTx();
  void FillTxFifo(bool in_isr);
  void PushRxBytes(const uint8_t* data, size_t size, bool in_isr);
  void DrainRxFifo(bool in_isr);
  void HandleUartInterrupt();
  void EnableUartInterrupt(uint32_t mask);
  void DisableUartInterrupt(uint32_t mask);
  void ClearUartInterrupt(uint32_t mask);
  void DisableAndClearUartInterrupt(uint32_t mask);
  uint32_t CaptureUartInterrupt(uint32_t mask);
  void OnTxTransferDone(bool in_isr, ErrorCode result);

  static constexpr uint32_t EVENT_WRITE = 1U << 0U;
  static constexpr uint32_t EVENT_TX_DONE = 1U << 1U;
  static constexpr uint32_t EVENT_RX_WORK = 1U << 2U;
  static constexpr uint32_t EVENT_CONFIG = 1U << 3U;
  static constexpr uint32_t EVENT_TX_WORK = 1U << 4U;
  static constexpr uint32_t EVENT_TX_ERROR = 1U << 5U;
  static constexpr uint32_t EVENT_RX_ERROR = 1U << 6U;

  enum class ConfigState : uint32_t
  {
    EMPTY,
    RESERVED,
    PUBLISHED,
  };

  /// 串行处理收发、错误和配置进展 / Serialize I/O, errors, and configuration.
  void ServiceEvents(uint32_t events, bool in_isr);
  /// 使用已验证参数配置硬件 / Apply validated settings to hardware.
  ErrorCode ApplyConfig(const UART::Configuration& config);
  /// 在当前模式的边界应用配置 / Apply configuration at the mode-specific boundary.
  bool TryApplyPublishedConfig(bool in_isr);

  uart_port_t uart_num_;  ///< UART 外设编号 / UART peripheral number.
  int tx_pin_;            ///< 发送 GPIO / TX GPIO or PIN_NO_CHANGE.
  int rx_pin_;            ///< 接收 GPIO / RX GPIO or PIN_NO_CHANGE.
  int rts_pin_;           ///< RTS GPIO / RTS GPIO or PIN_NO_CHANGE.
  int cts_pin_;           ///< CTS GPIO / CTS GPIO or PIN_NO_CHANGE.

  UART::Configuration config_;  ///< 已应用的帧格式 / Applied framing configuration.
  uint32_t uart_sclk_hz_ = 0U;  ///< 源时钟频率快照 / Source-clock frequency snapshot.

  uint8_t* rx_isr_buffer_ = nullptr;  ///< FIFO 接收临时缓冲 / FIFO RX staging buffer.
  size_t rx_isr_buffer_size_ = 0;     ///< 接收临时缓冲大小 / RX staging capacity.

  uint8_t* tx_storage_ = nullptr;  ///< 发送半区存储 / TX half-buffer storage.
  DoubleBuffer tx_dma_buffer_{};   ///< DMA 发送双缓冲 / DMA TX double buffer.
  size_t tx_active_length_ = 0U;   ///< 当前发送字节数 / Active TX byte count.
  bool tx_active_valid_ = false;  ///< 当前半区是否含有效数据 / Active half contains data.
  bool tx_busy_ = false;          ///< 发送硬件是否忙 / Whether TX hardware is busy.

  bool uart_hw_enabled_ = false;              ///< UART 是否已初始化 / UART initialized.
  uart_hal_context_t uart_hal_ = {};          ///< UART HAL 上下文 / UART HAL context.
  intr_handle_t uart_intr_handle_ = nullptr;  ///< UART 中断句柄 / UART interrupt handle.
  bool uart_isr_installed_ = false;           ///< 中断是否已注册 / ISR registered.
  bool dma_requested_ = true;                 ///< 构造时的 DMA 请求 / Requested DMA mode.

  /// 收发与配置的串行处理器 / Serialized I/O and configuration service.
  SerializedService service_{};
  /// 待应用配置 / Pending configuration.
  UART::Configuration requested_config_{};
  /// 配置槽发布状态 / Configuration slot publication state.
  std::atomic<ConfigState> config_state_{ConfigState::EMPTY};
  /// 仅保护中断寄存器访问 / Protects interrupt-register access only.
  DECLARE_CRIT_SECTION_LOCK_IN_STRUCT(irq_lock_)

  ESP32UARTReadPort _read_port;  ///< 接收端口 / Read port.
  WritePort _write_port;         ///< 发送端口 / Write port.

#if SOC_GDMA_SUPPORTED && SOC_UHCI_SUPPORTED
  bool dma_backend_enabled_ = false;  ///< GDMA 模式是否启用 / GDMA enabled.
  uhci_hal_context_t uhci_hal_ = {};  ///< UHCI HAL 上下文 / UHCI HAL context.
  gdma_channel_handle_t tx_dma_channel_ = nullptr;  ///< 发送 GDMA 通道 / TX GDMA channel.
  gdma_channel_handle_t rx_dma_channel_ = nullptr;  ///< 接收 GDMA 通道 / RX GDMA channel.
  uintptr_t tx_dma_head_addr_[2] = {0U, 0U};  ///< 两个发送链表头地址 / Two TX list heads.
  uintptr_t* tx_dma_node_addrs_[2] = {nullptr,
                                      nullptr};  ///< 发送链节点数组 / TX chain items.
  size_t tx_dma_item_count_ = 0U;  ///< 每半区发送节点数 / TX items per half.
  size_t tx_dma_item_cap_ = 0U;    ///< 单节点最大负载字节 / Max bytes per item.
  gdma_link_list_handle_t rx_dma_link_ = nullptr;  ///< 接收描述符环 / RX descriptor ring.
  uint8_t* rx_dma_storage_ = nullptr;              ///< 接收 DMA 存储 / RX DMA storage.
  size_t rx_dma_chunk_size_ = 0;                   ///< 单个接收节点大小 / RX node size.
  uint32_t rx_dma_node_index_ = 0;  ///< 最早待处理的接收节点 / Oldest RX node index.
#endif
};

}  // namespace LibXR
