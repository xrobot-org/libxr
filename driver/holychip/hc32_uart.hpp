#pragma once

#include <cstdint>

#include "gpio.hpp"
#include "hc32_def.hpp"
#include "serialized_service.hpp"
#include "uart.hpp"

namespace LibXR
{

/**
 * @class HC32UART
 * @brief 中断收发的 HC32F401 UART 驱动 / Interrupt-driven HC32F401 UART driver.
 *
 * 写请求在全部字节写入发送寄存器后完成。接收队列满时丢弃新收到的字节。
 * 驱动定义 USART1～USART3 和 UART4、UART5 的中断入口。
 * A write completes once all its bytes reach the transmit register. New RX bytes are
 * dropped while the RX queue is full. The driver defines the USART1 to USART3 and
 * UART4, UART5 vectors.
 *
 * @pre 时基已就绪，BSP 已配置引脚复用 / The timebase is ready and pins are muxed.
 */
class HC32UART : public UART
{
 public:
  /**
   * @brief 构造 UART / Construct a UART.
   * @param uart USART 或 UART 外设 / USART or UART peripheral.
   * @param tx_queue_size 写请求队列容量，必须大于零 / Positive write request capacity.
   * @param tx_buffer_size 发送字节队列容量，必须大于零 / Positive TX byte capacity.
   * @param rx_queue_capacity 接收字节队列容量，必须大于零 / Positive RX byte capacity.
   * @param config 初始配置 / Initial configuration.
   * @param de 可选的 RS-485 发送使能引脚，高电平发送；`nullptr` 表示普通 UART。
   *           Optional active-high RS-485 driver-enable pin; `nullptr` for plain UART.
   * @param irq_priority 中断优先级，必须大于 0 / IRQ priority, above 0.
   */
  HC32UART(USART_TypeDef& uart, uint32_t tx_queue_size, uint32_t tx_buffer_size,
           uint32_t rx_queue_capacity, UART::Configuration config, GPIO* de,
           uint32_t irq_priority);

  /**
   * @brief 设置 UART 配置 / Set the UART configuration.
   * @param config 目标配置，仅支持 8 位数据 / Requested configuration, 8 data bits only.
   * @param in_isr 调用者是否位于中断上下文 / Whether the caller is in an ISR.
   * @return 成功返回 OK；发送未结束返回 BUSY；参数不支持返回 ARG_ERR 或 NOT_SUPPORT。
   *         OK on success, BUSY while transmitting, ARG_ERR or NOT_SUPPORT otherwise.
   */
  ErrorCode SetConfig(UART::Configuration config, bool in_isr = false) override;

  /**
   * @brief 分发 UART 中断 / Dispatch a UART interrupt.
   * @param index 实例编号，USART1 为 0 / Instance index, 0 for USART1.
   */
  static void OnInterrupt(uint32_t index);

 private:
  enum class TxState : uint8_t
  {
    IDLE,
    SENDING,
    DRAINING,
  };

  static void WriteFun(WritePort& port, bool in_isr);
  ErrorCode EncodeConfig(UART::Configuration config, uint32_t& cr0,
                         uint32_t& divider) const;
  void ApplyConfig(uint32_t cr0, uint32_t divider);
  void HandleInterrupt();
  void Receive();
  void ServiceTx(bool in_isr);
  void AdvanceTx(bool in_isr);
  bool SendNextByte(bool in_isr);
  void SetTxInterrupts(uint32_t enabled);
  void BeginTx();
  void EndTx();

  USART_TypeDef& uart_;
  GPIO* const de_;
  uint32_t clock_ = 0U;
  TxState tx_state_ = TxState::IDLE;
  SerializedService service_{};
  ReadPort rx_port_;
  WritePort tx_port_;
};

}  // namespace LibXR
