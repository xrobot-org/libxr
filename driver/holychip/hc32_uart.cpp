#include "hc32_uart.hpp"

#include "hc32f4xx_usart.h"
#include "timebase.hpp"

namespace
{
constexpr uint32_t INSTANCE_COUNT = 5U;
constexpr uint32_t CR0_TXEN = 1U << 0U;
constexpr uint32_t CR0_RXEN = 1U << 1U;
// 用户手册 Ver1.0.16 的奇偶校验位域 / Parity fields from user manual Ver1.0.16.
constexpr uint32_t CR0_PARITY_ODD = 1U << 2U;
constexpr uint32_t CR0_PARITY_EN = 1U << 3U;
constexpr uint32_t CR0_STOP_2 = 2U << 4U;
constexpr uint32_t CR0_CHLEN_9 = 1U << 6U;
constexpr uint32_t RX_ERRORS =
    USART_FLAG_ORE | USART_FLAG_NE | USART_FLAG_PE | USART_FLAG_FE | USART_FLAG_RXBRK;
constexpr uint32_t DE_SETUP_US = 5U;
constexpr uint32_t TX_EVENT = 1U;

struct UartBinding
{
  USART_TypeDef* uart;
  IRQn_Type irqn;
  uint32_t clock_enable;
};

const UartBinding UART_BINDINGS[INSTANCE_COUNT] = {
    {USART1, USART1_IRQn, RCC_APB2Periph_USART1},
    {USART2, USART2_IRQn, RCC_APB1Periph_USART2},
    {USART3, USART3_IRQn, RCC_APB1Periph_USART3},
    {UART4, UART4_IRQn, RCC_APB1Periph_UART4},
    {UART5, UART5_IRQn, RCC_APB1Periph_UART5},
};

LibXR::HC32UART* instances[INSTANCE_COUNT] = {};

uint32_t FindIndex(USART_TypeDef* uart)
{
  for (uint32_t i = 0U; i < INSTANCE_COUNT; ++i)
  {
    if (UART_BINDINGS[i].uart == uart)
    {
      return i;
    }
  }
  return INSTANCE_COUNT;
}

void ClearFlags(USART_TypeDef& uart, uint32_t flags) { uart.ICR = ~flags; }
}  // namespace

namespace LibXR
{

HC32UART::HC32UART(USART_TypeDef& uart, uint32_t tx_queue_size, uint32_t tx_buffer_size,
                   uint32_t rx_queue_capacity, UART::Configuration config, GPIO* de,
                   uint32_t irq_priority)
    : UART(&rx_port_, &tx_port_),
      uart_(uart),
      de_(de),
      rx_port_(rx_queue_capacity),
      tx_port_(tx_queue_size, tx_buffer_size)
{
  const uint32_t index = FindIndex(&uart);
  REQUIRE(index < INSTANCE_COUNT && instances[index] == nullptr);
  REQUIRE(tx_queue_size > 0U && tx_buffer_size > 0U && rx_queue_capacity > 0U);

  const UartBinding& binding = UART_BINDINGS[index];
  const RCC_ClocksTypeDef clocks = HC32GetClocks();
  if (index == 0U)
  {
    RCC_APB2PeriphClockCmd(binding.clock_enable, ENABLE);
    clock_ = clocks.PCLK2_Frequency;
  }
  else
  {
    RCC_APB1PeriphClockCmd(binding.clock_enable, ENABLE);
    clock_ = clocks.PCLK1_Frequency;
  }

  if (de_ != nullptr)
  {
    de_->Write(false);
  }

  uint32_t cr0 = 0U;
  uint32_t divider = 0U;
  REQUIRE(EncodeConfig(config, cr0, divider) == ErrorCode::OK);
  ApplyConfig(cr0, divider);

  tx_port_ = WriteFun;
  instances[index] = this;
  HC32EnableIrq(binding.irqn, irq_priority);
}

ErrorCode HC32UART::EncodeConfig(UART::Configuration config, uint32_t& cr0,
                                 uint32_t& divider) const
{
  if (config.baudrate == 0U)
  {
    return ErrorCode::ARG_ERR;
  }
  if (config.data_bits != 8U)
  {
    return ErrorCode::NOT_SUPPORT;
  }

  cr0 = 0U;
  switch (config.parity)
  {
    case Parity::NO_PARITY:
      break;
    case Parity::EVEN:
      cr0 |= CR0_CHLEN_9 | CR0_PARITY_EN;
      break;
    case Parity::ODD:
      cr0 |= CR0_CHLEN_9 | CR0_PARITY_EN | CR0_PARITY_ODD;
      break;
    default:
      return ErrorCode::ARG_ERR;
  }

  if (config.stop_bits == 2U)
  {
    cr0 |= CR0_STOP_2;
  }
  else if (config.stop_bits != 1U)
  {
    return ErrorCode::NOT_SUPPORT;
  }

  // 16 倍采样：Baud = PCLK / (16 * BRRI + BRRF)。
  // 16x oversampling: Baud = PCLK / (16 * BRRI + BRRF).
  divider = static_cast<uint32_t>((static_cast<uint64_t>(clock_) + config.baudrate / 2U) /
                                  config.baudrate);
  if (divider < 16U || divider > 0xFFFFFU)
  {
    return ErrorCode::OUT_OF_RANGE;
  }
  return ErrorCode::OK;
}

void HC32UART::ApplyConfig(uint32_t cr0, uint32_t divider)
{
  uart_.IER = 0U;
  uart_.CR0 = cr0;
  uart_.BRRI = divider >> 4U;
  uart_.BRRF = divider & 0xFU;
  uart_.RCNTCFG = 1U;
  uart_.RCNT = 0U;
  ClearFlags(uart_, RX_ERRORS | USART_FLAG_RC | USART_FLAG_RXIDLE | USART_FLAG_RCONTE);
  uart_.CR0 = cr0 | CR0_TXEN | CR0_RXEN;
  uart_.IER = USART_IT_RC;
}

ErrorCode HC32UART::SetConfig(UART::Configuration config, bool in_isr)
{
  (void)in_isr;
  uint32_t cr0 = 0U;
  uint32_t divider = 0U;
  const ErrorCode ec = EncodeConfig(config, cr0, divider);
  if (ec != ErrorCode::OK)
  {
    return ec;
  }

  HC32PrimaskGuard guard;
  if (tx_state_ != TxState::IDLE)
  {
    return ErrorCode::BUSY;
  }
  ApplyConfig(cr0, divider);
  return ErrorCode::OK;
}

void HC32UART::WriteFun(WritePort& port, bool in_isr)
{
  HC32UART* self = ContainerOf(&port, &HC32UART::tx_port_);
  self->ServiceTx(in_isr);
}

void HC32UART::OnInterrupt(uint32_t index)
{
  HC32UART* self = instances[index];
  if (self != nullptr)
  {
    self->HandleInterrupt();
  }
}

void HC32UART::HandleInterrupt()
{
  const uint32_t status = uart_.ISR;
  if ((status & USART_FLAG_RC) != 0U)
  {
    Receive();
  }

  const uint32_t tx_pending = status & uart_.IER & (USART_IT_TXEN | USART_IT_TC);
  if (tx_pending != 0U)
  {
    // 先关闭发送中断，由服务根据队列状态重新开启。
    // Mask TX interrupts first; the service re-enables them from the queue state.
    SetTxInterrupts(0U);
    ServiceTx(true);
  }
}

void HC32UART::Receive()
{
  const uint32_t status = uart_.ISR;
  const uint8_t byte = static_cast<uint8_t>(uart_.RDR0);
  ClearFlags(uart_, USART_FLAG_RC | USART_FLAG_RCONTE | RX_ERRORS);
  uart_.RCNT = 0U;
  if ((status & (USART_FLAG_PE | USART_FLAG_FE)) != 0U)
  {
    return;
  }

  auto queue = rx_port_.GetReadQueue(true);
  (void)queue.PushBatch(&byte, 1U);
  queue.Publish();
}

void HC32UART::ServiceTx(bool in_isr)
{
  service_.Invoke(TX_EVENT, in_isr,
                  [this](uint32_t, bool owner_in_isr) { AdvanceTx(owner_in_isr); });
}

void HC32UART::AdvanceTx(bool in_isr)
{
  if ((uart_.ISR & USART_FLAG_TXEN) == 0U)
  {
    SetTxInterrupts(USART_IT_TXEN);
    return;
  }
  if (SendNextByte(in_isr))
  {
    SetTxInterrupts(USART_IT_TXEN);
    return;
  }
  if (tx_state_ == TxState::IDLE)
  {
    SetTxInterrupts(0U);
    return;
  }
  tx_state_ = TxState::DRAINING;
  // TC 在写 TDR 前清除；发送结束后再清除 TC 会使 TXBUSY 重新置位。
  // TC is cleared before each TDR write; clearing it after completion sets TXBUSY again.
  if ((uart_.ISR & USART_FLAG_TC) != 0U)
  {
    EndTx();
    return;
  }
  SetTxInterrupts(USART_IT_TC);
}

void HC32UART::SetTxInterrupts(uint32_t enabled)
{
  HC32PrimaskGuard guard;
  uart_.IER = (uart_.IER & ~(USART_IT_TXEN | USART_IT_TC)) | enabled;
}

bool HC32UART::SendNextByte(bool in_isr)
{
  auto queue = tx_port_.GetWriteQueue(in_isr);
  if (queue.Empty())
  {
    return false;
  }
  if (tx_state_ == TxState::IDLE)
  {
    BeginTx();
  }
  tx_state_ = TxState::SENDING;
  queue.PopWithWriter(1U,
                      [this](const uint8_t* first, size_t, const uint8_t*, size_t)
                      {
                        ClearFlags(uart_, USART_FLAG_TC);
                        uart_.TDR = first[0];
                        return size_t{1U};
                      });
  return true;
}

void HC32UART::BeginTx()
{
  if (de_ != nullptr)
  {
    de_->Write(true);
    Timebase::DelayMicroseconds(DE_SETUP_US);
  }
}

void HC32UART::EndTx()
{
  SetTxInterrupts(0U);
  if (de_ != nullptr)
  {
    de_->Write(false);
  }
  tx_state_ = TxState::IDLE;
}

}  // namespace LibXR

extern "C" void USART1_IRQHandler(void) { LibXR::HC32UART::OnInterrupt(0U); }
extern "C" void USART2_IRQHandler(void) { LibXR::HC32UART::OnInterrupt(1U); }
extern "C" void USART3_IRQHandler(void) { LibXR::HC32UART::OnInterrupt(2U); }
extern "C" void UART4_IRQHandler(void) { LibXR::HC32UART::OnInterrupt(3U); }
extern "C" void UART5_IRQHandler(void) { LibXR::HC32UART::OnInterrupt(4U); }
