#include "cdc_to_uart.hpp"

using namespace LibXR::USB;
using LibXR::AsyncRequest;
using LibXR::ErrorCode;
using LibXR::UART;

CDCToUart::CDCToUart(Endpoint::EPNumber data_in_ep_num,
                     Endpoint::EPNumber data_out_ep_num, Endpoint::EPNumber comm_ep_num,
                     LibXR::UART& uart, size_t rx_buffer_size, size_t tx_buffer_size,
                     size_t tx_queue_size)
    : CDCUart(data_in_ep_num, data_out_ep_num, comm_ep_num, rx_buffer_size,
              tx_buffer_size, tx_queue_size),
      rx_buffer_(new uint8_t[rx_buffer_size], rx_buffer_size),
      tx_buffer_(new uint8_t[tx_buffer_size], tx_buffer_size),
      uart_(uart)
{
  // UART 的写队列至少要装下一次 CDC 读出的量。
  // The UART write queue must hold at least one CDC read.
  ASSERT(uart_.Write->Capacity() >= rx_buffer_size);

  // 1. CDC 读完成：把读到的写进 UART。回调都是 Guarded，压平递归并保证跨上下文交接。
  // 1. CDC read done: write it to the UART. All callbacks are guarded to flatten
  //    recursion and preserve cross-context exit handoff.
  cb_read_cdc_ = Callback<ErrorCode>::CreateGuarded(
      [](bool in_isr, CDCToUart* self, ErrorCode)
      {
        const size_t size = LibXR::min(self->Read->Size(), self->rx_buffer_.size_);
        const AsyncRequest req = self->Read({self->rx_buffer_.addr_, size}, {}, in_isr);
        DEV_ASSERT_FROM_CALLBACK(req.Ok(), in_isr);
        const ErrorCode ans = self->uart_.Write({self->rx_buffer_.addr_, size},
                                                self->cb_uart_write_, in_isr);
        DEV_ASSERT_FROM_CALLBACK(ans == ErrorCode::OK, in_isr);
        UNUSED(req);
        UNUSED(ans);
      },
      this);

  // 2. UART 写完成：再读 CDC / 2. UART write done: read CDC again
  cb_uart_write_ = Callback<ErrorCode>::CreateGuarded(
      [](bool in_isr, CDCToUart* self, ErrorCode)
      {
        const AsyncRequest req = self->Read({nullptr, 0}, self->cb_read_cdc_, in_isr);
        DEV_ASSERT_FROM_CALLBACK(req.Ok(), in_isr);
        UNUSED(req);
      },
      this);

  // 3. UART 读完成：写进 CDC / 3. UART read done: write it to CDC
  cb_uart_read_ = Callback<ErrorCode>::CreateGuarded(
      [](bool in_isr, CDCToUart* self, ErrorCode)
      {
        const size_t size = LibXR::min(self->uart_.Read->Size(), self->tx_buffer_.size_);
        const AsyncRequest req =
            self->uart_.Read({self->tx_buffer_.addr_, size}, {}, in_isr);
        DEV_ASSERT_FROM_CALLBACK(req.Ok(), in_isr);
        const ErrorCode ans =
            self->Write({self->tx_buffer_.addr_, size}, self->cb_cdc_write_, in_isr);
        DEV_ASSERT_FROM_CALLBACK(ans == ErrorCode::OK, in_isr);
        UNUSED(req);
        UNUSED(ans);
      },
      this);

  // 4. CDC 写完成：再读 UART / 4. CDC write done: read the UART again
  cb_cdc_write_ = Callback<ErrorCode>::CreateGuarded(
      [](bool in_isr, CDCToUart* self, ErrorCode)
      {
        const AsyncRequest req =
            self->uart_.Read({nullptr, 0}, self->cb_uart_read_, in_isr);
        DEV_ASSERT_FROM_CALLBACK(req.Ok(), in_isr);
        UNUSED(req);
      },
      this);
}

ErrorCode CDCToUart::BindEndpoints(EndpointPool& pool, uint8_t first_interface,
                                   bool in_isr)
{
  const ErrorCode result = CDCUart::BindEndpoints(pool, first_interface, in_isr);
  if (result == ErrorCode::OK && !chains_started_)
  {
    chains_started_ = true;
    // 首次绑定（service_ 已就绪）后再挂两边的读，避免构造时触发 UART 回调早于设备服务赋值
    // Arm both chains once after the first bind so service_ is guaranteed ready
    (void)Read({nullptr, 0}, cb_read_cdc_, in_isr);
    (void)uart_.Read({nullptr, 0}, cb_uart_read_, in_isr);
  }
  return result;
}

void CDCToUart::ApplyLineCoding(bool in_isr, CDCLineCoding& coding,
                                UART::Configuration& config)
{
  UART::Configuration candidates[5];
  size_t count = 0;
  auto add = [&](const UART::Configuration& candidate)
  {
    for (size_t i = 0; i < count; ++i)
    {
      if (SameConfiguration(candidates[i], candidate))
      {
        return;
      }
    }
    candidates[count++] = candidate;
  };

  UART::Configuration relaxed = config;
  add(relaxed);
  relaxed.stop_bits = 1U;
  add(relaxed);
  relaxed.parity = UART::Parity::NO_PARITY;
  add(relaxed);
  relaxed.data_bits = 8U;
  add(relaxed);
  add(ToUartConfiguration(GetLineCoding()));

  for (size_t i = 0; i < count; ++i)
  {
    if (uart_.SetConfig(candidates[i], in_isr) == ErrorCode::OK)
    {
      config = candidates[i];
      coding = ToLineCoding(config);
      return;
    }
  }
  coding = GetLineCoding();
  config = ToUartConfiguration(coding);
}

bool CDCToUart::SameConfiguration(const UART::Configuration& a,
                                  const UART::Configuration& b)
{
  return a.baudrate == b.baudrate && a.parity == b.parity && a.data_bits == b.data_bits &&
         a.stop_bits == b.stop_bits;
}
