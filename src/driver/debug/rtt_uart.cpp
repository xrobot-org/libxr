// Portions of LibXR's RTT support are derived from SEGGER RTT.
// https://github.com/SEGGERMicro/RTT
//
// Copyright (c) 2026 SEGGER Microcontroller GmbH All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following condition is met:
//
// 1. Redistributions of source code must retain the above copyright notice, this
//    condition and the following disclaimer.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
// ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
// WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
// DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDERS AND CONTRIBUTORS BE LIABLE
// FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
// DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
// SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
// CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
// OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

#include "rtt_uart.hpp"

namespace LibXR::Debug
{

RttReadPort::RttReadPort(size_t buffer_size, RttUart& owner)
    : ReadPort(buffer_size), owner_(owner)
{
}

void RttReadPort::OnReadQueueSpaceAvailable(bool in_isr) { owner_.RequestRx(in_isr); }

RttUart::RttUart(uint32_t up_channel, uint32_t down_channel, size_t rx_buffer_size,
                 size_t tx_buffer_size, size_t tx_queue_size, TxFullPolicy tx_full_policy)
    : RttUart(up_channel, down_channel, rx_buffer_size, tx_buffer_size, tx_queue_size,
              tx_full_policy, IsrTxPolicy::IMMEDIATE)
{
}

RttUart::RttUart(uint32_t up_channel, uint32_t down_channel, size_t rx_buffer_size,
                 size_t tx_buffer_size, size_t tx_queue_size, TxFullPolicy tx_full_policy,
                 IsrTxPolicy isr_tx_policy)
    : LibXR::UART(&read_port_rtt_, &write_port_rtt_),
      up_channel_(up_channel),
      down_channel_(down_channel),
      tx_full_policy_(tx_full_policy),
      isr_tx_policy_(isr_tx_policy),
      read_port_rtt_(rx_buffer_size, *this),
      write_port_rtt_(tx_queue_size, tx_buffer_size)
{
  ASSERT(up_channel_ < SeggerRtt::MAX_NUM_UP_BUFFERS);
  ASSERT(down_channel_ < SeggerRtt::MAX_NUM_DOWN_BUFFERS);
  ASSERT(tx_buffer_size == 0u || tx_queue_size > 0u);

  SeggerRtt::Init();

  if (tx_buffer_size != 0u && tx_queue_size != 0u)
  {
    write_port_rtt_ = WriteFun;  // NOLINT
  }
}

ErrorCode RttUart::SetConfig([[maybe_unused]] UART::Configuration config,
                             [[maybe_unused]] bool in_isr)
{
  return ErrorCode::NOT_SUPPORT;
}

void RttUart::Poll(bool in_isr)
{
  if ((tx_full_policy_ == TxFullPolicy::BACKPRESSURE ||
       isr_tx_policy_ == IsrTxPolicy::DEFER_TO_POLL) &&
      write_port_rtt_.Size() != 0u) [[unlikely]]
  {
    RequestTx(in_isr);
  }
  RequestRx(in_isr);
}

void RttUart::PollTask(RttUart* self)
{
  if (self != nullptr)
  {
    self->Poll(false);
  }
}

size_t RttUart::GetTxDroppedBytes() const noexcept
{
  return tx_dropped_bytes_.load(std::memory_order_relaxed);
}

size_t RttUart::GetTxDroppedRequests() const noexcept
{
  return tx_dropped_requests_.load(std::memory_order_relaxed);
}

void RttUart::WriteFun(WritePort& port, bool in_isr)
{
  auto* rtt = LibXR::ContainerOf(&port, &RttUart::write_port_rtt_);
  rtt->RequestTx(in_isr);
}

void RttUart::RequestTx(bool in_isr)
{
  if (in_isr && isr_tx_policy_ == IsrTxPolicy::DEFER_TO_POLL)
  {
    return;
  }
  tx_service_.Invoke(1u, in_isr,
                     [this](uint32_t, bool owner_in_isr) { ServiceTx(owner_in_isr); });
}

void RttUart::RequestRx(bool in_isr)
{
  // A dequeue can already be refilling RX. Only the service owner may inspect
  // the down descriptor, including its host offset and cache lines.
  if (!read_port_rtt_.Readable())
  {
    return;
  }
  rx_service_.Invoke(1u, in_isr,
                     [this](uint32_t, bool owner_in_isr) { ServiceRx(owner_in_isr); });
}

void RttUart::ServiceTx(bool in_isr)
{
  if (!write_port_rtt_.Writable())
  {
    return;
  }

  while (true)
  {
    auto queue = write_port_rtt_.GetWriteQueue(in_isr);
    const size_t available = queue.AvailableSize();
    if (available == 0u)
    {
      return;
    }

    if (tx_full_policy_ == TxFullPolicy::DROP_ON_FULL)
    {
      // Whole-message skip prevents truncated logs and settles oversized or unconsumed
      // requests immediately so WritePort never stalls when no debug probe is attached.
      (void)queue.PopWithWriter(
          available,
          [this](const uint8_t* first, size_t first_size, const uint8_t* second,
                 size_t second_size) -> size_t
          {
            const size_t total = first_size + second_size;
            const size_t written =
                (second_size == 0u)
                    ? SeggerRtt::WriteSkipNoLock(up_channel_, first, first_size)
                    : SeggerRtt::WriteUpSpans(up_channel_, first, first_size, second,
                                              second_size,
                                              SeggerRtt::Mode::NO_BLOCK_SKIP);
            if (written < total) [[unlikely]]
            {
              tx_dropped_bytes_.fetch_add(static_cast<uint32_t>(total - written),
                                          std::memory_order_relaxed);
              tx_dropped_requests_.fetch_add(1u, std::memory_order_relaxed);
            }
            return total;
          });
      continue;
    }

    // Backpressure mode transfers as much prefix as fits and stops on partial or zero
    // progress so remaining bytes stay queued until a later Poll() sees rd_off advance.
    const size_t written = queue.PopWithWriter(
        available,
        [this](const uint8_t* first, size_t first_size, const uint8_t* second,
               size_t second_size) -> size_t
        {
          return (second_size == 0u)
                     ? SeggerRtt::WriteTrimNoLock(up_channel_, first, first_size)
                     : SeggerRtt::WriteUpSpans(up_channel_, first, first_size, second,
                                               second_size,
                                               SeggerRtt::Mode::NO_BLOCK_TRIM);
        });
    if (written < available)
    {
      return;
    }
  }
}

void RttUart::ServiceRx(bool in_isr)
{
  if (!SeggerRtt::HasData(down_channel_))
  {
    return;
  }

  auto queue = read_port_rtt_.GetReadQueue(in_isr);
  (void)queue.PushWithWriter(queue.Capacity(),
                             [this](uint8_t* first, size_t first_size, uint8_t* second,
                                    size_t second_size) -> size_t
                             {
                               return SeggerRtt::ReadDownToSpans(
                                   down_channel_, first, first_size, second, second_size);
                             });
  queue.Publish();
}

}  // namespace LibXR::Debug
