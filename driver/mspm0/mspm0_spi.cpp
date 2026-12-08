#include "mspm0_spi.hpp"

#include <cstring>

#include "libxr_mem.hpp"
#include "mspm0_dma_shared.hpp"
#include "timebase.hpp"

using namespace LibXR;

namespace
{
constexpr uint32_t MSPM0_SPI_DMA_INTERRUPT_MASK =
    DL_SPI_INTERRUPT_DMA_DONE_RX | DL_SPI_INTERRUPT_DMA_DONE_TX |
    DL_SPI_INTERRUPT_TX_UNDERFLOW | DL_SPI_INTERRUPT_PARITY_ERROR |
    DL_SPI_INTERRUPT_RX_OVERFLOW | DL_SPI_INTERRUPT_RX_TIMEOUT;
}  // namespace

MSPM0SPI* MSPM0SPI::instance_map_[MAX_SPI_INSTANCES] = {nullptr};

MSPM0SPI::MSPM0SPI(Resources res, RawData dma_rx_buffer, RawData dma_tx_buffer,
                   uint32_t dma_enable_min_size, SPI::Configuration config,
                   uint32_t irq_priority)
    : SPI(dma_rx_buffer, dma_tx_buffer),
      res_(res),
      dma_enable_min_size_(dma_enable_min_size)
{
  REQUIRE(irq_priority >= 1U && irq_priority < (1U << __NVIC_PRIO_BITS));
  ASSERT(res_.instance != nullptr);
  ASSERT(res_.clock_freq > 0);
  ASSERT(res_.index < MAX_SPI_INSTANCES);
  ASSERT(instance_map_[res_.index] == nullptr);
  ASSERT(dma_rx_buffer.addr_ != nullptr);
  ASSERT(dma_tx_buffer.addr_ != nullptr);
  ASSERT(dma_rx_buffer.size_ > 0);
  ASSERT(dma_tx_buffer.size_ > 0);

  MSPM0DmaShared::ClaimChannel(res_.dma_rx_channel);
  MSPM0DmaShared::ClaimChannel(res_.dma_tx_channel);

  instance_map_[res_.index] = this;

  // 中断源和优先级由驱动设置，不依赖 SysConfig 的中断配置；优先级低于 SysTick 时基。
  // The driver sets the interrupt sources and priority instead of relying on the
  // SysConfig interrupt settings; the priority stays below the SysTick timebase.
  DL_SPI_disableInterrupt(res_.instance, 0xFFFFFFFFU);
  DL_SPI_clearInterruptStatus(res_.instance, 0xFFFFFFFFU);
  DL_SPI_enableInterrupt(res_.instance,
                         DL_SPI_INTERRUPT_DMA_DONE_RX | DL_SPI_INTERRUPT_DMA_DONE_TX);
  NVIC_SetPriority(res_.irqn, irq_priority);
  NVIC_ClearPendingIRQ(res_.irqn);
  NVIC_EnableIRQ(res_.irqn);

  const ErrorCode SET_CFG_ANS = SetConfig(config);
  ASSERT(SET_CFG_ANS == ErrorCode::OK);
}

ErrorCode MSPM0SPI::SetConfig(SPI::Configuration config)
{
  if (DmaBusy())
  {
    return ErrorCode::BUSY;
  }
  if (auto ec = ValidateConfig(config); ec != ErrorCode::OK)
  {
    return ec;
  }

  DL_SPI_FRAME_FORMAT frame_format = DL_SPI_FRAME_FORMAT_MOTO4_POL0_PHA0;
  if (config.clock_polarity == ClockPolarity::LOW)
  {
    frame_format = (config.clock_phase == ClockPhase::EDGE_1)
                       ? DL_SPI_FRAME_FORMAT_MOTO4_POL0_PHA0
                       : DL_SPI_FRAME_FORMAT_MOTO4_POL0_PHA1;
  }
  else
  {
    frame_format = (config.clock_phase == ClockPhase::EDGE_1)
                       ? DL_SPI_FRAME_FORMAT_MOTO4_POL1_PHA0
                       : DL_SPI_FRAME_FORMAT_MOTO4_POL1_PHA1;
  }

  const uint32_t DIV = SPI::PrescalerToDiv(config.prescaler);
  if (DIV < 2 || DIV > 512 || (DIV & 0x1) != 0)
  {
    return ErrorCode::NOT_SUPPORT;
  }

  const uint32_t SCR = (DIV >> 1) - 1;

  DL_SPI_disable(res_.instance);
  DL_SPI_setFrameFormat(res_.instance, frame_format);
  DL_SPI_setBitRateSerialClockDivider(res_.instance, SCR);
  DL_SPI_enable(res_.instance);

  GetConfig() = config;
  return ErrorCode::OK;
}

uint32_t MSPM0SPI::GetMaxBusSpeed() const { return res_.clock_freq; }

SPI::Prescaler MSPM0SPI::GetMaxPrescaler() const { return SPI::Prescaler::DIV_512; }

ErrorCode MSPM0SPI::PollingTransfer(uint8_t* rx, const uint8_t* tx, uint32_t len)
{
  constexpr uint32_t POLLING_TIMEOUT_US = 20000U;
  constexpr uint32_t POLLING_FALLBACK_SPIN_BUDGET = 1000000U;

  if (len == 0)
  {
    return ErrorCode::OK;
  }

  const uint64_t START_US = static_cast<uint64_t>(Timebase::GetMicroseconds());

  uint32_t spin_budget = POLLING_FALLBACK_SPIN_BUDGET;
  auto polling_timed_out = [&]() -> bool
  {
    const uint64_t NOW_US = static_cast<uint64_t>(Timebase::GetMicroseconds());
    if ((NOW_US - START_US) >= POLLING_TIMEOUT_US)
    {
      return true;
    }
    if (spin_budget > 0U)
    {
      --spin_budget;
    }
    return false;
  };

  for (uint32_t i = 0; i < len; ++i)
  {
    while (DL_SPI_isTXFIFOFull(res_.instance))
    {
      if (polling_timed_out())
      {
        return ErrorCode::TIMEOUT;
      }
    }
    const uint8_t TX_BYTE = (tx == nullptr) ? 0 : tx[i];
    DL_SPI_transmitData8(res_.instance, TX_BYTE);

    uint8_t rx_byte = 0;
    while (!DL_SPI_receiveDataCheck8(res_.instance, &rx_byte))
    {
      if (polling_timed_out())
      {
        return ErrorCode::TIMEOUT;
      }
    }

    if (rx != nullptr)
    {
      rx[i] = rx_byte;
    }
  }

  while (DL_SPI_isBusy(res_.instance))
  {
    if (polling_timed_out())
    {
      return ErrorCode::TIMEOUT;
    }
  }

  return ErrorCode::OK;
}

bool MSPM0SPI::DmaBusy() const
{
  if (busy_)
  {
    return true;
  }

  return DL_DMA_isChannelEnabled(DMA, res_.dma_rx_channel) ||
         DL_DMA_isChannelEnabled(DMA, res_.dma_tx_channel);
}

void MSPM0SPI::StartDmaDuplex(uint32_t count)
{
  masked_interrupts_for_tx_only_ = 0;

  RawData rx = GetRxBuffer(transfer_second_);
  RawData tx = GetTxBuffer(transfer_second_);

  DL_DMA_setSrcAddr(DMA, res_.dma_rx_channel,
                    reinterpret_cast<uint32_t>(&res_.instance->RXDATA));
  DL_DMA_setDestAddr(DMA, res_.dma_rx_channel, reinterpret_cast<uint32_t>(rx.addr_));
  DL_DMA_setTransferSize(DMA, res_.dma_rx_channel, count);

  DL_DMA_setSrcAddr(DMA, res_.dma_tx_channel, reinterpret_cast<uint32_t>(tx.addr_));
  DL_DMA_setDestAddr(DMA, res_.dma_tx_channel,
                     reinterpret_cast<uint32_t>(&res_.instance->TXDATA));
  DL_DMA_setTransferSize(DMA, res_.dma_tx_channel, count);

  DL_DMA_enableChannel(DMA, res_.dma_rx_channel);
  DL_DMA_enableChannel(DMA, res_.dma_tx_channel);
}

void MSPM0SPI::StartDmaRxOnly(uint32_t offset, uint32_t count)
{
  RawData rx = GetRxBuffer(transfer_second_);

  DEV_ASSERT(offset < rx.size_);
  DEV_ASSERT(count > 0U);
  DEV_ASSERT(count <= RX_ONLY_REPEAT_TX_MAX_FRAMES);
  DEV_ASSERT((offset + count) <= rx.size_);

  masked_interrupts_for_tx_only_ = 0;

  auto* rx_bytes = static_cast<uint8_t*>(rx.addr_);

  DL_DMA_disableChannel(DMA, res_.dma_tx_channel);
  DL_DMA_disableChannel(DMA, res_.dma_rx_channel);
  DL_DMA_setSrcAddr(DMA, res_.dma_rx_channel,
                    reinterpret_cast<uint32_t>(&res_.instance->RXDATA));
  DL_DMA_setDestAddr(DMA, res_.dma_rx_channel,
                     reinterpret_cast<uint32_t>(rx_bytes + offset));
  DL_DMA_setTransferSize(DMA, res_.dma_rx_channel, count);
  DL_DMA_enableChannel(DMA, res_.dma_rx_channel);

  // RX-only DMA 仍需要主机时钟，使用硬件重复 dummy TX 提供时钟 / RX-only DMA
  // still needs controller clocks; use repeated dummy TX in hardware so read-only
  // transfers can avoid occupying the TX DMA channel.
  DL_SPI_setRepeatTransmit(res_.instance, static_cast<uint8_t>(count - 1U));
  DL_SPI_transmitData8(res_.instance, 0U);
}

void MSPM0SPI::StopDma()
{
  DL_DMA_disableChannel(DMA, res_.dma_tx_channel);
  DL_DMA_disableChannel(DMA, res_.dma_rx_channel);

  if (dma_mode_ == DmaMode::RX_ONLY)
  {
    DL_SPI_setRepeatTransmit(res_.instance, 0U);
  }

  rx_only_offset_ = 0U;
  rx_only_remaining_ = 0U;

  if (masked_interrupts_for_tx_only_ != 0U)
  {
    DL_SPI_enableInterrupt(res_.instance, masked_interrupts_for_tx_only_);
    masked_interrupts_for_tx_only_ = 0U;
  }
}

ErrorCode MSPM0SPI::ReadAndWrite(RawData read_data, ConstRawData write_data,
                                 Callback callback, bool in_isr)
{
  const size_t need = max(read_data.size_, write_data.size_);
  const bool read_only = write_data.size_ == 0U && read_data.size_ != 0U;
  if (DmaBusy())
  {
    return ErrorCode::BUSY;
  }
  if ((read_data.size_ && !read_data.addr_) || (write_data.size_ && !write_data.addr_))
  {
    return ErrorCode::ARG_ERR;
  }
  if (!need)
  {
    callback.Run(in_isr, ErrorCode::OK);
    return ErrorCode::OK;
  }
  auto rx = GetRxBuffer();
  auto tx = GetTxBuffer();
  if (need > UINT16_MAX || rx.size_ < need || (!read_only && tx.size_ < need))
  {
    return ErrorCode::SIZE_ERR;
  }

  transfer_second_ = false;
  auto* tx_bytes = read_only ? nullptr : static_cast<uint8_t*>(tx.addr_);
  if (!read_only)
  {
    if (write_data.size_ && tx.addr_ != write_data.addr_)
    {
      Memory::FastCopy(tx_bytes, write_data.addr_, write_data.size_);
    }
    if (write_data.size_ < need)
    {
      Memory::FastSet(tx_bytes + write_data.size_, 0, need - write_data.size_);
    }
  }
  completion_ = callback;
  read_buff_ = read_data;
  busy_ = true;
  if (need > dma_enable_min_size_)
  {
    DL_SPI_clearInterruptStatus(res_.instance, MSPM0_SPI_DMA_INTERRUPT_MASK);
    NVIC_ClearPendingIRQ(res_.irqn);

    if (read_only)
    {
      dma_mode_ = DmaMode::RX_ONLY;
      const uint32_t first =
          min(static_cast<uint32_t>(need), RX_ONLY_REPEAT_TX_MAX_FRAMES);
      rx_only_offset_ = first;
      rx_only_remaining_ = need - first;
      StartDmaRxOnly(0U, first);
    }
    else
    {
      dma_mode_ = DmaMode::DUPLEX;
      StartDmaDuplex(need);
    }
    return ErrorCode::OK;
  }
  const auto result = PollingTransfer(static_cast<uint8_t*>(rx.addr_), tx_bytes, need);
  FinishTransfer(in_isr, result);
  return ErrorCode::OK;
}

ErrorCode MSPM0SPI::Transfer(bool second, size_t size, Callback callback, bool in_isr)
{
  if (DmaBusy())
  {
    return ErrorCode::BUSY;
  }
  auto rx = GetRxBuffer(second);
  auto tx = GetTxBuffer(second);
  if (size > UINT16_MAX || size > rx.size_ || size > tx.size_)
  {
    return ErrorCode::SIZE_ERR;
  }
  if (!size)
  {
    callback.Run(in_isr, ErrorCode::OK);
    return ErrorCode::OK;
  }
  transfer_second_ = second;
  completion_ = callback;
  read_buff_ = {};
  dma_mode_ = DmaMode::DUPLEX;
  busy_ = true;
  if (size > dma_enable_min_size_)
  {
    DL_SPI_clearInterruptStatus(res_.instance, MSPM0_SPI_DMA_INTERRUPT_MASK);
    NVIC_ClearPendingIRQ(res_.irqn);
    StartDmaDuplex(size);
    return ErrorCode::OK;
  }
  const auto result = PollingTransfer(static_cast<uint8_t*>(rx.addr_),
                                      static_cast<const uint8_t*>(tx.addr_), size);
  FinishTransfer(in_isr, result);
  return ErrorCode::OK;
}

void MSPM0SPI::FinishTransfer(bool in_isr, ErrorCode result)
{
  if (!busy_)
  {
    return;
  }
  StopDma();
  const auto start = Timebase::GetMicroseconds();
  while (result == ErrorCode::OK && DL_SPI_isBusy(res_.instance))
  {
    if ((Timebase::GetMicroseconds() - start).ToMicrosecond() >= 20000U)
    {
      result = ErrorCode::FAILED;
    }
  }
  if (result != ErrorCode::OK)
  {
    DL_SPI_disable(res_.instance);
    DL_SPI_enable(res_.instance);
  }
  DL_SPI_clearInterruptStatus(res_.instance, MSPM0_SPI_DMA_INTERRUPT_MASK);
  NVIC_ClearPendingIRQ(res_.irqn);
  const auto rx = GetRxBuffer(transfer_second_);
  if (result == ErrorCode::OK && read_buff_.size_ && read_buff_.addr_ != rx.addr_)
  {
    Memory::FastCopy(read_buff_.addr_, rx.addr_, read_buff_.size_);
  }
  auto callback = completion_;
  completion_ = {};
  read_buff_ = {};
  dma_mode_ = DmaMode::DUPLEX;
  busy_ = false;
  callback.Run(in_isr, result);
}

void MSPM0SPI::OnInterrupt(uint8_t index)
{
  if (index >= MAX_SPI_INSTANCES)
  {
    return;
  }

  MSPM0SPI* spi = instance_map_[index];
  if (spi == nullptr)
  {
    return;
  }

  spi->HandleInterrupt();
}

void MSPM0SPI::HandleInterrupt()
{
  if (!busy_)
  {
    DL_SPI_clearInterruptStatus(res_.instance, MSPM0_SPI_DMA_INTERRUPT_MASK);
    return;
  }

  switch (DL_SPI_getPendingInterrupt(res_.instance))
  {
    case DL_SPI_IIDX_DMA_DONE_RX:
      if (dma_mode_ == DmaMode::RX_ONLY && rx_only_remaining_ > 0U)
      {
        const uint32_t count = min(rx_only_remaining_, RX_ONLY_REPEAT_TX_MAX_FRAMES);
        const uint32_t offset = rx_only_offset_;
        rx_only_offset_ += count;
        rx_only_remaining_ -= count;
        StartDmaRxOnly(offset, count);
      }
      else
      {
        FinishTransfer(true, ErrorCode::OK);
      }
      break;

    case DL_SPI_IIDX_DMA_DONE_TX:
      // RX DMA owns full-duplex completion; TX FIFO acceptance is not wire completion.
      break;

    case DL_SPI_IIDX_TX_UNDERFLOW:
    case DL_SPI_IIDX_PARITY_ERROR:
    case DL_SPI_IIDX_RX_OVERFLOW:
      FinishTransfer(true, ErrorCode::FAILED);
      break;

    case DL_SPI_IIDX_RX_TIMEOUT:
      FinishTransfer(true, ErrorCode::TIMEOUT);
      break;

    default:
      break;
  }
}

#if defined(SPI0_BASE)
extern "C" void SPI0_IRQHandler(void)  // NOLINT
{
  LibXR::MSPM0SPI::OnInterrupt(0);
}
#endif

#if defined(SPI1_BASE)
extern "C" void SPI1_IRQHandler(void)  // NOLINT
{
  LibXR::MSPM0SPI::OnInterrupt(1);
}
#endif

#if defined(SPI2_BASE)
extern "C" void SPI2_IRQHandler(void)  // NOLINT
{
  LibXR::MSPM0SPI::OnInterrupt(2);
}
#endif
