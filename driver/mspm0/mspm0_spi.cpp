#include "mspm0_spi.hpp"

#include <atomic>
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

constexpr uint32_t MSPM0_SPI_ERROR_INTERRUPT_MASK =
    DL_SPI_INTERRUPT_TX_UNDERFLOW | DL_SPI_INTERRUPT_PARITY_ERROR |
    DL_SPI_INTERRUPT_RX_OVERFLOW | DL_SPI_INTERRUPT_RX_TIMEOUT;

constexpr uint32_t MSPM0_SPI_IT_ALL_MASK = DL_SPI_INTERRUPT_TX | DL_SPI_INTERRUPT_RX |
                                           DL_SPI_INTERRUPT_IDLE |
                                           MSPM0_SPI_ERROR_INTERRUPT_MASK;

class PrimaskGuard
{
 public:
  PrimaskGuard() : primask_(__get_PRIMASK())
  {
    __disable_irq();
    std::atomic_signal_fence(std::memory_order_acq_rel);
  }

  ~PrimaskGuard()
  {
    std::atomic_signal_fence(std::memory_order_acq_rel);
    __set_PRIMASK(primask_);
  }

  PrimaskGuard(const PrimaskGuard&) = delete;
  PrimaskGuard& operator=(const PrimaskGuard&) = delete;

 private:
  uint32_t primask_;
};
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

  const bool rx_valid = (res_.dma_rx_channel != INVALID_DMA_CHANNEL);
  const bool tx_valid = (res_.dma_tx_channel != INVALID_DMA_CHANNEL);
  REQUIRE(rx_valid == tx_valid);
  dma_enabled_ = rx_valid && tx_valid;

  if (dma_enabled_)
  {
    REQUIRE(res_.dma_rx_channel != res_.dma_tx_channel);
    REQUIRE(dma_rx_buffer.addr_ != nullptr);
    REQUIRE(dma_tx_buffer.addr_ != nullptr);
    REQUIRE(dma_rx_buffer.size_ > 0);
    REQUIRE(dma_tx_buffer.size_ > 0);
    MSPM0DmaShared::ClaimChannel(res_.dma_rx_channel);
    MSPM0DmaShared::ClaimChannel(res_.dma_tx_channel);
  }

  instance_map_[res_.index] = this;

  // 中断源和优先级由驱动设置，不依赖 SysConfig 的中断配置；优先级低于 SysTick 时基。
  // The driver sets the interrupt sources and priority instead of relying on the
  // SysConfig interrupt settings; the priority stays below the SysTick timebase.
  DL_SPI_disableInterrupt(res_.instance, 0xFFFFFFFFU);
  DL_SPI_clearInterruptStatus(res_.instance, 0xFFFFFFFFU);
  NVIC_SetPriority(res_.irqn, irq_priority);
  NVIC_ClearPendingIRQ(res_.irqn);
  NVIC_EnableIRQ(res_.irqn);

  const ErrorCode SET_CFG_ANS = SetConfig(config);
  ASSERT(SET_CFG_ANS == ErrorCode::OK);
}

ErrorCode MSPM0SPI::SetConfig(SPI::Configuration config)
{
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

  {
    PrimaskGuard guard;
    if (Busy())
    {
      return ErrorCode::BUSY;
    }

    DL_SPI_disable(res_.instance);
    DL_SPI_setFrameFormat(res_.instance, frame_format);
    DL_SPI_setBitRateSerialClockDivider(res_.instance, SCR);
    DL_SPI_setFIFOThreshold(res_.instance, DL_SPI_RX_FIFO_LEVEL_ONE_FRAME,
                            DL_SPI_TX_FIFO_LEVEL_ONE_FRAME);
    DL_SPI_enable(res_.instance);

    GetConfig() = config;
  }
  return ErrorCode::OK;
}

uint32_t MSPM0SPI::GetMaxBusSpeed() const { return res_.clock_freq; }

SPI::Prescaler MSPM0SPI::GetMinPrescaler() const { return SPI::Prescaler::DIV_2; }

SPI::Prescaler MSPM0SPI::GetMaxPrescaler() const { return SPI::Prescaler::DIV_512; }

ErrorCode MSPM0SPI::PollingTransfer(uint8_t* rx, uint32_t rx_len, const uint8_t* tx,
                                    uint32_t tx_len, uint32_t len, bool in_isr)
{
  const uint32_t POLLING_TIMEOUT_US = in_isr ? 100U : 20000U;

  if (len == 0)
  {
    return ErrorCode::OK;
  }

  constexpr uint32_t MAX_FIFO_DRAIN = 16U;
  for (uint32_t i = 0U; i < MAX_FIFO_DRAIN && !DL_SPI_isRXFIFOEmpty(res_.instance); ++i)
  {
    (void)DL_SPI_receiveData8(res_.instance);
  }

  const auto BEGIN = Timebase::GetMicroseconds();
  uint32_t fallback_spins = 0U;
  const uint32_t MAX_FALLBACK_SPINS = in_isr ? 20000U : 2000000U;

  auto polling_timed_out = [&]() -> bool
  {
    if ((Timebase::GetMicroseconds() - BEGIN).ToMicrosecond() >= POLLING_TIMEOUT_US)
    {
      return true;
    }
    return (++fallback_spins >= MAX_FALLBACK_SPINS);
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
    const uint8_t TX_BYTE = (tx != nullptr && i < tx_len) ? tx[i] : 0U;
    DL_SPI_transmitData8(res_.instance, TX_BYTE);

    uint8_t rx_byte = 0;
    while (!DL_SPI_receiveDataCheck8(res_.instance, &rx_byte))
    {
      if (polling_timed_out())
      {
        return ErrorCode::TIMEOUT;
      }
    }

    if (rx != nullptr && i < rx_len)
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

bool MSPM0SPI::Busy() const
{
  if (busy_ || DL_SPI_isBusy(res_.instance))
  {
    return true;
  }

  if (dma_enabled_)
  {
    return DL_DMA_isChannelEnabled(DMA, res_.dma_rx_channel) ||
           DL_DMA_isChannelEnabled(DMA, res_.dma_tx_channel);
  }
  return false;
}

void MSPM0SPI::StartDmaDuplex(uint32_t count)
{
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

  DL_SPI_enableInterrupt(res_.instance,
                         DL_SPI_INTERRUPT_DMA_DONE_RX | MSPM0_SPI_ERROR_INTERRUPT_MASK);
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

  auto* rx_bytes = static_cast<uint8_t*>(rx.addr_);

  DL_DMA_disableChannel(DMA, res_.dma_tx_channel);
  DL_DMA_disableChannel(DMA, res_.dma_rx_channel);
  DL_DMA_setSrcAddr(DMA, res_.dma_rx_channel,
                    reinterpret_cast<uint32_t>(&res_.instance->RXDATA));
  DL_DMA_setDestAddr(DMA, res_.dma_rx_channel,
                     reinterpret_cast<uint32_t>(rx_bytes + offset));
  DL_DMA_setTransferSize(DMA, res_.dma_rx_channel, count);
  DL_SPI_enableInterrupt(res_.instance,
                         DL_SPI_INTERRUPT_DMA_DONE_RX | MSPM0_SPI_ERROR_INTERRUPT_MASK);
  DL_DMA_enableChannel(DMA, res_.dma_rx_channel);

  // RX-only DMA 仍需要主机时钟，使用硬件重复 dummy TX 提供时钟 / RX-only DMA
  // still needs controller clocks; use repeated dummy TX in hardware so read-only
  // transfers can avoid occupying the TX DMA channel.
  DL_SPI_setRepeatTransmit(res_.instance, static_cast<uint8_t>(count - 1U));
  DL_SPI_transmitData8(res_.instance, 0U);
}

void MSPM0SPI::StopDma()
{
  if (dma_enabled_)
  {
    DL_DMA_disableChannel(DMA, res_.dma_tx_channel);
    DL_DMA_disableChannel(DMA, res_.dma_rx_channel);

    if (dma_mode_ == DmaMode::RX_ONLY)
    {
      DL_SPI_setRepeatTransmit(res_.instance, 0U);
    }
  }

  rx_only_offset_ = 0U;
  rx_only_remaining_ = 0U;
}

void MSPM0SPI::PumpItFifos()
{
  while (!DL_SPI_isRXFIFOEmpty(res_.instance) && it_rx_idx_ < it_total_)
  {
    const uint8_t b = DL_SPI_receiveData8(res_.instance);
    if (it_rx_ptr_ != nullptr && it_rx_idx_ < it_rx_len_)
    {
      it_rx_ptr_[it_rx_idx_] = b;
    }
    ++it_rx_idx_;
  }

  // Keep unpaid TX frames bounded so TX never overflows the 4-entry RX FIFO under IRQ
  // latency.
  constexpr uint32_t MAX_IN_FLIGHT_FRAMES = 4U;
  while (it_tx_idx_ < it_total_ && (it_tx_idx_ - it_rx_idx_) < MAX_IN_FLIGHT_FRAMES &&
         !DL_SPI_isTXFIFOFull(res_.instance))
  {
    const uint8_t b =
        (it_tx_ptr_ != nullptr && it_tx_idx_ < it_tx_len_) ? it_tx_ptr_[it_tx_idx_] : 0U;
    DL_SPI_transmitData8(res_.instance, b);
    ++it_tx_idx_;
  }
}

void MSPM0SPI::StartItTransfer(uint8_t* rx, uint32_t rx_len, const uint8_t* tx,
                               uint32_t tx_len, uint32_t total, Callback callback)
{
  constexpr uint32_t MAX_IN_FLIGHT_FRAMES = 4U;
  PrimaskGuard guard;
  constexpr uint32_t MAX_FIFO_DRAIN = 16U;
  for (uint32_t i = 0U; i < MAX_FIFO_DRAIN && !DL_SPI_isRXFIFOEmpty(res_.instance); ++i)
  {
    (void)DL_SPI_receiveData8(res_.instance);
  }
  DL_SPI_disableInterrupt(res_.instance, MSPM0_SPI_IT_ALL_MASK);
  DL_SPI_clearInterruptStatus(res_.instance, MSPM0_SPI_IT_ALL_MASK);
  NVIC_ClearPendingIRQ(res_.irqn);

  completion_ = callback;
  it_rx_ptr_ = rx;
  it_rx_len_ = rx_len;
  it_tx_ptr_ = tx;
  it_tx_len_ = tx_len;
  it_rx_idx_ = 0U;
  it_tx_idx_ = 0U;
  it_total_ = total;
  it_active_ = true;

  PumpItFifos();

  uint32_t irq_mask = DL_SPI_INTERRUPT_RX | MSPM0_SPI_ERROR_INTERRUPT_MASK;
  if (it_tx_idx_ < it_total_ && (it_tx_idx_ - it_rx_idx_) < MAX_IN_FLIGHT_FRAMES)
  {
    irq_mask |= DL_SPI_INTERRUPT_TX;
  }
  DL_SPI_enableInterrupt(res_.instance, irq_mask);
}

ErrorCode MSPM0SPI::ReadAndWrite(RawData read_data, ConstRawData write_data,
                                 Callback callback, bool in_isr)
{
  if ((read_data.size_ && !read_data.addr_) || (write_data.size_ && !write_data.addr_))
  {
    return ErrorCode::ARG_ERR;
  }
  const size_t need = max(read_data.size_, write_data.size_);
  if (need > UINT16_MAX)
  {
    return ErrorCode::SIZE_ERR;
  }
  if (need == 0U)
  {
    callback.Run(in_isr, ErrorCode::OK);
    return ErrorCode::OK;
  }
  const bool read_only = write_data.size_ == 0U && read_data.size_ != 0U;
  RawData rx = {};
  RawData tx = {};
  if (dma_enabled_)
  {
    rx = GetRxBuffer();
    tx = GetTxBuffer();
    if (rx.size_ < need || (!read_only && tx.size_ < need))
    {
      return ErrorCode::SIZE_ERR;
    }
  }
  {
    PrimaskGuard guard;
    if (Busy())
    {
      return ErrorCode::BUSY;
    }
    busy_ = true;
    it_active_ = false;
    dma_wait_idle_ = false;
    completion_ = {};
    DL_SPI_disableInterrupt(res_.instance, MSPM0_SPI_IT_ALL_MASK);
    DL_SPI_clearInterruptStatus(res_.instance,
                                MSPM0_SPI_DMA_INTERRUPT_MASK | MSPM0_SPI_IT_ALL_MASK);
    NVIC_ClearPendingIRQ(res_.irqn);
  }

  transfer_second_ = false;
  if (dma_enabled_)
  {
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
    if (need > dma_enable_min_size_)
    {
      PrimaskGuard guard;
      completion_ = callback;
      read_buff_ = read_data;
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
        StartDmaDuplex(static_cast<uint32_t>(need));
      }
      return ErrorCode::OK;
    }
    completion_ = callback;
    read_buff_ = read_data;
    const auto result =
        PollingTransfer(static_cast<uint8_t*>(rx.addr_), static_cast<uint32_t>(need),
                        tx_bytes, read_only ? 0U : static_cast<uint32_t>(need),
                        static_cast<uint32_t>(need), in_isr);
    FinishTransfer(in_isr, result);
    return ErrorCode::OK;
  }

  read_buff_ = {};
  if (need > dma_enable_min_size_)
  {
    StartItTransfer(
        static_cast<uint8_t*>(read_data.addr_), static_cast<uint32_t>(read_data.size_),
        static_cast<const uint8_t*>(write_data.addr_),
        static_cast<uint32_t>(write_data.size_), static_cast<uint32_t>(need), callback);
    return ErrorCode::OK;
  }
  const auto result = PollingTransfer(
      static_cast<uint8_t*>(read_data.addr_), static_cast<uint32_t>(read_data.size_),
      static_cast<const uint8_t*>(write_data.addr_),
      static_cast<uint32_t>(write_data.size_), static_cast<uint32_t>(need), in_isr);
  completion_ = callback;
  FinishTransfer(in_isr, result);
  return ErrorCode::OK;
}

ErrorCode MSPM0SPI::Transfer(bool second, size_t size, Callback callback, bool in_isr)
{
  auto rx = GetRxBuffer(second);
  auto tx = GetTxBuffer(second);
  if (size > UINT16_MAX || size > rx.size_ || size > tx.size_)
  {
    return ErrorCode::SIZE_ERR;
  }
  if (size == 0U)
  {
    callback.Run(in_isr, ErrorCode::OK);
    return ErrorCode::OK;
  }
  {
    PrimaskGuard guard;
    if (Busy())
    {
      return ErrorCode::BUSY;
    }
    busy_ = true;
    it_active_ = false;
    dma_wait_idle_ = false;
    completion_ = {};
    DL_SPI_disableInterrupt(res_.instance, MSPM0_SPI_IT_ALL_MASK);
    DL_SPI_clearInterruptStatus(res_.instance,
                                MSPM0_SPI_DMA_INTERRUPT_MASK | MSPM0_SPI_IT_ALL_MASK);
    NVIC_ClearPendingIRQ(res_.irqn);
  }
  transfer_second_ = second;
  read_buff_ = {};
  dma_mode_ = DmaMode::DUPLEX;
  if (size > dma_enable_min_size_)
  {
    if (dma_enabled_)
    {
      PrimaskGuard guard;
      completion_ = callback;
      DL_SPI_clearInterruptStatus(res_.instance, MSPM0_SPI_DMA_INTERRUPT_MASK);
      NVIC_ClearPendingIRQ(res_.irqn);
      StartDmaDuplex(static_cast<uint32_t>(size));
    }
    else
    {
      StartItTransfer(static_cast<uint8_t*>(rx.addr_), static_cast<uint32_t>(size),
                      static_cast<const uint8_t*>(tx.addr_), static_cast<uint32_t>(size),
                      static_cast<uint32_t>(size), callback);
    }
    return ErrorCode::OK;
  }
  const auto result =
      PollingTransfer(static_cast<uint8_t*>(rx.addr_), static_cast<uint32_t>(size),
                      static_cast<const uint8_t*>(tx.addr_), static_cast<uint32_t>(size),
                      static_cast<uint32_t>(size), in_isr);
  completion_ = callback;
  FinishTransfer(in_isr, result);
  return ErrorCode::OK;
}

void MSPM0SPI::FinishTransfer(bool in_isr, ErrorCode result)
{
  Callback callback;
  bool active = false;
  bool do_copy = false;
  RawData rx_copy{};
  RawData read_buff_copy{};
  {
    PrimaskGuard guard;
    if (!busy_)
    {
      return;
    }
    StopDma();
    DL_SPI_disableInterrupt(res_.instance, MSPM0_SPI_IT_ALL_MASK);
    if (result == ErrorCode::OK && it_active_)
    {
      DEV_ASSERT(it_rx_idx_ >= it_total_);
    }
    if (result != ErrorCode::OK)
    {
      DL_SPI_disable(res_.instance);
      DL_SPI_enable(res_.instance);
    }
    DL_SPI_clearInterruptStatus(res_.instance,
                                MSPM0_SPI_DMA_INTERRUPT_MASK | MSPM0_SPI_IT_ALL_MASK);
    NVIC_ClearPendingIRQ(res_.irqn);
    if (dma_enabled_ && result == ErrorCode::OK && read_buff_.size_)
    {
      const auto rx = GetRxBuffer(transfer_second_);
      if (read_buff_.addr_ != rx.addr_)
      {
        rx_copy = rx;
        read_buff_copy = read_buff_;
        do_copy = true;
      }
    }
    callback = completion_;
    completion_ = {};
    read_buff_ = {};
    dma_mode_ = DmaMode::DUPLEX;
    it_rx_ptr_ = nullptr;
    it_tx_ptr_ = nullptr;
    it_rx_len_ = 0U;
    it_tx_len_ = 0U;
    it_rx_idx_ = 0U;
    it_tx_idx_ = 0U;
    it_total_ = 0U;
    it_active_ = false;
    dma_wait_idle_ = false;
    active = true;
  }

  if (do_copy)
  {
    Memory::FastCopy(read_buff_copy.addr_, rx_copy.addr_, read_buff_copy.size_);
  }

  {
    PrimaskGuard guard;
    busy_ = false;
  }
  if (active)
  {
    callback.Run(in_isr, result);
  }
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
  const uint32_t mis = DL_SPI_getEnabledInterruptStatus(
      res_.instance, MSPM0_SPI_DMA_INTERRUPT_MASK | MSPM0_SPI_IT_ALL_MASK);
  if (mis == 0U)
  {
    return;
  }

  if (!busy_)
  {
    DL_SPI_disableInterrupt(res_.instance,
                            MSPM0_SPI_DMA_INTERRUPT_MASK | MSPM0_SPI_IT_ALL_MASK);
    DL_SPI_clearInterruptStatus(res_.instance,
                                MSPM0_SPI_DMA_INTERRUPT_MASK | MSPM0_SPI_IT_ALL_MASK);
    return;
  }

  DL_SPI_clearInterruptStatus(res_.instance, mis);

  if ((mis & (DL_SPI_INTERRUPT_TX_UNDERFLOW | DL_SPI_INTERRUPT_PARITY_ERROR |
              DL_SPI_INTERRUPT_RX_OVERFLOW)) != 0U)
  {
    FinishTransfer(true, ErrorCode::FAILED);
    return;
  }

  if ((mis & DL_SPI_INTERRUPT_RX_TIMEOUT) != 0U)
  {
    FinishTransfer(true, ErrorCode::TIMEOUT);
    return;
  }

  if (dma_enabled_ && (mis & DL_SPI_INTERRUPT_DMA_DONE_RX) != 0U)
  {
    if (dma_mode_ == DmaMode::RX_ONLY && rx_only_remaining_ > 0U)
    {
      const uint32_t count = min(rx_only_remaining_, RX_ONLY_REPEAT_TX_MAX_FRAMES);
      const uint32_t offset = rx_only_offset_;
      rx_only_offset_ += count;
      rx_only_remaining_ -= count;
      StartDmaRxOnly(offset, count);
      return;
    }
    StopDma();
    DL_SPI_disableInterrupt(res_.instance, MSPM0_SPI_DMA_INTERRUPT_MASK);
    dma_wait_idle_ = true;
    DL_SPI_enableInterrupt(res_.instance, DL_SPI_INTERRUPT_IDLE);
    if (!DL_SPI_isBusy(res_.instance))
    {
      FinishTransfer(true, ErrorCode::OK);
      return;
    }
  }

  constexpr uint32_t MAX_IN_FLIGHT_FRAMES = 4U;
  if (it_active_ && (mis & (DL_SPI_INTERRUPT_TX | DL_SPI_INTERRUPT_RX)) != 0U)
  {
    PumpItFifos();
    if (it_rx_idx_ >= it_total_)
    {
      DL_SPI_disableInterrupt(res_.instance, DL_SPI_INTERRUPT_TX | DL_SPI_INTERRUPT_RX);
      DL_SPI_enableInterrupt(res_.instance, DL_SPI_INTERRUPT_IDLE);
      if (!DL_SPI_isBusy(res_.instance))
      {
        FinishTransfer(true, ErrorCode::OK);
        return;
      }
    }
    else if (it_tx_idx_ < it_total_ && (it_tx_idx_ - it_rx_idx_) < MAX_IN_FLIGHT_FRAMES)
    {
      DL_SPI_enableInterrupt(res_.instance, DL_SPI_INTERRUPT_TX);
    }
    else
    {
      DL_SPI_disableInterrupt(res_.instance, DL_SPI_INTERRUPT_TX);
    }
  }

  if ((mis & DL_SPI_INTERRUPT_IDLE) != 0U &&
      (dma_wait_idle_ || (it_active_ && it_rx_idx_ >= it_total_)) &&
      !DL_SPI_isBusy(res_.instance))
  {
    FinishTransfer(true, ErrorCode::OK);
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
