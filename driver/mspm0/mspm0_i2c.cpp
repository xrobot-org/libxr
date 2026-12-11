#include "mspm0_i2c.hpp"

#include <ti/driverlib/dl_dma.h>

#include <atomic>
#include <cstdint>
#include <cstring>

#include "libxr_mem.hpp"
#include "mspm0_dma_shared.hpp"

using namespace LibXR;

namespace
{

constexpr uint16_t MSPM0_I2C_MAX_TRANSFER_SIZE = 0x0FFF;

constexpr uint32_t MSPM0_I2C_ERROR_IRQ_MASK =
    DL_I2C_INTERRUPT_CONTROLLER_NACK | DL_I2C_INTERRUPT_CONTROLLER_ARBITRATION_LOST |
    DL_I2C_INTERRUPT_TIMEOUT_A;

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

// 两个 DMA 绑定都存在时才启用 DMA；未绑定时保留全异步 FIFO 中断路径。
// Enable DMA only when both channels are bound; otherwise use FIFO IRQ async mode.
#if defined(DMA_CH_TX_CHAN_ID) != defined(DMA_CH_RX_CHAN_ID)
#error "MSPM0I2C requires both TX and RX DMA bindings, or neither."
#endif
#if defined(DMA_CH_TX_CHAN_ID) && defined(DMA_CH_RX_CHAN_ID)
constexpr bool I2C_DMA_CONFIGURED = true;
constexpr uint8_t I2C_DMA_TX_CHANNEL = DMA_CH_TX_CHAN_ID;
constexpr uint8_t I2C_DMA_RX_CHANNEL = DMA_CH_RX_CHAN_ID;
static_assert(DMA_CH_TX_CHAN_ID < DMA_SYS_N_DMA_CHANNEL);
static_assert(DMA_CH_RX_CHAN_ID < DMA_SYS_N_DMA_CHANNEL);
static_assert(DMA_CH_TX_CHAN_ID != DMA_CH_RX_CHAN_ID);
#else
constexpr bool I2C_DMA_CONFIGURED = false;
// Unused placeholders: no DMA register may be accessed in FIFO-IRQ-only mode.
constexpr uint8_t I2C_DMA_TX_CHANNEL = 0U;
constexpr uint8_t I2C_DMA_RX_CHANNEL = 0U;
#endif

constexpr DL_DMA_Config MSPM0_I2C_DMA_TX_CONFIG_BASE = {
    .trigger = 0U,
    .triggerType = DL_DMA_TRIGGER_TYPE_EXTERNAL,
    .transferMode = DL_DMA_SINGLE_TRANSFER_MODE,
    .extendedMode = DL_DMA_NORMAL_MODE,
    .srcWidth = DL_DMA_WIDTH_BYTE,
    .destWidth = DL_DMA_WIDTH_BYTE,
    .srcIncrement = DL_DMA_ADDR_INCREMENT,
    .destIncrement = DL_DMA_ADDR_UNCHANGED,
};

constexpr DL_DMA_Config MSPM0_I2C_DMA_RX_CONFIG_BASE = {
    .trigger = 0U,
    .triggerType = DL_DMA_TRIGGER_TYPE_EXTERNAL,
    .transferMode = DL_DMA_SINGLE_TRANSFER_MODE,
    .extendedMode = DL_DMA_NORMAL_MODE,
    .srcWidth = DL_DMA_WIDTH_BYTE,
    .destWidth = DL_DMA_WIDTH_BYTE,
    .srcIncrement = DL_DMA_ADDR_UNCHANGED,
    .destIncrement = DL_DMA_ADDR_INCREMENT,
};

constexpr uint32_t mspm0_i2c_dma_channel_mask(uint8_t channel_id)
{
  return (1UL << channel_id);
}

bool mspm0_i2c_resolve_dma_triggers(I2C_Regs* instance, uint8_t& tx_trigger,
                                    uint8_t& rx_trigger)
{
#if defined(I2C0_BASE) && defined(DMA_I2C0_TX_TRIG) && defined(DMA_I2C0_RX_TRIG)
  if (instance == I2C0)
  {
    tx_trigger = DMA_I2C0_TX_TRIG;
    rx_trigger = DMA_I2C0_RX_TRIG;
    return true;
  }
#endif
#if defined(I2C1_BASE) && defined(DMA_I2C1_TX_TRIG) && defined(DMA_I2C1_RX_TRIG)
  if (instance == I2C1)
  {
    tx_trigger = DMA_I2C1_TX_TRIG;
    rx_trigger = DMA_I2C1_RX_TRIG;
    return true;
  }
#endif
#if defined(I2C2_BASE) && defined(DMA_I2C2_TX_TRIG) && defined(DMA_I2C2_RX_TRIG)
  if (instance == I2C2)
  {
    tx_trigger = DMA_I2C2_TX_TRIG;
    rx_trigger = DMA_I2C2_RX_TRIG;
    return true;
  }
#endif
#if defined(I2C3_BASE) && defined(DMA_I2C3_TX_TRIG) && defined(DMA_I2C3_RX_TRIG)
  if (instance == I2C3)
  {
    tx_trigger = DMA_I2C3_TX_TRIG;
    rx_trigger = DMA_I2C3_RX_TRIG;
    return true;
  }
#endif
  return false;
}

constexpr bool mspm0_i2c_is_valid_addr7(uint16_t slave_addr)
{
  return slave_addr <= 0x7FU;
}

void mspm0_i2c_stop_dma(bool dma_enabled, I2C_Regs* instance)
{
  if (I2C_DMA_CONFIGURED && dma_enabled)
  {
    DL_I2C_disableDMAEvent(instance, DL_I2C_EVENT_ROUTE_1,
                           DL_I2C_DMA_INTERRUPT_CONTROLLER_TXFIFO_TRIGGER);
    DL_I2C_disableDMAEvent(instance, DL_I2C_EVENT_ROUTE_2,
                           DL_I2C_DMA_INTERRUPT_CONTROLLER_RXFIFO_TRIGGER);
    DL_DMA_disableChannel(DMA, I2C_DMA_TX_CHANNEL);
    DL_DMA_disableChannel(DMA, I2C_DMA_RX_CHANNEL);
    DL_DMA_clearInterruptStatus(DMA, mspm0_i2c_dma_channel_mask(I2C_DMA_TX_CHANNEL) |
                                         mspm0_i2c_dma_channel_mask(I2C_DMA_RX_CHANNEL));
  }
}

void mspm0_i2c_recover_controller(I2C_Regs* instance, bool dma_enabled)
{
  mspm0_i2c_stop_dma(dma_enabled, instance);
  DL_I2C_disableTimeoutA(instance);
  DL_I2C_disableInterrupt(instance, 0xFFFFFFFFU);
  DL_I2C_clearInterruptStatus(instance, 0xFFFFFFFFU);
  DL_I2C_disableControllerReadOnTXEmpty(instance);
  DL_I2C_resetControllerTransfer(instance);
  DL_I2C_enableController(instance);
}

}  // namespace

MSPM0I2C* MSPM0I2C::instance_map_[MAX_I2C_INSTANCES] = {nullptr};

MSPM0I2C::MSPM0I2C(Resources res, RawData stage_buffer, I2C::Configuration config,
                   uint32_t irq_priority)
    : I2C(), res_(res), stage_buffer_(stage_buffer)
{
  REQUIRE(irq_priority >= 1U && irq_priority < (1U << __NVIC_PRIO_BITS));
  ASSERT(res_.instance != nullptr);
  ASSERT(res_.clock_freq > 0);
  ASSERT(res_.index < MAX_I2C_INSTANCES);
  ASSERT(instance_map_[res_.index] == nullptr);

  instance_map_[res_.index] = this;

  if (config.clock_speed == 0)
  {
    config.clock_speed = res_.default_bus_speed_hz;
  }

  uint8_t dma_tx_trigger = 0U;
  uint8_t dma_rx_trigger = 0U;
  if (I2C_DMA_CONFIGURED &&
      mspm0_i2c_resolve_dma_triggers(res_.instance, dma_tx_trigger, dma_rx_trigger))
  {
    MSPM0DmaShared::ClaimChannel(I2C_DMA_TX_CHANNEL);
    MSPM0DmaShared::ClaimChannel(I2C_DMA_RX_CHANNEL);
  }

  const ErrorCode SET_CFG_ANS = SetConfig(config);
  REQUIRE(SET_CFG_ANS == ErrorCode::OK);

  NVIC_SetPriority(res_.irqn, irq_priority);
  NVIC_ClearPendingIRQ(res_.irqn);
  NVIC_EnableIRQ(res_.irqn);
}

ErrorCode MSPM0I2C::CheckControllerError() const
{
  const uint32_t STATUS = DL_I2C_getControllerStatus(res_.instance);
  if ((STATUS & DL_I2C_CONTROLLER_STATUS_ERROR) != 0 ||
      (STATUS & DL_I2C_CONTROLLER_STATUS_ARBITRATION_LOST) != 0)
  {
    return ErrorCode::FAILED;
  }
  return ErrorCode::OK;
}

ErrorCode MSPM0I2C::SetConfig(Configuration config)
{
  if (res_.instance == nullptr || res_.clock_freq == 0U || config.clock_speed == 0U)
  {
    return ErrorCode::ARG_ERR;
  }
  if (config.clock_speed > 1000000U)
  {
    return ErrorCode::NOT_SUPPORT;
  }

  // SCL = BUSCLK / (10 * (TPR + 1)); round up to avoid exceeding the request.
  const uint64_t PERIOD_DEN = uint64_t(config.clock_speed) * 10U;
  const uint64_t period_factor =
      (uint64_t(res_.clock_freq) + PERIOD_DEN - 1U) / PERIOD_DEN;
  if (period_factor == 0)
  {
    return ErrorCode::NOT_SUPPORT;
  }
  if (period_factor > 128U)
  {
    return ErrorCode::NOT_SUPPORT;
  }

  const uint8_t TIMER_PERIOD = static_cast<uint8_t>(period_factor - 1U);
  const DL_I2C_ClockConfig CLOCK_CONFIG = {
      .clockSel = DL_I2C_CLOCK_BUSCLK,
      .divideRatio = DL_I2C_CLOCK_DIVIDE_1,
  };

  uint8_t dma_tx_trigger = 0U;
  uint8_t dma_rx_trigger = 0U;
  const bool USE_DMA =
      I2C_DMA_CONFIGURED &&
      mspm0_i2c_resolve_dma_triggers(res_.instance, dma_tx_trigger, dma_rx_trigger);

  {
    PrimaskGuard guard;
    if (async_busy_ ||
        (DL_I2C_getControllerStatus(res_.instance) &
         (DL_I2C_CONTROLLER_STATUS_BUSY | DL_I2C_CONTROLLER_STATUS_BUSY_BUS)) != 0U)
    {
      return ErrorCode::BUSY;
    }

    dma_enabled_ = USE_DMA;

    DL_I2C_disableController(res_.instance);
    DL_I2C_setClockConfig(res_.instance, &CLOCK_CONFIG);
    DL_I2C_resetControllerTransfer(res_.instance);
    DL_I2C_setTimerPeriod(res_.instance, TIMER_PERIOD);
    DL_I2C_setControllerTXFIFOThreshold(
        res_.instance,
        USE_DMA ? DL_I2C_TX_FIFO_LEVEL_EMPTY : DL_I2C_TX_FIFO_LEVEL_BYTES_1);
    DL_I2C_setControllerRXFIFOThreshold(res_.instance, DL_I2C_RX_FIFO_LEVEL_BYTES_1);
    DL_I2C_enableControllerClockStretching(res_.instance);
    DL_I2C_disableInterrupt(res_.instance, 0xFFFFFFFFU);
    DL_I2C_clearInterruptStatus(res_.instance, 0xFFFFFFFFU);

    DL_I2C_disableDMAEvent(res_.instance, DL_I2C_EVENT_ROUTE_1,
                           DL_I2C_DMA_INTERRUPT_CONTROLLER_TXFIFO_TRIGGER);
    DL_I2C_disableDMAEvent(res_.instance, DL_I2C_EVENT_ROUTE_2,
                           DL_I2C_DMA_INTERRUPT_CONTROLLER_RXFIFO_TRIGGER);
    if (USE_DMA)
    {
      DL_DMA_disableChannel(DMA, I2C_DMA_TX_CHANNEL);
      DL_DMA_disableChannel(DMA, I2C_DMA_RX_CHANNEL);
      DL_DMA_clearInterruptStatus(DMA,
                                  mspm0_i2c_dma_channel_mask(I2C_DMA_TX_CHANNEL) |
                                      mspm0_i2c_dma_channel_mask(I2C_DMA_RX_CHANNEL));

      DL_DMA_Config dma_tx_config = MSPM0_I2C_DMA_TX_CONFIG_BASE;
      DL_DMA_Config dma_rx_config = MSPM0_I2C_DMA_RX_CONFIG_BASE;
      dma_tx_config.trigger = dma_tx_trigger;
      dma_rx_config.trigger = dma_rx_trigger;

      DL_DMA_initChannel(DMA, I2C_DMA_TX_CHANNEL, &dma_tx_config);
      DL_DMA_initChannel(DMA, I2C_DMA_RX_CHANNEL, &dma_rx_config);
    }

    DL_I2C_enableController(res_.instance);
  }

  return ErrorCode::OK;
}

bool MSPM0I2C::HasMoreTxBytes() const
{
  uint8_t idx = async_tx_seg_idx_;
  size_t off = async_tx_seg_off_;
  while (idx < 2U && off >= async_tx_lens_[idx])
  {
    ++idx;
    off = 0U;
  }
  return idx < 2U;
}

size_t MSPM0I2C::FillTxFifoFromSegments()
{
  size_t total_written = 0U;
  while (async_tx_seg_idx_ < 2U)
  {
    const size_t seg_len = async_tx_lens_[async_tx_seg_idx_];
    if (async_tx_seg_off_ >= seg_len)
    {
      ++async_tx_seg_idx_;
      async_tx_seg_off_ = 0U;
      continue;
    }
    const size_t rem = seg_len - async_tx_seg_off_;
    const uint8_t* ptr = async_tx_segs_[async_tx_seg_idx_] + async_tx_seg_off_;
    const uint16_t pushed =
        DL_I2C_fillControllerTXFIFO(res_.instance, ptr, static_cast<uint16_t>(rem));
    async_tx_seg_off_ += pushed;
    total_written += pushed;
    if (pushed < rem)
    {
      break;
    }
  }
  while (async_tx_seg_idx_ < 2U && async_tx_seg_off_ >= async_tx_lens_[async_tx_seg_idx_])
  {
    ++async_tx_seg_idx_;
    async_tx_seg_off_ = 0U;
  }
  return total_written;
}

void MSPM0I2C::StartRxStage(uint16_t addr7, uint8_t* rx_ptr, size_t rx_len, bool use_dma)
{
  constexpr uint32_t MAX_RX_FIFO_DRAIN = 16U;
  for (uint32_t i = 0U;
       i < MAX_RX_FIFO_DRAIN && !DL_I2C_isControllerRXFIFOEmpty(res_.instance); ++i)
  {
    (void)DL_I2C_receiveControllerData(res_.instance);
  }
  DL_I2C_disableInterrupt(res_.instance, 0xFFFFFFFFU);
  DL_I2C_clearInterruptStatus(res_.instance, 0xFFFFFFFFU);

  async_rx_ptr_ = rx_ptr;
  async_rx_len_ = rx_len;
  async_rx_received_ = 0U;
  async_rx_stop_seen_ = false;
  async_rx_dma_done_ = false;
  async_dma_rx_ = use_dma;

  uint32_t irq_mask = DL_I2C_INTERRUPT_CONTROLLER_STOP | MSPM0_I2C_ERROR_IRQ_MASK;
  if (use_dma && I2C_DMA_CONFIGURED)
  {
    DL_DMA_disableChannel(DMA, I2C_DMA_RX_CHANNEL);
    DL_DMA_clearInterruptStatus(DMA, mspm0_i2c_dma_channel_mask(I2C_DMA_RX_CHANNEL));
    DL_DMA_setSrcAddr(DMA, I2C_DMA_RX_CHANNEL,
                      static_cast<uint32_t>(
                          reinterpret_cast<uintptr_t>(&res_.instance->MASTER.MRXDATA)));
    DL_DMA_setDestAddr(DMA, I2C_DMA_RX_CHANNEL,
                       static_cast<uint32_t>(reinterpret_cast<uintptr_t>(rx_ptr)));
    DL_DMA_setTransferSize(DMA, I2C_DMA_RX_CHANNEL, static_cast<uint16_t>(rx_len));
    DL_I2C_enableDMAEvent(res_.instance, DL_I2C_EVENT_ROUTE_2,
                          DL_I2C_DMA_INTERRUPT_CONTROLLER_RXFIFO_TRIGGER);
    DL_DMA_enableChannel(DMA, I2C_DMA_RX_CHANNEL);
    irq_mask |= DL_I2C_INTERRUPT_CONTROLLER_EVENT2_DMA_DONE;
  }
  else
  {
    irq_mask |=
        DL_I2C_INTERRUPT_CONTROLLER_RXFIFO_TRIGGER | DL_I2C_INTERRUPT_CONTROLLER_RX_DONE;
  }

  DL_I2C_setTimeoutACount(res_.instance, 0xFFU);
  DL_I2C_enableTimeoutA(res_.instance);
  NVIC_ClearPendingIRQ(res_.irqn);
  DL_I2C_enableInterrupt(res_.instance, irq_mask);
  DL_I2C_startControllerTransferAdvanced(
      res_.instance, addr7, DL_I2C_CONTROLLER_DIRECTION_RX, static_cast<uint16_t>(rx_len),
      DL_I2C_CONTROLLER_START_ENABLE, DL_I2C_CONTROLLER_STOP_ENABLE,
      DL_I2C_CONTROLLER_ACK_DISABLE);
}

ErrorCode MSPM0I2C::StartAsyncTransfer(uint16_t addr7, ConstRawData prefix,
                                       ConstRawData write_data, RawData read_data,
                                       bool read, Callback callback, bool in_isr)
{
  const size_t tx_total = prefix.size_ + write_data.size_;
  const size_t rx_len = read ? read_data.size_ : 0U;
  if (tx_total == 0U && rx_len == 0U)
  {
    callback.Run(in_isr, ErrorCode::OK);
    return ErrorCode::OK;
  }

  {
    PrimaskGuard guard;
    if (async_busy_ ||
        (DL_I2C_getControllerStatus(res_.instance) &
         (DL_I2C_CONTROLLER_STATUS_BUSY | DL_I2C_CONTROLLER_STATUS_BUSY_BUS)) != 0U)
    {
      return ErrorCode::BUSY;
    }
    async_busy_ = true;
    async_state_ = AsyncState::IDLE;
    async_dma_tx_ = false;
    async_dma_rx_ = false;
    completion_ = {};
    DL_I2C_disableInterrupt(res_.instance, 0xFFFFFFFFU);
    DL_I2C_clearInterruptStatus(res_.instance, 0xFFFFFFFFU);
    mspm0_i2c_stop_dma(dma_enabled_, res_.instance);
    NVIC_ClearPendingIRQ(res_.irqn);
  }

  const uint8_t* dma_tx_src = nullptr;
  if (dma_enabled_ && tx_total > 0U)
  {
    if (prefix.size_ > 0U && write_data.size_ == 0U)
    {
      dma_tx_src = static_cast<const uint8_t*>(prefix.addr_);
    }
    else if (prefix.size_ == 0U && write_data.size_ > 0U)
    {
      dma_tx_src = static_cast<const uint8_t*>(write_data.addr_);
    }
    else if (stage_buffer_.addr_ != nullptr && tx_total <= stage_buffer_.size_)
    {
      auto* dst = static_cast<uint8_t*>(stage_buffer_.addr_);
      if (prefix.size_ > 0U && dst != prefix.addr_)
      {
        Memory::FastCopy(dst, prefix.addr_, prefix.size_);
      }
      if (write_data.size_ > 0U && (dst + prefix.size_) != write_data.addr_)
      {
        Memory::FastCopy(dst + prefix.size_, write_data.addr_, write_data.size_);
      }
      dma_tx_src = dst;
    }
  }

  {
    PrimaskGuard guard;
    async_slave_addr_ = addr7;
    async_tx_segs_[0] = static_cast<const uint8_t*>(prefix.addr_);
    async_tx_lens_[0] = prefix.size_;
    async_tx_segs_[1] = static_cast<const uint8_t*>(write_data.addr_);
    async_tx_lens_[1] = write_data.size_;
    async_tx_seg_idx_ = 0U;
    async_tx_seg_off_ = 0U;
    async_tx_len_ = tx_total;
    async_dma_tx_ = (dma_tx_src != nullptr);
    completion_ = callback;

    if (tx_total == 0U)
    {
      async_state_ = AsyncState::RX_DATA;
      StartRxStage(addr7, static_cast<uint8_t*>(read_data.addr_), rx_len,
                   dma_enabled_ && (rx_len > 0U));
      return ErrorCode::OK;
    }

    const bool has_rx = (rx_len > 0U);
    async_rx_ptr_ = has_rx ? static_cast<uint8_t*>(read_data.addr_) : nullptr;
    async_rx_len_ = rx_len;
    async_rx_received_ = 0U;
    async_rx_stop_seen_ = false;
    async_rx_dma_done_ = false;
    async_dma_rx_ = dma_enabled_ && has_rx;
    async_state_ = has_rx ? AsyncState::WRITE_READ_TX : AsyncState::TX_DATA;

    uint32_t irq_mask =
        MSPM0_I2C_ERROR_IRQ_MASK |
        (has_rx ? DL_I2C_INTERRUPT_CONTROLLER_TX_DONE : DL_I2C_INTERRUPT_CONTROLLER_STOP);

    if (async_dma_tx_ && I2C_DMA_CONFIGURED)
    {
      DL_DMA_setSrcAddr(DMA, I2C_DMA_TX_CHANNEL,
                        static_cast<uint32_t>(reinterpret_cast<uintptr_t>(dma_tx_src)));
      DL_DMA_setDestAddr(DMA, I2C_DMA_TX_CHANNEL,
                         static_cast<uint32_t>(reinterpret_cast<uintptr_t>(
                             &res_.instance->MASTER.MTXDATA)));
      DL_DMA_setTransferSize(DMA, I2C_DMA_TX_CHANNEL, static_cast<uint16_t>(tx_total));
      DL_I2C_enableDMAEvent(res_.instance, DL_I2C_EVENT_ROUTE_1,
                            DL_I2C_DMA_INTERRUPT_CONTROLLER_TXFIFO_TRIGGER);
      DL_DMA_enableChannel(DMA, I2C_DMA_TX_CHANNEL);
    }
    else
    {
      const size_t filled = FillTxFifoFromSegments();
      if (filled < tx_total)
      {
        irq_mask |= DL_I2C_INTERRUPT_CONTROLLER_TXFIFO_TRIGGER;
      }
    }

    const DL_I2C_CONTROLLER_STOP stop_mode =
        has_rx ? DL_I2C_CONTROLLER_STOP_DISABLE : DL_I2C_CONTROLLER_STOP_ENABLE;
    DL_I2C_setTimeoutACount(res_.instance, 0xFFU);
    DL_I2C_enableTimeoutA(res_.instance);
    NVIC_ClearPendingIRQ(res_.irqn);
    DL_I2C_enableInterrupt(res_.instance, irq_mask);
    DL_I2C_startControllerTransferAdvanced(
        res_.instance, addr7, DL_I2C_CONTROLLER_DIRECTION_TX,
        static_cast<uint16_t>(tx_total), DL_I2C_CONTROLLER_START_ENABLE, stop_mode,
        DL_I2C_CONTROLLER_ACK_ENABLE);
  }
  return ErrorCode::OK;
}

ErrorCode MSPM0I2C::Read(uint16_t slave_addr, RawData read_data, Callback callback,
                         bool in_isr)
{
  if ((read_data.size_ > 0U && read_data.addr_ == nullptr) ||
      !mspm0_i2c_is_valid_addr7(slave_addr))
  {
    return ErrorCode::ARG_ERR;
  }
  if (read_data.size_ > MSPM0_I2C_MAX_TRANSFER_SIZE)
  {
    return ErrorCode::SIZE_ERR;
  }
  return StartAsyncTransfer(slave_addr, {}, {}, read_data, true, callback, in_isr);
}

ErrorCode MSPM0I2C::Write(uint16_t slave_addr, ConstRawData prefix,
                          ConstRawData write_data, Callback callback, bool in_isr)
{
  if ((prefix.size_ > 0U && prefix.addr_ == nullptr) ||
      (write_data.size_ > 0U && write_data.addr_ == nullptr) ||
      !mspm0_i2c_is_valid_addr7(slave_addr))
  {
    return ErrorCode::ARG_ERR;
  }
  if (prefix.size_ > MSPM0_I2C_MAX_TRANSFER_SIZE ||
      write_data.size_ > MSPM0_I2C_MAX_TRANSFER_SIZE ||
      write_data.size_ > (MSPM0_I2C_MAX_TRANSFER_SIZE - prefix.size_))
  {
    return ErrorCode::SIZE_ERR;
  }
  return StartAsyncTransfer(slave_addr, prefix, write_data, {}, false, callback, in_isr);
}

ErrorCode MSPM0I2C::WriteRead(uint16_t slave_addr, ConstRawData write_data,
                              RawData read_data, Callback callback, bool in_isr)
{
  if ((write_data.size_ > 0U && write_data.addr_ == nullptr) ||
      (read_data.size_ > 0U && read_data.addr_ == nullptr) ||
      !mspm0_i2c_is_valid_addr7(slave_addr))
  {
    return ErrorCode::ARG_ERR;
  }
  if (write_data.size_ > MSPM0_I2C_MAX_TRANSFER_SIZE ||
      read_data.size_ > MSPM0_I2C_MAX_TRANSFER_SIZE)
  {
    return ErrorCode::SIZE_ERR;
  }
  if (write_data.size_ == 0U && read_data.size_ == 0U)
  {
    callback.Run(in_isr, ErrorCode::OK);
    return ErrorCode::OK;
  }
  if (write_data.size_ == 0U)
  {
    return Read(slave_addr, read_data, callback, in_isr);
  }
  if (read_data.size_ == 0U)
  {
    return Write(slave_addr, ConstRawData{}, write_data, callback, in_isr);
  }
  return StartAsyncTransfer(slave_addr, write_data, {}, read_data, true, callback,
                            in_isr);
}

void MSPM0I2C::FinishAsync(bool in_isr, ErrorCode result)
{
  Callback callback;
  bool active = false;
  {
    PrimaskGuard guard;
    DL_I2C_disableTimeoutA(res_.instance);
    DL_I2C_disableInterrupt(res_.instance, 0xFFFFFFFFU);
    mspm0_i2c_stop_dma(dma_enabled_, res_.instance);
    if (result != ErrorCode::OK)
    {
      mspm0_i2c_recover_controller(res_.instance, dma_enabled_);
    }
    if (async_busy_)
    {
      callback = completion_;
      completion_ = {};
      async_state_ = AsyncState::IDLE;
      async_tx_segs_[0] = nullptr;
      async_tx_segs_[1] = nullptr;
      async_tx_lens_[0] = 0U;
      async_tx_lens_[1] = 0U;
      async_tx_seg_idx_ = 0U;
      async_tx_seg_off_ = 0U;
      async_tx_len_ = 0U;
      async_rx_ptr_ = nullptr;
      async_rx_len_ = 0U;
      async_rx_received_ = 0U;
      async_dma_tx_ = false;
      async_dma_rx_ = false;
      async_rx_stop_seen_ = false;
      async_rx_dma_done_ = false;
      async_busy_ = false;
      active = true;
    }
  }
  if (active)
  {
    callback.Run(in_isr, result);
  }
}

void MSPM0I2C::OnInterrupt(uint8_t index)
{
  if (index >= MAX_I2C_INSTANCES)
  {
    return;
  }
  MSPM0I2C* i2c = instance_map_[index];
  if (i2c != nullptr)
  {
    i2c->HandleInterrupt();
  }
}

void MSPM0I2C::HandleInterrupt()
{
  const uint32_t status = DL_I2C_getEnabledInterruptStatus(res_.instance, 0xFFFFFFFFU);
  DL_I2C_clearInterruptStatus(res_.instance, status);

  if (!async_busy_ || async_state_ == AsyncState::IDLE)
  {
    DL_I2C_disableInterrupt(res_.instance, 0xFFFFFFFFU);
    return;
  }

  if ((status & MSPM0_I2C_ERROR_IRQ_MASK) != 0U ||
      CheckControllerError() != ErrorCode::OK)
  {
    ErrorCode err = ErrorCode::FAILED;
    if ((status & DL_I2C_INTERRUPT_TIMEOUT_A) != 0U)
    {
      err = ErrorCode::TIMEOUT;
    }
    else if ((status & DL_I2C_INTERRUPT_CONTROLLER_NACK) != 0U)
    {
      err = ErrorCode::NO_RESPONSE;
    }
    FinishAsync(true, err);
    return;
  }

  switch (async_state_)
  {
    case AsyncState::TX_DATA:
      if (!async_dma_tx_ && (status & DL_I2C_INTERRUPT_CONTROLLER_TXFIFO_TRIGGER) != 0U)
      {
        (void)FillTxFifoFromSegments();
        if (!HasMoreTxBytes())
        {
          DL_I2C_disableInterrupt(res_.instance,
                                  DL_I2C_INTERRUPT_CONTROLLER_TXFIFO_TRIGGER);
        }
      }
      if ((status & DL_I2C_INTERRUPT_CONTROLLER_STOP) != 0U)
      {
        const bool tx_complete =
            async_dma_tx_ ? (I2C_DMA_CONFIGURED &&
                             DL_DMA_getTransferSize(DMA, I2C_DMA_TX_CHANNEL) == 0U)
                          : !HasMoreTxBytes();
        FinishAsync(true, tx_complete ? ErrorCode::OK : ErrorCode::FAILED);
      }
      break;

    case AsyncState::WRITE_READ_TX:
      if (!async_dma_tx_ && (status & DL_I2C_INTERRUPT_CONTROLLER_TXFIFO_TRIGGER) != 0U)
      {
        (void)FillTxFifoFromSegments();
        if (!HasMoreTxBytes())
        {
          DL_I2C_disableInterrupt(res_.instance,
                                  DL_I2C_INTERRUPT_CONTROLLER_TXFIFO_TRIGGER);
        }
      }
      if ((status & DL_I2C_INTERRUPT_CONTROLLER_TX_DONE) != 0U)
      {
        const bool tx_complete =
            async_dma_tx_ ? (I2C_DMA_CONFIGURED &&
                             DL_DMA_getTransferSize(DMA, I2C_DMA_TX_CHANNEL) == 0U)
                          : !HasMoreTxBytes();
        mspm0_i2c_stop_dma(dma_enabled_, res_.instance);
        if (!tx_complete)
        {
          FinishAsync(true, ErrorCode::FAILED);
          return;
        }
        async_state_ = AsyncState::WRITE_READ_RX;
        StartRxStage(async_slave_addr_, async_rx_ptr_, async_rx_len_, async_dma_rx_);
      }
      break;

    case AsyncState::RX_DATA:
    case AsyncState::WRITE_READ_RX:
      if (async_dma_rx_)
      {
        if ((status & DL_I2C_INTERRUPT_CONTROLLER_EVENT2_DMA_DONE) != 0U)
        {
          async_rx_dma_done_ = true;
        }
        if ((status & DL_I2C_INTERRUPT_CONTROLLER_STOP) != 0U)
        {
          async_rx_stop_seen_ = true;
        }
        if (async_rx_stop_seen_ && async_rx_dma_done_)
        {
          const bool dma_complete =
              !I2C_DMA_CONFIGURED ||
              (DL_DMA_getTransferSize(DMA, I2C_DMA_RX_CHANNEL) == 0U);
          FinishAsync(true, dma_complete ? ErrorCode::OK : ErrorCode::FAILED);
        }
      }
      else
      {
        constexpr uint32_t MAX_RX_FIFO_DRAIN = 16U;
        for (uint32_t i = 0U;
             i < MAX_RX_FIFO_DRAIN && !DL_I2C_isControllerRXFIFOEmpty(res_.instance) &&
             async_rx_received_ < async_rx_len_;
             ++i)
        {
          async_rx_ptr_[async_rx_received_++] =
              DL_I2C_receiveControllerData(res_.instance);
        }
        if ((status & DL_I2C_INTERRUPT_CONTROLLER_STOP) != 0U)
        {
          FinishAsync(true, (async_rx_received_ == async_rx_len_) ? ErrorCode::OK
                                                                  : ErrorCode::FAILED);
        }
      }
      break;

    case AsyncState::IDLE:
    default:
      break;
  }
}

#if defined(I2C0_BASE)
extern "C" void I2C0_IRQHandler(void)  // NOLINT
{
  LibXR::MSPM0I2C::OnInterrupt(0);
}
#endif

#if defined(I2C1_BASE)
extern "C" void I2C1_IRQHandler(void)  // NOLINT
{
  LibXR::MSPM0I2C::OnInterrupt(1);
}
#endif

#if defined(I2C2_BASE)
extern "C" void I2C2_IRQHandler(void)  // NOLINT
{
  LibXR::MSPM0I2C::OnInterrupt(2);
}
#endif

#if defined(I2C3_BASE)
extern "C" void I2C3_IRQHandler(void)  // NOLINT
{
  LibXR::MSPM0I2C::OnInterrupt(3);
}
#endif
