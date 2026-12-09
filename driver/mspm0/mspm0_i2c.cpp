#include "mspm0_i2c.hpp"

#include <ti/driverlib/dl_dma.h>

#include <cstdint>
#include <cstring>

#include "mspm0_dma_shared.hpp"

using namespace LibXR;

namespace
{

constexpr uint32_t MSPM0_I2C_WAIT_IDLE_TIMEOUT = 300000;
constexpr uint32_t MSPM0_I2C_WAIT_BUS_TIMEOUT = 300000;
constexpr uint32_t MSPM0_I2C_WAIT_FIFO_TIMEOUT = 300000;
constexpr uint32_t MSPM0_I2C_POLLING_ATTEMPTS = 2;

constexpr uint16_t MSPM0_I2C_MAX_TRANSFER_SIZE = 0x0FFF;

constexpr uint32_t MSPM0_I2C_ASYNC_TX_IRQ_BASE =
    DL_I2C_INTERRUPT_CONTROLLER_TX_DONE | DL_I2C_INTERRUPT_CONTROLLER_STOP |
    DL_I2C_INTERRUPT_CONTROLLER_NACK | DL_I2C_INTERRUPT_CONTROLLER_ARBITRATION_LOST |
    DL_I2C_INTERRUPT_TIMEOUT_A;

constexpr uint32_t MSPM0_I2C_ASYNC_RX_IRQ_MASK =
    DL_I2C_INTERRUPT_CONTROLLER_RXFIFO_TRIGGER | DL_I2C_INTERRUPT_CONTROLLER_RX_DONE |
    DL_I2C_INTERRUPT_CONTROLLER_STOP | DL_I2C_INTERRUPT_CONTROLLER_NACK |
    DL_I2C_INTERRUPT_CONTROLLER_ARBITRATION_LOST | DL_I2C_INTERRUPT_TIMEOUT_A;

constexpr uint32_t MSPM0_I2C_ASYNC_MEM_ADDR_IRQ_MASK =
    DL_I2C_INTERRUPT_CONTROLLER_TX_DONE | DL_I2C_INTERRUPT_CONTROLLER_NACK |
    DL_I2C_INTERRUPT_CONTROLLER_ARBITRATION_LOST | DL_I2C_INTERRUPT_TIMEOUT_A;

// 两个 DMA 绑定都存在时才启用 DMA；未绑定时保留轮询 I2C。
// Enable DMA only when both channels are bound; otherwise retain polling I2C.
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
// Unused placeholders: no DMA register may be accessed in polling-only mode.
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

void mspm0_i2c_recover_controller(I2C_Regs* instance)
{
  DL_I2C_disableTimeoutA(instance);
  DL_I2C_disableInterrupt(instance, 0xFFFFFFFFU);
  DL_I2C_clearInterruptStatus(instance, 0xFFFFFFFFU);
  DL_I2C_disableControllerReadOnTXEmpty(instance);
  DL_I2C_resetControllerTransfer(instance);
  DL_I2C_enableController(instance);
}

}  // namespace

MSPM0I2C* MSPM0I2C::instance_map_[MAX_I2C_INSTANCES] = {nullptr};

MSPM0I2C::MSPM0I2C(Resources res, RawData stage_buffer, uint32_t dma_enable_min_size,
                   I2C::Configuration config, uint32_t irq_priority)
    : I2C(),
      res_(res),
      stage_buffer_(stage_buffer),
      dma_enable_min_size_(dma_enable_min_size)
{
  REQUIRE(irq_priority >= 1U && irq_priority < (1U << __NVIC_PRIO_BITS));
  ASSERT(res_.instance != nullptr);
  ASSERT(res_.clock_freq > 0);
  ASSERT(res_.index < MAX_I2C_INSTANCES);
  ASSERT(instance_map_[res_.index] == nullptr);
  ASSERT(stage_buffer_.addr_ != nullptr);
  ASSERT(stage_buffer_.size_ > 0);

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

ErrorCode MSPM0I2C::WaitControllerIdle() const
{
  uint32_t timeout = MSPM0_I2C_WAIT_IDLE_TIMEOUT;
  while (timeout-- > 0)
  {
    if ((DL_I2C_getControllerStatus(res_.instance) & DL_I2C_CONTROLLER_STATUS_IDLE) != 0)
    {
      return ErrorCode::OK;
    }
    if (CheckControllerError() != ErrorCode::OK)
    {
      return ErrorCode::FAILED;
    }
  }
  return ErrorCode::BUSY;
}

ErrorCode MSPM0I2C::WaitTransactionDone() const
{
  uint32_t timeout = MSPM0_I2C_WAIT_FIFO_TIMEOUT;
  while (timeout-- > 0)
  {
    if (DL_I2C_getTransactionCount(res_.instance) == 0)
    {
      return ErrorCode::OK;
    }
    if (CheckControllerError() != ErrorCode::OK)
    {
      return ErrorCode::FAILED;
    }
  }
  return ErrorCode::BUSY;
}

ErrorCode MSPM0I2C::WaitBusIdle() const
{
  uint32_t timeout = MSPM0_I2C_WAIT_BUS_TIMEOUT;
  while (timeout-- > 0)
  {
    if ((DL_I2C_getControllerStatus(res_.instance) & DL_I2C_CONTROLLER_STATUS_BUSY_BUS) ==
        0)
    {
      return ErrorCode::OK;
    }
    if (CheckControllerError() != ErrorCode::OK)
    {
      return ErrorCode::FAILED;
    }
  }
  return ErrorCode::BUSY;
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

  if (async_busy_ ||
      (DL_I2C_getControllerStatus(res_.instance) &
       (DL_I2C_CONTROLLER_STATUS_BUSY | DL_I2C_CONTROLLER_STATUS_BUSY_BUS)) != 0U)
  {
    return ErrorCode::BUSY;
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
  dma_enabled_ = USE_DMA;

  DL_I2C_disableController(res_.instance);
  DL_I2C_setClockConfig(res_.instance, &CLOCK_CONFIG);
  DL_I2C_resetControllerTransfer(res_.instance);
  DL_I2C_setTimerPeriod(res_.instance, TIMER_PERIOD);
  DL_I2C_setControllerTXFIFOThreshold(
      res_.instance, USE_DMA ? DL_I2C_TX_FIFO_LEVEL_EMPTY : DL_I2C_TX_FIFO_LEVEL_BYTES_1);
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
    DL_DMA_clearInterruptStatus(DMA, mspm0_i2c_dma_channel_mask(I2C_DMA_TX_CHANNEL) |
                                         mspm0_i2c_dma_channel_mask(I2C_DMA_RX_CHANNEL));
  }

  if (USE_DMA)
  {
    DL_DMA_Config dma_tx_config = MSPM0_I2C_DMA_TX_CONFIG_BASE;
    DL_DMA_Config dma_rx_config = MSPM0_I2C_DMA_RX_CONFIG_BASE;
    dma_tx_config.trigger = dma_tx_trigger;
    dma_rx_config.trigger = dma_rx_trigger;

    DL_I2C_enableDMAEvent(res_.instance, DL_I2C_EVENT_ROUTE_1,
                          DL_I2C_DMA_INTERRUPT_CONTROLLER_TXFIFO_TRIGGER);
    DL_I2C_enableDMAEvent(res_.instance, DL_I2C_EVENT_ROUTE_2,
                          DL_I2C_DMA_INTERRUPT_CONTROLLER_RXFIFO_TRIGGER);
    DL_DMA_initChannel(DMA, I2C_DMA_TX_CHANNEL, &dma_tx_config);
    DL_DMA_initChannel(DMA, I2C_DMA_RX_CHANNEL, &dma_rx_config);
  }

  DL_I2C_enableController(res_.instance);

  return ErrorCode::OK;
}

ErrorCode MSPM0I2C::PollingWrite7(uint16_t addr7, const uint8_t* data, size_t size)
{
  if (size == 0)
  {
    return ErrorCode::OK;
  }
  if (size > MSPM0_I2C_MAX_TRANSFER_SIZE)
  {
    return ErrorCode::SIZE_ERR;
  }

  auto attempt_once = [&]() -> ErrorCode
  {
    ErrorCode ans = WaitControllerIdle();
    if (ans != ErrorCode::OK)
    {
      return ans;
    }

    DL_I2C_clearInterruptStatus(res_.instance, 0xFFFFFFFFU);

    size_t sent =
        DL_I2C_fillControllerTXFIFO(res_.instance, data, static_cast<uint16_t>(size));
    DL_I2C_startControllerTransfer(res_.instance, addr7, DL_I2C_CONTROLLER_DIRECTION_TX,
                                   static_cast<uint16_t>(size));

    while (sent < size)
    {
      uint32_t timeout = MSPM0_I2C_WAIT_FIFO_TIMEOUT;
      while (DL_I2C_getRawInterruptStatus(
                 res_.instance, DL_I2C_INTERRUPT_CONTROLLER_TXFIFO_TRIGGER) == 0U)
      {
        if (CheckControllerError() != ErrorCode::OK)
        {
          return ErrorCode::FAILED;
        }
        if (timeout-- == 0)
        {
          return ErrorCode::BUSY;
        }
      }

      sent += DL_I2C_fillControllerTXFIFO(res_.instance, data + sent,
                                          static_cast<uint16_t>(size - sent));
    }

    ans = WaitBusIdle();
    if (ans != ErrorCode::OK)
    {
      return ans;
    }

    return CheckControllerError();
  };

  ErrorCode last_error = ErrorCode::FAILED;
  for (uint32_t attempt = 0; attempt < MSPM0_I2C_POLLING_ATTEMPTS; ++attempt)
  {
    last_error = attempt_once();
    if (last_error == ErrorCode::OK)
    {
      return ErrorCode::OK;
    }
    mspm0_i2c_recover_controller(res_.instance);
  }

  return last_error;
}

ErrorCode MSPM0I2C::PollingRead7(uint16_t addr7, uint8_t* data, size_t size)
{
  if (size == 0)
  {
    return ErrorCode::OK;
  }
  if (size > MSPM0_I2C_MAX_TRANSFER_SIZE)
  {
    return ErrorCode::SIZE_ERR;
  }

  auto attempt_once = [&]() -> ErrorCode
  {
    ErrorCode ans = WaitControllerIdle();
    if (ans != ErrorCode::OK)
    {
      return ans;
    }

    DL_I2C_clearInterruptStatus(res_.instance, 0xFFFFFFFFU);
    DL_I2C_startControllerTransfer(res_.instance, addr7, DL_I2C_CONTROLLER_DIRECTION_RX,
                                   static_cast<uint16_t>(size));

    size_t received = 0;
    while (received < size)
    {
      uint32_t timeout = MSPM0_I2C_WAIT_FIFO_TIMEOUT;
      while (DL_I2C_isControllerRXFIFOEmpty(res_.instance))
      {
        if (CheckControllerError() != ErrorCode::OK)
        {
          return ErrorCode::FAILED;
        }
        if (timeout-- == 0)
        {
          return ErrorCode::BUSY;
        }
      }

      while (!DL_I2C_isControllerRXFIFOEmpty(res_.instance) && received < size)
      {
        data[received++] = DL_I2C_receiveControllerData(res_.instance);
      }
    }

    ans = WaitBusIdle();
    if (ans != ErrorCode::OK)
    {
      return ans;
    }

    return CheckControllerError();
  };

  ErrorCode last_error = ErrorCode::FAILED;
  for (uint32_t attempt = 0; attempt < MSPM0_I2C_POLLING_ATTEMPTS; ++attempt)
  {
    last_error = attempt_once();
    if (last_error == ErrorCode::OK)
    {
      return ErrorCode::OK;
    }
    mspm0_i2c_recover_controller(res_.instance);
  }

  return last_error;
}

ErrorCode MSPM0I2C::WaitDmaTransferDone(uint8_t channel_id) const
{
  uint32_t timeout = MSPM0_I2C_WAIT_FIFO_TIMEOUT;
  while (DL_DMA_getTransferSize(DMA, channel_id) != 0U)
  {
    if (CheckControllerError() != ErrorCode::OK)
    {
      return ErrorCode::FAILED;
    }
    if (timeout-- == 0U)
    {
      return ErrorCode::BUSY;
    }
  }
  return ErrorCode::OK;
}

ErrorCode MSPM0I2C::DmaWrite7(uint16_t addr7, ConstRawData write_data)
{
  if (write_data.size_ == 0)
  {
    return ErrorCode::OK;
  }
  if (write_data.size_ > MSPM0_I2C_MAX_TRANSFER_SIZE)
  {
    return ErrorCode::SIZE_ERR;
  }

  auto stop_dma = [&]()
  {
    const uint32_t DMA_TX_MASK = mspm0_i2c_dma_channel_mask(I2C_DMA_TX_CHANNEL);
    DL_DMA_disableChannel(DMA, I2C_DMA_TX_CHANNEL);
    DL_DMA_clearInterruptStatus(DMA, DMA_TX_MASK);
  };

  auto attempt_once = [&]() -> ErrorCode
  {
    ErrorCode ans = WaitControllerIdle();
    if (ans != ErrorCode::OK)
    {
      return ans;
    }

    DL_I2C_disableInterrupt(res_.instance, 0xFFFFFFFFU);
    DL_I2C_clearInterruptStatus(res_.instance, 0xFFFFFFFFU);

    const uint32_t DMA_TX_MASK = mspm0_i2c_dma_channel_mask(I2C_DMA_TX_CHANNEL);
    DL_DMA_disableChannel(DMA, I2C_DMA_TX_CHANNEL);
    DL_DMA_clearInterruptStatus(DMA, DMA_TX_MASK);
    DL_DMA_setSrcAddr(
        DMA, I2C_DMA_TX_CHANNEL,
        static_cast<uint32_t>(reinterpret_cast<uintptr_t>(write_data.addr_)));
    DL_DMA_setDestAddr(DMA, I2C_DMA_TX_CHANNEL,
                       static_cast<uint32_t>(
                           reinterpret_cast<uintptr_t>(&res_.instance->MASTER.MTXDATA)));
    DL_DMA_setTransferSize(DMA, I2C_DMA_TX_CHANNEL,
                           static_cast<uint16_t>(write_data.size_));
    DL_DMA_enableChannel(DMA, I2C_DMA_TX_CHANNEL);

    DL_I2C_startControllerTransfer(res_.instance, addr7, DL_I2C_CONTROLLER_DIRECTION_TX,
                                   static_cast<uint16_t>(write_data.size_));

    ans = WaitDmaTransferDone(I2C_DMA_TX_CHANNEL);
    if (ans != ErrorCode::OK)
    {
      stop_dma();
      return ans;
    }

    ans = WaitTransactionDone();
    if (ans != ErrorCode::OK)
    {
      stop_dma();
      return ans;
    }

    ans = WaitBusIdle();
    if (ans != ErrorCode::OK)
    {
      stop_dma();
      return ans;
    }

    stop_dma();
    return CheckControllerError();
  };

  ErrorCode last_error = ErrorCode::FAILED;
  for (uint32_t attempt = 0; attempt < MSPM0_I2C_POLLING_ATTEMPTS; ++attempt)
  {
    last_error = attempt_once();
    if (last_error == ErrorCode::OK)
    {
      return ErrorCode::OK;
    }
    mspm0_i2c_recover_controller(res_.instance);
  }

  return last_error;
}

ErrorCode MSPM0I2C::DmaRead7(uint16_t addr7, RawData read_data)
{
  if (read_data.size_ == 0)
  {
    return ErrorCode::OK;
  }
  if (read_data.size_ > MSPM0_I2C_MAX_TRANSFER_SIZE)
  {
    return ErrorCode::SIZE_ERR;
  }

  auto stop_dma = [&]()
  {
    const uint32_t DMA_RX_MASK = mspm0_i2c_dma_channel_mask(I2C_DMA_RX_CHANNEL);
    DL_DMA_disableChannel(DMA, I2C_DMA_RX_CHANNEL);
    DL_DMA_clearInterruptStatus(DMA, DMA_RX_MASK);
  };

  auto attempt_once = [&]() -> ErrorCode
  {
    ErrorCode ans = WaitControllerIdle();
    if (ans != ErrorCode::OK)
    {
      return ans;
    }

    DL_I2C_disableInterrupt(res_.instance, 0xFFFFFFFFU);
    DL_I2C_clearInterruptStatus(res_.instance, 0xFFFFFFFFU);

    const uint32_t DMA_RX_MASK = mspm0_i2c_dma_channel_mask(I2C_DMA_RX_CHANNEL);
    DL_DMA_disableChannel(DMA, I2C_DMA_RX_CHANNEL);
    DL_DMA_clearInterruptStatus(DMA, DMA_RX_MASK);
    DL_DMA_setSrcAddr(DMA, I2C_DMA_RX_CHANNEL,
                      static_cast<uint32_t>(
                          reinterpret_cast<uintptr_t>(&res_.instance->MASTER.MRXDATA)));
    DL_DMA_setDestAddr(
        DMA, I2C_DMA_RX_CHANNEL,
        static_cast<uint32_t>(reinterpret_cast<uintptr_t>(read_data.addr_)));
    DL_DMA_setTransferSize(DMA, I2C_DMA_RX_CHANNEL,
                           static_cast<uint16_t>(read_data.size_));
    DL_DMA_enableChannel(DMA, I2C_DMA_RX_CHANNEL);

    DL_I2C_startControllerTransfer(res_.instance, addr7, DL_I2C_CONTROLLER_DIRECTION_RX,
                                   static_cast<uint16_t>(read_data.size_));

    ans = WaitDmaTransferDone(I2C_DMA_RX_CHANNEL);
    if (ans != ErrorCode::OK)
    {
      stop_dma();
      return ans;
    }

    ans = WaitTransactionDone();
    if (ans != ErrorCode::OK)
    {
      stop_dma();
      return ans;
    }

    ans = WaitBusIdle();
    if (ans != ErrorCode::OK)
    {
      stop_dma();
      return ans;
    }

    stop_dma();
    return CheckControllerError();
  };

  ErrorCode last_error = ErrorCode::FAILED;
  for (uint32_t attempt = 0; attempt < MSPM0_I2C_POLLING_ATTEMPTS; ++attempt)
  {
    last_error = attempt_once();
    if (last_error == ErrorCode::OK)
    {
      return ErrorCode::OK;
    }
    mspm0_i2c_recover_controller(res_.instance);
  }

  return last_error;
}

ErrorCode MSPM0I2C::Read(uint16_t slave_addr, RawData read_data, Callback callback,
                         bool in_isr)
{
  if (read_data.size_ && !read_data.addr_)
  {
    return ErrorCode::ARG_ERR;
  }

  if (async_busy_)
  {
    return ErrorCode::BUSY;
  }

  if (read_data.size_ == 0)
  {
    callback.Run(in_isr, ErrorCode::OK);
    return ErrorCode::OK;
  }

  if (!mspm0_i2c_is_valid_addr7(slave_addr))
  {
    return ErrorCode::ARG_ERR;
  }

  if (in_isr)
  {
    return StartAsyncRead(slave_addr, static_cast<uint8_t*>(read_data.addr_),
                          read_data.size_, callback);
  }

  const uint16_t ADDR7 = slave_addr;
  ErrorCode ans = ErrorCode::NOT_SUPPORT;
  if (dma_enabled_ && read_data.size_ > dma_enable_min_size_)
  {
    ans = DmaRead7(ADDR7, read_data);
  }
  else
  {
    ans = PollingRead7(ADDR7, static_cast<uint8_t*>(read_data.addr_), read_data.size_);
  }

  if (ans != ErrorCode::OK)
  {
    mspm0_i2c_recover_controller(res_.instance);
  }
  callback.Run(in_isr, ans);
  return ErrorCode::OK;
}

ErrorCode MSPM0I2C::Write(uint16_t slave_addr, ConstRawData write_data, Callback callback,
                          bool in_isr)
{
  if (write_data.size_ && !write_data.addr_)
  {
    return ErrorCode::ARG_ERR;
  }

  if (async_busy_)
  {
    return ErrorCode::BUSY;
  }

  if (write_data.size_ == 0)
  {
    callback.Run(in_isr, ErrorCode::OK);
    return ErrorCode::OK;
  }

  if (!mspm0_i2c_is_valid_addr7(slave_addr))
  {
    return ErrorCode::ARG_ERR;
  }

  if (in_isr)
  {
    return StartAsyncWrite(slave_addr, static_cast<const uint8_t*>(write_data.addr_),
                           write_data.size_, callback);
  }

  const uint16_t ADDR7 = slave_addr;
  ErrorCode ans = ErrorCode::NOT_SUPPORT;
  if (dma_enabled_ && write_data.size_ > dma_enable_min_size_)
  {
    ans = DmaWrite7(ADDR7, write_data);
  }
  else
  {
    ans = PollingWrite7(ADDR7, static_cast<const uint8_t*>(write_data.addr_),
                        write_data.size_);
  }

  if (ans != ErrorCode::OK)
  {
    mspm0_i2c_recover_controller(res_.instance);
  }
  callback.Run(in_isr, ans);
  return ErrorCode::OK;
}

ErrorCode MSPM0I2C::MemWrite(uint16_t slave_addr, uint16_t mem_addr,
                             ConstRawData write_data, Callback callback,
                             MemAddrLength mem_addr_size, bool in_isr)
{
  if (mem_addr_size != MemAddrLength::BYTE_8 && mem_addr_size != MemAddrLength::BYTE_16)
  {
    return ErrorCode::ARG_ERR;
  }

  if (write_data.size_ && !write_data.addr_)
  {
    return ErrorCode::ARG_ERR;
  }

  if (async_busy_)
  {
    return ErrorCode::BUSY;
  }

  if (!mspm0_i2c_is_valid_addr7(slave_addr))
  {
    return ErrorCode::ARG_ERR;
  }
  const size_t ADDR_SIZE = (mem_addr_size == MemAddrLength::BYTE_8) ? 1 : 2;
  const size_t TOTAL_SIZE = ADDR_SIZE + write_data.size_;
  if (TOTAL_SIZE > MSPM0_I2C_MAX_TRANSFER_SIZE)
  {
    return ErrorCode::SIZE_ERR;
  }
  if (TOTAL_SIZE > stage_buffer_.size_)
  {
    return ErrorCode::SIZE_ERR;
  }

  auto* tx = static_cast<uint8_t*>(stage_buffer_.addr_);
  if (ADDR_SIZE == 1)
  {
    tx[0] = static_cast<uint8_t>(mem_addr & 0xFF);
  }
  else
  {
    tx[0] = static_cast<uint8_t>((mem_addr >> 8) & 0xFF);
    tx[1] = static_cast<uint8_t>(mem_addr & 0xFF);
  }
  if (write_data.size_ > 0)
  {
    memcpy(tx + ADDR_SIZE, write_data.addr_, write_data.size_);
  }

  return Write(slave_addr, ConstRawData(tx, TOTAL_SIZE), callback, in_isr);
}

ErrorCode MSPM0I2C::MemRead(uint16_t slave_addr, uint16_t mem_addr, RawData read_data,
                            Callback callback, MemAddrLength mem_addr_size, bool in_isr)
{
  if (mem_addr_size != MemAddrLength::BYTE_8 && mem_addr_size != MemAddrLength::BYTE_16)
  {
    return ErrorCode::ARG_ERR;
  }

  if (read_data.size_ && !read_data.addr_)
  {
    return ErrorCode::ARG_ERR;
  }

  if (async_busy_)
  {
    return ErrorCode::BUSY;
  }

  if (read_data.size_ > MSPM0_I2C_MAX_TRANSFER_SIZE)
  {
    return ErrorCode::SIZE_ERR;
  }
  if (read_data.size_ == 0)
  {
    callback.Run(in_isr, ErrorCode::OK);
    return ErrorCode::OK;
  }

  if (!mspm0_i2c_is_valid_addr7(slave_addr))
  {
    return ErrorCode::ARG_ERR;
  }

  const uint16_t ADDR7 = slave_addr;
  const size_t ADDR_SIZE = (mem_addr_size == MemAddrLength::BYTE_8) ? 1 : 2;
  auto* addr_bytes = static_cast<uint8_t*>(stage_buffer_.addr_);
  if (stage_buffer_.size_ < ADDR_SIZE)
  {
    return ErrorCode::SIZE_ERR;
  }

  if (ADDR_SIZE == 1)
  {
    addr_bytes[0] = static_cast<uint8_t>(mem_addr & 0xFF);
  }
  else
  {
    addr_bytes[0] = static_cast<uint8_t>((mem_addr >> 8) & 0xFF);
    addr_bytes[1] = static_cast<uint8_t>(mem_addr & 0xFF);
  }

  if (in_isr)
  {
    return StartAsyncMemRead(ADDR7, addr_bytes, ADDR_SIZE,
                             static_cast<uint8_t*>(read_data.addr_), read_data.size_,
                             callback);
  }

  auto finalize = [&](ErrorCode code)
  {
    if (code != ErrorCode::OK)
    {
      mspm0_i2c_recover_controller(res_.instance);
    }
    callback.Run(in_isr, code);
    return ErrorCode::OK;
  };

  auto try_repeated_start = [&]() -> ErrorCode
  {
    ErrorCode ans = WaitControllerIdle();
    if (ans != ErrorCode::OK)
    {
      return ans;
    }

    DL_I2C_clearInterruptStatus(res_.instance, 0xFFFFFFFFU);

    const uint16_t ADDR_SENT = DL_I2C_fillControllerTXFIFO(
        res_.instance, addr_bytes, static_cast<uint16_t>(ADDR_SIZE));
    if (ADDR_SENT != ADDR_SIZE)
    {
      return ErrorCode::FAILED;
    }

    DL_I2C_startControllerTransferAdvanced(
        res_.instance, ADDR7, DL_I2C_CONTROLLER_DIRECTION_TX,
        static_cast<uint16_t>(ADDR_SIZE), DL_I2C_CONTROLLER_START_ENABLE,
        DL_I2C_CONTROLLER_STOP_DISABLE, DL_I2C_CONTROLLER_ACK_ENABLE);

    uint32_t tx_done_timeout = MSPM0_I2C_WAIT_FIFO_TIMEOUT;
    while (DL_I2C_getRawInterruptStatus(res_.instance,
                                        DL_I2C_INTERRUPT_CONTROLLER_TX_DONE) == 0U)
    {
      if (CheckControllerError() != ErrorCode::OK)
      {
        return ErrorCode::FAILED;
      }
      if (tx_done_timeout-- == 0U)
      {
        return ErrorCode::BUSY;
      }
    }
    DL_I2C_clearInterruptStatus(res_.instance, DL_I2C_INTERRUPT_CONTROLLER_TX_DONE);

    if (CheckControllerError() != ErrorCode::OK)
    {
      return ErrorCode::FAILED;
    }

    DL_I2C_startControllerTransferAdvanced(
        res_.instance, ADDR7, DL_I2C_CONTROLLER_DIRECTION_RX,
        static_cast<uint16_t>(read_data.size_), DL_I2C_CONTROLLER_START_ENABLE,
        DL_I2C_CONTROLLER_STOP_ENABLE, DL_I2C_CONTROLLER_ACK_DISABLE);

    size_t received = 0;
    auto* read_ptr = static_cast<uint8_t*>(read_data.addr_);
    while (received < read_data.size_)
    {
      uint32_t timeout = MSPM0_I2C_WAIT_FIFO_TIMEOUT;
      while (DL_I2C_isControllerRXFIFOEmpty(res_.instance))
      {
        if (CheckControllerError() != ErrorCode::OK)
        {
          return ErrorCode::FAILED;
        }
        if (timeout-- == 0)
        {
          return ErrorCode::BUSY;
        }
      }

      while (!DL_I2C_isControllerRXFIFOEmpty(res_.instance) && received < read_data.size_)
      {
        read_ptr[received++] = DL_I2C_receiveControllerData(res_.instance);
      }
    }

    uint32_t rx_done_timeout = MSPM0_I2C_WAIT_FIFO_TIMEOUT;
    while (DL_I2C_getRawInterruptStatus(res_.instance,
                                        DL_I2C_INTERRUPT_CONTROLLER_RX_DONE) == 0U)
    {
      if (CheckControllerError() != ErrorCode::OK)
      {
        return ErrorCode::FAILED;
      }
      if (rx_done_timeout-- == 0U)
      {
        return ErrorCode::BUSY;
      }
    }
    DL_I2C_clearInterruptStatus(res_.instance, DL_I2C_INTERRUPT_CONTROLLER_RX_DONE);

    ans = WaitBusIdle();
    if (ans != ErrorCode::OK)
    {
      return ans;
    }

    return CheckControllerError();
  };

  return finalize(try_repeated_start());
}

ErrorCode MSPM0I2C::StartAsyncWrite(uint16_t addr7, const uint8_t* data, size_t size,
                                    Callback callback)
{
  if (size > MSPM0_I2C_MAX_TRANSFER_SIZE)
  {
    return ErrorCode::SIZE_ERR;
  }
  if ((DL_I2C_getControllerStatus(res_.instance) &
       (DL_I2C_CONTROLLER_STATUS_BUSY | DL_I2C_CONTROLLER_STATUS_BUSY_BUS)) != 0U)
  {
    return ErrorCode::BUSY;
  }

  DL_I2C_disableInterrupt(res_.instance, 0xFFFFFFFFU);
  DL_I2C_clearInterruptStatus(res_.instance, 0xFFFFFFFFU);

  async_slave_addr_ = addr7;
  async_tx_ptr_ = data;
  async_tx_len_ = size;
  async_tx_sent_ =
      DL_I2C_fillControllerTXFIFO(res_.instance, data, static_cast<uint16_t>(size));
  async_rx_ptr_ = nullptr;
  async_rx_len_ = 0U;
  async_rx_received_ = 0U;
  completion_ = callback;
  async_state_ = AsyncState::TX_DATA;
  async_busy_ = true;

  uint32_t irq_mask = MSPM0_I2C_ASYNC_TX_IRQ_BASE;
  if (async_tx_sent_ < async_tx_len_)
  {
    irq_mask |= DL_I2C_INTERRUPT_CONTROLLER_TXFIFO_TRIGGER;
  }
  DL_I2C_setTimeoutACount(res_.instance, 0xFFU);
  DL_I2C_enableTimeoutA(res_.instance);
  NVIC_ClearPendingIRQ(res_.irqn);
  DL_I2C_enableInterrupt(res_.instance, irq_mask);
  DL_I2C_startControllerTransfer(res_.instance, addr7, DL_I2C_CONTROLLER_DIRECTION_TX,
                                 static_cast<uint16_t>(size));
  return ErrorCode::OK;
}

ErrorCode MSPM0I2C::StartAsyncRead(uint16_t addr7, uint8_t* data, size_t size,
                                   Callback callback)
{
  if (size > MSPM0_I2C_MAX_TRANSFER_SIZE)
  {
    return ErrorCode::SIZE_ERR;
  }
  if ((DL_I2C_getControllerStatus(res_.instance) &
       (DL_I2C_CONTROLLER_STATUS_BUSY | DL_I2C_CONTROLLER_STATUS_BUSY_BUS)) != 0U)
  {
    return ErrorCode::BUSY;
  }

  DL_I2C_disableInterrupt(res_.instance, 0xFFFFFFFFU);
  DL_I2C_clearInterruptStatus(res_.instance, 0xFFFFFFFFU);
  while (!DL_I2C_isControllerRXFIFOEmpty(res_.instance))
  {
    (void)DL_I2C_receiveControllerData(res_.instance);
  }

  async_slave_addr_ = addr7;
  async_tx_ptr_ = nullptr;
  async_tx_len_ = 0U;
  async_tx_sent_ = 0U;
  async_rx_ptr_ = data;
  async_rx_len_ = size;
  async_rx_received_ = 0U;
  completion_ = callback;
  async_state_ = AsyncState::RX_DATA;
  async_busy_ = true;

  DL_I2C_setTimeoutACount(res_.instance, 0xFFU);
  DL_I2C_enableTimeoutA(res_.instance);
  NVIC_ClearPendingIRQ(res_.irqn);
  DL_I2C_enableInterrupt(res_.instance, MSPM0_I2C_ASYNC_RX_IRQ_MASK);
  DL_I2C_startControllerTransfer(res_.instance, addr7, DL_I2C_CONTROLLER_DIRECTION_RX,
                                 static_cast<uint16_t>(size));
  return ErrorCode::OK;
}

ErrorCode MSPM0I2C::StartAsyncMemRead(uint16_t addr7, const uint8_t* addr_bytes,
                                      size_t addr_size, uint8_t* rx_data, size_t rx_size,
                                      Callback callback)
{
  if ((DL_I2C_getControllerStatus(res_.instance) &
       (DL_I2C_CONTROLLER_STATUS_BUSY | DL_I2C_CONTROLLER_STATUS_BUSY_BUS)) != 0U)
  {
    return ErrorCode::BUSY;
  }

  DL_I2C_disableInterrupt(res_.instance, 0xFFFFFFFFU);
  DL_I2C_clearInterruptStatus(res_.instance, 0xFFFFFFFFU);

  const uint16_t addr_sent = DL_I2C_fillControllerTXFIFO(
      res_.instance, addr_bytes, static_cast<uint16_t>(addr_size));
  if (addr_sent != addr_size)
  {
    mspm0_i2c_recover_controller(res_.instance);
    return ErrorCode::FAILED;
  }

  async_slave_addr_ = addr7;
  async_tx_ptr_ = nullptr;
  async_tx_len_ = 0U;
  async_tx_sent_ = 0U;
  async_rx_ptr_ = rx_data;
  async_rx_len_ = rx_size;
  async_rx_received_ = 0U;
  completion_ = callback;
  async_state_ = AsyncState::MEM_READ_ADDR;
  async_busy_ = true;

  DL_I2C_setTimeoutACount(res_.instance, 0xFFU);
  DL_I2C_enableTimeoutA(res_.instance);
  NVIC_ClearPendingIRQ(res_.irqn);
  DL_I2C_enableInterrupt(res_.instance, MSPM0_I2C_ASYNC_MEM_ADDR_IRQ_MASK);
  DL_I2C_startControllerTransferAdvanced(
      res_.instance, addr7, DL_I2C_CONTROLLER_DIRECTION_TX,
      static_cast<uint16_t>(addr_size), DL_I2C_CONTROLLER_START_ENABLE,
      DL_I2C_CONTROLLER_STOP_DISABLE, DL_I2C_CONTROLLER_ACK_ENABLE);
  return ErrorCode::OK;
}

void MSPM0I2C::FinishAsync(bool in_isr, ErrorCode result)
{
  DL_I2C_disableTimeoutA(res_.instance);
  auto callback = completion_;
  completion_ = {};
  async_state_ = AsyncState::IDLE;
  async_tx_ptr_ = nullptr;
  async_tx_len_ = 0U;
  async_tx_sent_ = 0U;
  async_rx_ptr_ = nullptr;
  async_rx_len_ = 0U;
  async_rx_received_ = 0U;
  async_busy_ = false;
  callback.Run(in_isr, result);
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

  if ((status &
       (DL_I2C_INTERRUPT_CONTROLLER_NACK | DL_I2C_INTERRUPT_CONTROLLER_ARBITRATION_LOST |
        DL_I2C_INTERRUPT_TIMEOUT_A)) != 0U ||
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
    mspm0_i2c_recover_controller(res_.instance);
    FinishAsync(true, err);
    return;
  }

  switch (async_state_)
  {
    case AsyncState::TX_DATA:
      if ((status & DL_I2C_INTERRUPT_CONTROLLER_TXFIFO_TRIGGER) != 0U)
      {
        if (async_tx_sent_ < async_tx_len_)
        {
          async_tx_sent_ += DL_I2C_fillControllerTXFIFO(
              res_.instance, async_tx_ptr_ + async_tx_sent_,
              static_cast<uint16_t>(async_tx_len_ - async_tx_sent_));
        }
        if (async_tx_sent_ >= async_tx_len_)
        {
          DL_I2C_disableInterrupt(res_.instance,
                                  DL_I2C_INTERRUPT_CONTROLLER_TXFIFO_TRIGGER);
        }
      }
      if ((status & DL_I2C_INTERRUPT_CONTROLLER_STOP) != 0U)
      {
        const ErrorCode err =
            (async_tx_sent_ >= async_tx_len_) ? ErrorCode::OK : ErrorCode::FAILED;
        if (err != ErrorCode::OK)
        {
          mspm0_i2c_recover_controller(res_.instance);
        }
        else
        {
          DL_I2C_disableInterrupt(res_.instance, 0xFFFFFFFFU);
        }
        FinishAsync(true, err);
      }
      break;

    case AsyncState::MEM_READ_ADDR:
      if ((status & DL_I2C_INTERRUPT_CONTROLLER_TX_DONE) != 0U)
      {
        while (!DL_I2C_isControllerRXFIFOEmpty(res_.instance))
        {
          (void)DL_I2C_receiveControllerData(res_.instance);
        }
        async_state_ = AsyncState::MEM_READ_DATA;
        async_rx_received_ = 0U;
        DL_I2C_disableInterrupt(res_.instance, 0xFFFFFFFFU);
        DL_I2C_clearInterruptStatus(res_.instance, 0xFFFFFFFFU);
        DL_I2C_enableInterrupt(res_.instance, MSPM0_I2C_ASYNC_RX_IRQ_MASK);
        DL_I2C_startControllerTransferAdvanced(
            res_.instance, async_slave_addr_, DL_I2C_CONTROLLER_DIRECTION_RX,
            static_cast<uint16_t>(async_rx_len_), DL_I2C_CONTROLLER_START_ENABLE,
            DL_I2C_CONTROLLER_STOP_ENABLE, DL_I2C_CONTROLLER_ACK_DISABLE);
      }
      break;

    case AsyncState::RX_DATA:
    case AsyncState::MEM_READ_DATA:
      while (!DL_I2C_isControllerRXFIFOEmpty(res_.instance) &&
             async_rx_received_ < async_rx_len_)
      {
        async_rx_ptr_[async_rx_received_++] = DL_I2C_receiveControllerData(res_.instance);
      }
      if ((status & DL_I2C_INTERRUPT_CONTROLLER_STOP) != 0U)
      {
        const ErrorCode err =
            (async_rx_received_ == async_rx_len_) ? ErrorCode::OK : ErrorCode::FAILED;
        if (err != ErrorCode::OK)
        {
          mspm0_i2c_recover_controller(res_.instance);
        }
        else
        {
          DL_I2C_disableInterrupt(res_.instance, 0xFFFFFFFFU);
        }
        FinishAsync(true, err);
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
