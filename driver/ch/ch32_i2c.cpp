// NOLINTBEGIN(cppcoreguidelines-pro-type-cstyle-cast,performance-no-int-to-ptr)
// ch32_i2c.cpp
#include "ch32_i2c.hpp"

#include <atomic>
#include <cstring>

#include "ch32_dma.hpp"
#include "ch32_gpio.hpp"
#include "ch32_interrupt_guard.h"
#include "libxr_mem.hpp"

using namespace LibXR;

CH32I2C* CH32I2C::map_[CH32_I2C_NUMBER] = {nullptr};

namespace
{

constexpr uint32_t CH32_I2C_ERROR_FLAGS =
    ((I2C_FLAG_BERR & 0xFFFFu) | (I2C_FLAG_ARLO & 0xFFFFu) | (I2C_FLAG_AF & 0xFFFFu) |
     (I2C_FLAG_OVR & 0xFFFFu) | (I2C_FLAG_PECERR & 0xFFFFu) |
     (I2C_FLAG_TIMEOUT & 0xFFFFu) | (I2C_FLAG_SMBALERT & 0xFFFFu));
constexpr uint32_t MIN_ASYNC_TIMEOUT_MS = 20U;

uint32_t ComputeAsyncTimeoutMs(uint32_t wire_bytes, uint32_t scl_hz)
{
  const uint64_t rate = (scl_hz == 0U) ? 100000ULL : static_cast<uint64_t>(scl_hz);
  const uint64_t transfer_ms =
      (9000ULL * static_cast<uint64_t>(wire_bytes) + rate - 1ULL) / rate;
  const uint64_t total_ms = transfer_ms + static_cast<uint64_t>(MIN_ASYNC_TIMEOUT_MS);
  return static_cast<uint32_t>(
      total_ms > static_cast<uint64_t>(DriverAsyncCondition::MAX_WAIT_MS)
          ? DriverAsyncCondition::MAX_WAIT_MS
          : total_ms);
}

uint32_t ReadNowMs()
{
  return Timebase::IsReady() ? static_cast<uint32_t>(Timebase::GetMilliseconds()) : 0U;
}

}  // namespace

static inline void Ch32I2CEnableClocks(ch32_i2c_id_t id, bool enable_dma)
{
  RCC_APB1PeriphClockCmd(CH32_I2C_RCC_PERIPH_MAP[id], ENABLE);
  if (enable_dma)
  {
    RCC_AHBPeriphClockCmd(CH32_I2C_RCC_PERIPH_MAP_DMA[id], ENABLE);
  }
}

CH32I2C::CH32I2C(ch32_i2c_id_t id, RawData dma_buff, GPIO_TypeDef* scl_port,
                 uint16_t scl_pin, GPIO_TypeDef* sda_port, uint16_t sda_pin,
                 uint32_t pin_remap, uint32_t default_clock_hz, bool ten_bit_addr,
                 std::optional<uint8_t> irq_priority, bool enable_dma)
    : I2C(),
      instance_(ch32_i2c_get_instance_id(id)),
      dma_rx_channel_(enable_dma ? CH32_I2C_RX_DMA_CHANNEL_MAP[id] : nullptr),
      dma_tx_channel_(enable_dma ? CH32_I2C_TX_DMA_CHANNEL_MAP[id] : nullptr),
      id_(id),
      enable_dma_(enable_dma),
      dma_buff_(dma_buff),
      scl_port_(scl_port),
      scl_pin_(scl_pin),
      sda_port_(sda_port),
      sda_pin_(sda_pin),
      ten_bit_addr_(ten_bit_addr),
      async_timeout_cond_(OnTimeoutCheck, OnTimeoutDone, this)
{
  ASSERT(instance_ != nullptr);
  if (enable_dma_)
  {
    ASSERT(dma_buff_.addr_ != nullptr && dma_buff_.size_ > 0);
  }

  map_[id_] = this;

  // Clock configuration.
  Ch32I2CEnableClocks(id_, enable_dma_);

  // GPIO configuration (I2C alternate-function open-drain).
  {
    GPIO_InitTypeDef gpio = {};
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode = GPIO_Mode_AF_OD;

    RCC_APB2PeriphClockCmd(ch32_get_gpio_periph(scl_port_), ENABLE);
    RCC_APB2PeriphClockCmd(ch32_get_gpio_periph(sda_port_), ENABLE);

    GPIO_SetBits(scl_port_, scl_pin_);
    GPIO_SetBits(sda_port_, sda_pin_);

    gpio.GPIO_Pin = scl_pin_;
    GPIO_Init(scl_port_, &gpio);

    gpio.GPIO_Pin = sda_pin_;
    GPIO_Init(sda_port_, &gpio);

    if (pin_remap != 0)
    {
      RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);
      GPIO_PinRemapConfig(pin_remap, ENABLE);
    }
  }

  if (enable_dma_)
  {
    // RX
    {
      ch32_dma_callback_t cb = [](void* arg)
      { reinterpret_cast<CH32I2C*>(arg)->RxDmaIRQHandler(); };
      ch32_dma_register_callback(ch32_dma_get_id(dma_rx_channel_), cb, this);

      DMA_InitTypeDef di = {};
      DMA_DeInit(dma_rx_channel_);
      di.DMA_PeripheralBaseAddr = (uint32_t)&instance_->DATAR;
      di.DMA_MemoryBaseAddr = (uint32_t)dma_buff_.addr_;
      di.DMA_DIR = DMA_DIR_PeripheralSRC;
      di.DMA_BufferSize = 0;
      di.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
      di.DMA_MemoryInc = DMA_MemoryInc_Enable;
      di.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
      di.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;
      di.DMA_Mode = DMA_Mode_Normal;
      di.DMA_Priority = DMA_Priority_High;
      di.DMA_M2M = DMA_M2M_Disable;
      DMA_Init(dma_rx_channel_, &di);
      DMA_ITConfig(dma_rx_channel_, DMA_IT_TC, ENABLE);
      const IRQn_Type RX_DMA_IRQ = CH32_DMA_IRQ_MAP[ch32_dma_get_id(dma_rx_channel_)];
      if (irq_priority.has_value())
      {
        NVIC_SetPriority(RX_DMA_IRQ, *irq_priority);
      }
      NVIC_EnableIRQ(RX_DMA_IRQ);
    }

    // TX
    {
      ch32_dma_callback_t cb = [](void* arg)
      { reinterpret_cast<CH32I2C*>(arg)->TxDmaIRQHandler(); };
      ch32_dma_register_callback(ch32_dma_get_id(dma_tx_channel_), cb, this);

      DMA_InitTypeDef di = {};
      DMA_DeInit(dma_tx_channel_);
      di.DMA_PeripheralBaseAddr = (uint32_t)&instance_->DATAR;
      di.DMA_MemoryBaseAddr = (uint32_t)dma_buff_.addr_;
      di.DMA_DIR = DMA_DIR_PeripheralDST;
      di.DMA_BufferSize = 0;
      di.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
      di.DMA_MemoryInc = DMA_MemoryInc_Enable;
      di.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
      di.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;
      di.DMA_Mode = DMA_Mode_Normal;
      di.DMA_Priority = DMA_Priority_VeryHigh;
      di.DMA_M2M = DMA_M2M_Disable;
      DMA_Init(dma_tx_channel_, &di);
      DMA_ITConfig(dma_tx_channel_, DMA_IT_TC, ENABLE);
      const IRQn_Type TX_DMA_IRQ = CH32_DMA_IRQ_MAP[ch32_dma_get_id(dma_tx_channel_)];
      if (irq_priority.has_value())
      {
        NVIC_SetPriority(TX_DMA_IRQ, *irq_priority);
      }
      NVIC_EnableIRQ(TX_DMA_IRQ);
    }
  }

  // I2C error & event interrupts for asynchronous transfer state machine and abort.
  I2C_ITConfig(instance_, static_cast<uint16_t>(I2C_IT_EVT | I2C_IT_BUF), DISABLE);
  I2C_ITConfig(instance_, I2C_IT_ERR, ENABLE);
  const IRQn_Type EV_IRQ = CH32_I2C_EV_IRQ_MAP[id_];
  const IRQn_Type ERR_IRQ = CH32_I2C_ER_IRQ_MAP[id_];
  if (irq_priority.has_value())
  {
    NVIC_SetPriority(EV_IRQ, *irq_priority);
    NVIC_SetPriority(ERR_IRQ, *irq_priority);
  }
  NVIC_EnableIRQ(EV_IRQ);
  NVIC_EnableIRQ(ERR_IRQ);

  // Default runtime parameters.
  cfg_.clock_speed = default_clock_hz;
  (void)SetConfig(cfg_);
}

ErrorCode CH32I2C::SetConfig(Configuration config)
{
  if (instance_ == nullptr || config.clock_speed == 0U)
  {
    return ErrorCode::ARG_ERR;
  }
  if (config.clock_speed > 400000U)
  {
    return ErrorCode::NOT_SUPPORT;
  }
  if (recovering_ || Busy() || I2C_GetFlagStatus(instance_, I2C_FLAG_BUSY) != RESET)
  {
    return ErrorCode::BUSY;
  }

  RCC_ClocksTypeDef clocks{};
  RCC_GetClocksFreq(&clocks);
  const uint64_t denominator =
      uint64_t(config.clock_speed) * (config.clock_speed <= 100000U ? 2U : 3U);
  // CKCFGR.CCR is 12 bits; the SDK otherwise silently truncates low-rate dividers.
  if (clocks.PCLK1_Frequency == 0U ||
      (uint64_t(clocks.PCLK1_Frequency) + denominator - 1U) / denominator > 0x0FFFU)
  {
    return ErrorCode::NOT_SUPPORT;
  }

  ApplyConfig(config);
  cfg_ = config;
  return ErrorCode::OK;
}

void CH32I2C::ApplyConfig(Configuration config)
{
  I2C_Cmd(instance_, DISABLE);
  I2C_DeInit(instance_);

  I2C_InitTypeDef init = {};
  init.I2C_ClockSpeed = config.clock_speed;
  init.I2C_Mode = I2C_Mode_I2C;
  init.I2C_DutyCycle = I2C_DutyCycle_2;
  init.I2C_OwnAddress1 = 0;
  init.I2C_Ack = I2C_Ack_Enable;
  init.I2C_AcknowledgedAddress =
      ten_bit_addr_ ? I2C_AcknowledgedAddress_10bit : I2C_AcknowledgedAddress_7bit;

  I2C_Init(instance_, &init);
  I2C_Cmd(instance_, ENABLE);

  // 默认 ACK/NACK 状态
  I2C_AcknowledgeConfig(instance_, ENABLE);
  I2C_NACKPositionConfig(instance_, I2C_NACKPosition_Current);
  // I2C_DeInit resets CTLR2, including the asynchronous error interrupt.
  I2C_ITConfig(instance_, I2C_IT_ERR, ENABLE);
}

bool CH32I2C::WaitFlag(uint32_t flag, FlagStatus st, uint32_t timeout_us)
{
  const uint64_t START = static_cast<uint64_t>(Timebase::GetMicroseconds());
  while ((static_cast<uint64_t>(Timebase::GetMicroseconds()) - START) < timeout_us)
  {
    if ((flag != I2C_FLAG_BUSY) && ((instance_->STAR1 & CH32_I2C_ERROR_FLAGS) != 0u))
    {
      return false;
    }
    if (I2C_GetFlagStatus(instance_, flag) == st)
    {
      return true;
    }
  }
  return false;
}

void CH32I2C::ClearAddrFlag()
{
  volatile uint16_t tmp1 = instance_->STAR1;
  volatile uint16_t tmp2 = instance_->STAR2;
  (void)tmp1;
  (void)tmp2;
}

void CH32I2C::StartTxDma(uint32_t len)
{
  dma_tx_channel_->MADDR = reinterpret_cast<uint32_t>(dma_buff_.addr_);
  dma_tx_channel_->CNTR = len;

  I2C_DMACmd(instance_, ENABLE);
  DMA_Cmd(dma_tx_channel_, ENABLE);
}

void CH32I2C::StartRxDma(uint32_t len)
{
  // DMA 接收需保持 ACK 使能
  I2C_AcknowledgeConfig(instance_, ENABLE);
  I2C_NACKPositionConfig(instance_, I2C_NACKPosition_Current);

  dma_rx_channel_->MADDR = reinterpret_cast<uint32_t>(dma_buff_.addr_);
  dma_rx_channel_->CNTR = len;

  I2C_DMALastTransferCmd(instance_, ENABLE);
  I2C_DMACmd(instance_, ENABLE);
  DMA_Cmd(dma_rx_channel_, ENABLE);
}

uint32_t CH32I2C::NextAsyncGenerationLocked()
{
  do
  {
    ++async_generation_;
  } while (async_generation_ == 0U || async_generation_ == watchdog_armed_gen_ ||
           async_generation_ == watchdog_timeout_gen_);
  return async_generation_;
}

void CH32I2C::ArmAsyncWatchdogLocked(uint32_t transfer_gen, uint32_t timeout_ms)
{
  watchdog_running_gen_ = transfer_gen;
  watchdog_budget_ms_ = timeout_ms;
  watchdog_start_ms_ = ReadNowMs();
  if (watchdog_armed_gen_ == 0U)
  {
    if (async_timeout_cond_.Start(0U, timeout_ms) == ErrorCode::OK)
    {
      watchdog_armed_gen_ = transfer_gen;
    }
  }
}

void CH32I2C::DisarmAsyncWatchdogLocked()
{
  watchdog_running_gen_ = 0U;
  watchdog_timeout_gen_ = 0U;
}

bool CH32I2C::OnTimeoutCheck(void* arg)
{
  auto* self = static_cast<CH32I2C*>(arg);
  if (self == nullptr)
  {
    return true;
  }
  Ch32IrqGuard irq_guard;
  return self->watchdog_running_gen_ == 0U ||
         self->watchdog_running_gen_ != self->watchdog_armed_gen_;
}

void CH32I2C::OnTimeoutDone(void* arg, ErrorCode result)
{
  auto* self = static_cast<CH32I2C*>(arg);
  if (self == nullptr)
  {
    return;
  }

  bool pend_irq = false;
  IRQn_Type target_irq = CH32_I2C_ER_IRQ_MAP[self->id_];
  {
    Ch32IrqGuard irq_guard;
    const uint32_t finished_gen = self->watchdog_armed_gen_;
    self->watchdog_armed_gen_ = 0U;

    if (result == ErrorCode::TIMEOUT && finished_gen != 0U &&
        self->watchdog_running_gen_ == finished_gen)
    {
      self->watchdog_timeout_gen_ = finished_gen;
      pend_irq = true;
    }
    else if (self->watchdog_running_gen_ != 0U)
    {
      const uint32_t elapsed_ms = ReadNowMs() - self->watchdog_start_ms_;
      if (elapsed_ms >= self->watchdog_budget_ms_)
      {
        self->watchdog_timeout_gen_ = self->watchdog_running_gen_;
        pend_irq = true;
      }
      else
      {
        const uint32_t rem = self->watchdog_budget_ms_ - elapsed_ms;
        if (self->async_timeout_cond_.Start(0U, rem) == ErrorCode::OK)
        {
          self->watchdog_armed_gen_ = self->watchdog_running_gen_;
        }
        else
        {
          self->watchdog_timeout_gen_ = self->watchdog_running_gen_;
          pend_irq = true;
        }
      }
    }
  }

  if (pend_irq)
  {
    std::atomic_signal_fence(std::memory_order_seq_cst);
#if defined(__riscv)
    __asm volatile("fence iorw, iorw" ::: "memory");
#endif
    NVIC_SetPendingIRQ(target_irq);
  }
}

void CH32I2C::RecoverAfterImmediateFailure(bool in_isr)
{
  {
    Ch32IrqGuard irq_guard;
    DisarmAsyncWatchdogLocked();
    recovering_ = true;
  }
  I2C_ITConfig(instance_, static_cast<uint16_t>(I2C_IT_EVT | I2C_IT_BUF | I2C_IT_ERR),
               DISABLE);
  if (enable_dma_)
  {
    I2C_DMACmd(instance_, DISABLE);
    I2C_DMALastTransferCmd(instance_, DISABLE);
    DMA_Cmd(dma_tx_channel_, DISABLE);
    DMA_Cmd(dma_rx_channel_, DISABLE);
    dma_tx_channel_->CNTR = 0;
    dma_rx_channel_->CNTR = 0;

    DMA_ClearITPendingBit(CH32_I2C_TX_DMA_IT_MAP[id_]);
    DMA_ClearITPendingBit(CH32_I2C_RX_DMA_IT_MAP[id_]);
  }

  const uint32_t err_its[] = {I2C_IT_BERR,   I2C_IT_ARLO,    I2C_IT_AF,      I2C_IT_OVR,
                              I2C_IT_PECERR, I2C_IT_TIMEOUT, I2C_IT_SMBALERT};
  for (uint32_t it : err_its)
  {
    I2C_ClearITPendingBit(instance_, it);
  }

  if (I2C_GetFlagStatus(instance_, I2C_FLAG_BUSY) != RESET)
  {
    if (in_isr)
    {
      // Never spin waiting on BUSY inside ISR; reinitialize the peripheral directly.
      ApplyConfig(cfg_);
    }
    else
    {
      I2C_GenerateSTOP(instance_, ENABLE);
      if (!WaitFlag(I2C_FLAG_BUSY, RESET, K_DEFAULT_TIMEOUT_US))
      {
        // DMA is stopped; recovery must not use the public BUSY admission check.
        ApplyConfig(cfg_);
      }
      else
      {
        I2C_AcknowledgeConfig(instance_, ENABLE);
        I2C_NACKPositionConfig(instance_, I2C_NACKPosition_Current);
      }
    }
  }
  else
  {
    I2C_AcknowledgeConfig(instance_, ENABLE);
    I2C_NACKPositionConfig(instance_, I2C_NACKPosition_Current);
  }

  busy_ = false;
  read_ = false;
  completion_ = {};
  read_buff_ = {nullptr, 0};
  async_state_ = AsyncState::IDLE;
  async_tx_segs_[0] = nullptr;
  async_tx_segs_[1] = nullptr;
  async_tx_lens_[0] = 0U;
  async_tx_lens_[1] = 0U;
  async_tx_seg_idx_ = 0U;
  async_tx_seg_off_ = 0U;
  async_tx_total_ = 0U;
  async_data_len_ = 0U;
  async_rx_idx_ = 0U;
  last_err_ = ErrorCode::OK;
  I2C_ITConfig(instance_, I2C_IT_ERR, ENABLE);
  recovering_ = false;
}

bool CH32I2C::HasMoreTxBytes() const
{
  uint8_t idx = async_tx_seg_idx_;
  uint32_t off = async_tx_seg_off_;
  while (idx < 2U && off >= async_tx_lens_[idx])
  {
    ++idx;
    off = 0U;
  }
  return idx < 2U;
}

bool CH32I2C::NextTxByte(uint8_t& out)
{
  while (async_tx_seg_idx_ < 2U && async_tx_seg_off_ >= async_tx_lens_[async_tx_seg_idx_])
  {
    ++async_tx_seg_idx_;
    async_tx_seg_off_ = 0U;
  }
  if (async_tx_seg_idx_ >= 2U)
  {
    return false;
  }
  out = async_tx_segs_[async_tx_seg_idx_][async_tx_seg_off_++];
  while (async_tx_seg_idx_ < 2U && async_tx_seg_off_ >= async_tx_lens_[async_tx_seg_idx_])
  {
    ++async_tx_seg_idx_;
    async_tx_seg_off_ = 0U;
  }
  return true;
}

ErrorCode CH32I2C::StartAsyncTransfer(uint16_t slave_addr, ConstRawData tx_prefix,
                                      ConstRawData tx_data, RawData rx_data, bool read,
                                      Callback callback, bool in_isr)
{
  UNUSED(in_isr);
  if (tx_prefix.size_ > UINT16_MAX || tx_data.size_ > UINT16_MAX ||
      tx_data.size_ > (UINT16_MAX - tx_prefix.size_) || rx_data.size_ > UINT16_MAX)
  {
    return ErrorCode::SIZE_ERR;
  }

  if (recovering_ || Busy())
  {
    return ErrorCode::BUSY;
  }
  if (I2C_GetFlagStatus(instance_, I2C_FLAG_BUSY) != RESET)
  {
    // Wait briefly only for our own in-flight CTLR1.STOP tail (2..15 us); return BUSY
    // immediately when BUSY is set without STOP (external master or stuck bus).
    if ((instance_->CTLR1 & I2C_CTLR1_STOP) == 0U)
    {
      return ErrorCode::BUSY;
    }
    constexpr uint32_t STOP_TAIL_TIMEOUT_US = 50U;
    if (!WaitFlag(I2C_FLAG_BUSY, RESET, STOP_TAIL_TIMEOUT_US) ||
        (instance_->CTLR1 & I2C_CTLR1_STOP) != 0U)
    {
      return ErrorCode::BUSY;
    }
  }

  {
    Ch32IrqGuard irq_guard;
    if (recovering_ || Busy() || (instance_->CTLR1 & I2C_CTLR1_STOP) != 0U ||
        I2C_GetFlagStatus(instance_, I2C_FLAG_BUSY) != RESET)
    {
      return ErrorCode::BUSY;
    }
    I2C_ITConfig(instance_, static_cast<uint16_t>(I2C_IT_EVT | I2C_IT_BUF | I2C_IT_ERR),
                 DISABLE);
    busy_ = true;
    async_state_ = AsyncState::IDLE;
  }
  if (enable_dma_)
  {
    DMA_ClearITPendingBit(CH32_I2C_TX_DMA_IT_MAP[id_]);
    DMA_ClearITPendingBit(CH32_I2C_RX_DMA_IT_MAP[id_]);
  }
  const uint32_t err_its[] = {I2C_IT_BERR,   I2C_IT_ARLO,    I2C_IT_AF,      I2C_IT_OVR,
                              I2C_IT_PECERR, I2C_IT_TIMEOUT, I2C_IT_SMBALERT};
  for (uint32_t it : err_its)
  {
    I2C_ClearITPendingBit(instance_, it);
  }

  const uint32_t tx_total = static_cast<uint32_t>(tx_prefix.size_ + tx_data.size_);
  if (enable_dma_ && tx_total > 0U)
  {
    uint8_t* dst = static_cast<uint8_t*>(dma_buff_.addr_);
    if (tx_prefix.size_ > 0U && dst != tx_prefix.addr_)
    {
      Memory::FastCopy(dst, tx_prefix.addr_, tx_prefix.size_);
    }
    if (tx_data.size_ > 0U && (dst + tx_prefix.size_) != tx_data.addr_)
    {
      Memory::FastCopy(dst + tx_prefix.size_, tx_data.addr_, tx_data.size_);
    }
  }

  read_ = read;
  read_buff_ = read ? rx_data : RawData{};
  completion_ = callback;
  async_slave_addr_ = ten_bit_addr_ ? Addr10Clamp(slave_addr) : slave_addr;
  async_tx_segs_[0] = static_cast<const uint8_t*>(tx_prefix.addr_);
  async_tx_lens_[0] = static_cast<uint32_t>(tx_prefix.size_);
  async_tx_segs_[1] = static_cast<const uint8_t*>(tx_data.addr_);
  async_tx_lens_[1] = static_cast<uint32_t>(tx_data.size_);
  async_tx_seg_idx_ = 0U;
  async_tx_seg_off_ = 0U;
  async_tx_total_ = tx_total;
  async_data_len_ = read ? static_cast<uint32_t>(rx_data.size_) : 0U;
  async_rx_idx_ = 0U;
  last_err_ = ErrorCode::OK;

  const uint32_t wire_bytes = (ten_bit_addr_ ? 2U : 1U) + tx_total +
                              ((read && (tx_total > 0U || ten_bit_addr_)) ? 1U : 0U) +
                              async_data_len_;
  const uint32_t timeout_ms = ComputeAsyncTimeoutMs(wire_bytes, cfg_.clock_speed);

  I2C_AcknowledgeConfig(instance_, ENABLE);
  I2C_NACKPositionConfig(instance_, I2C_NACKPosition_Current);
  {
    Ch32IrqGuard irq_guard;
    const uint32_t transfer_gen = NextAsyncGenerationLocked();
    NVIC_ClearPendingIRQ(CH32_I2C_EV_IRQ_MAP[id_]);
    NVIC_ClearPendingIRQ(CH32_I2C_ER_IRQ_MAP[id_]);
    async_state_ = (!read || tx_total > 0U || ten_bit_addr_) ? AsyncState::START_TX
                                                             : AsyncState::START_RX;
    I2C_GenerateSTART(instance_, ENABLE);
    I2C_ITConfig(instance_, static_cast<uint16_t>(I2C_IT_EVT | I2C_IT_ERR), ENABLE);
    ArmAsyncWatchdogLocked(transfer_gen, timeout_ms);
  }
  return ErrorCode::OK;
}

ErrorCode CH32I2C::Write(uint16_t slave_addr, ConstRawData prefix,
                         ConstRawData write_data, Callback callback, bool in_isr)
{
  if ((prefix.size_ > 0U && prefix.addr_ == nullptr) ||
      (write_data.size_ > 0U && write_data.addr_ == nullptr) ||
      !IsValidSlaveAddress(slave_addr))
  {
    return ErrorCode::ARG_ERR;
  }
  if (prefix.size_ > UINT16_MAX || write_data.size_ > UINT16_MAX ||
      write_data.size_ > (UINT16_MAX - prefix.size_))
  {
    return ErrorCode::SIZE_ERR;
  }
  const size_t total = prefix.size_ + write_data.size_;
  if (enable_dma_ && total > 0U &&
      (dma_buff_.addr_ == nullptr || total > dma_buff_.size_))
  {
    return ErrorCode::SIZE_ERR;
  }
  if (total == 0U)
  {
    if (recovering_ || Busy())
    {
      return ErrorCode::BUSY;
    }
    callback.Run(in_isr, ErrorCode::OK);
    return ErrorCode::OK;
  }
  return StartAsyncTransfer(slave_addr, prefix, write_data, {}, false, callback, in_isr);
}

ErrorCode CH32I2C::Read(uint16_t slave_addr, RawData read_data, Callback callback,
                        bool in_isr)
{
  if ((read_data.size_ > 0U && read_data.addr_ == nullptr) ||
      !IsValidSlaveAddress(slave_addr))
  {
    return ErrorCode::ARG_ERR;
  }
  if (read_data.size_ > UINT16_MAX)
  {
    return ErrorCode::SIZE_ERR;
  }
  if (enable_dma_ && read_data.size_ >= 2U &&
      (dma_buff_.addr_ == nullptr || read_data.size_ > dma_buff_.size_))
  {
    return ErrorCode::SIZE_ERR;
  }
  if (read_data.size_ == 0U)
  {
    if (recovering_ || Busy())
    {
      return ErrorCode::BUSY;
    }
    callback.Run(in_isr, ErrorCode::OK);
    return ErrorCode::OK;
  }
  return StartAsyncTransfer(slave_addr, {}, {}, read_data, true, callback, in_isr);
}

ErrorCode CH32I2C::WriteRead(uint16_t slave_addr, ConstRawData write_data,
                             RawData read_data, Callback callback, bool in_isr)
{
  if ((write_data.size_ > 0U && write_data.addr_ == nullptr) ||
      (read_data.size_ > 0U && read_data.addr_ == nullptr) ||
      !IsValidSlaveAddress(slave_addr))
  {
    return ErrorCode::ARG_ERR;
  }
  if (write_data.size_ > UINT16_MAX || read_data.size_ > UINT16_MAX)
  {
    return ErrorCode::SIZE_ERR;
  }
  if (write_data.size_ == 0U && read_data.size_ == 0U)
  {
    if (recovering_ || Busy())
    {
      return ErrorCode::BUSY;
    }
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
  if (enable_dma_ && (dma_buff_.addr_ == nullptr || write_data.size_ > dma_buff_.size_ ||
                      (read_data.size_ >= 2U && read_data.size_ > dma_buff_.size_)))
  {
    return ErrorCode::SIZE_ERR;
  }
  return StartAsyncTransfer(slave_addr, write_data, {}, read_data, true, callback,
                            in_isr);
}

uint32_t CH32I2C::CaptureInterruptEvents()
{
  uint32_t events = 0U;
  if (enable_dma_)
  {
    if (DMA_GetITStatus(CH32_I2C_RX_DMA_IT_MAP[id_]) != RESET)
    {
      DMA_ClearITPendingBit(CH32_I2C_RX_DMA_IT_MAP[id_]);
      events |= IRQ_RX_DONE;
    }
    if (DMA_GetITStatus(CH32_I2C_TX_DMA_IT_MAP[id_]) != RESET)
    {
      DMA_ClearITPendingBit(CH32_I2C_TX_DMA_IT_MAP[id_]);
      events |= IRQ_TX_DONE;
    }
  }
  const uint32_t sr1 = instance_->STAR1;
  if ((sr1 & CH32_I2C_ERROR_FLAGS) != 0U)
  {
    if ((sr1 & (I2C_FLAG_AF & 0xFFFFu)) != 0U)
    {
      last_err_ = ErrorCode::NO_RESPONSE;
    }
    else if ((sr1 & (I2C_FLAG_TIMEOUT & 0xFFFFu)) != 0U)
    {
      last_err_ = ErrorCode::TIMEOUT;
    }
    else if (last_err_ == ErrorCode::OK)
    {
      last_err_ = ErrorCode::FAILED;
    }

    const uint32_t errors[] = {I2C_FLAG_BERR,    I2C_FLAG_ARLO,    I2C_FLAG_AF,
                               I2C_FLAG_OVR,     I2C_FLAG_TIMEOUT, I2C_FLAG_PECERR,
                               I2C_FLAG_SMBALERT};
    for (uint32_t error : errors)
    {
      if (I2C_GetFlagStatus(instance_, error) == SET)
      {
        I2C_ClearFlag(instance_, error);
      }
    }
    events |= IRQ_ERROR;
  }
  if ((sr1 & ((I2C_FLAG_SB | I2C_FLAG_ADDR | I2C_FLAG_ADD10 | I2C_FLAG_BTF |
               I2C_FLAG_TXE | I2C_FLAG_RXNE) &
              0xFFFFu)) != 0U)
  {
    events |= IRQ_EVENT;
  }
  return events;
}

void CH32I2C::ServiceInterrupt(bool from_event)
{
  // The winning IRQ owns retirement. Its notification stays on that IRQ's stack
  // until all nested IRQ carriers have returned and the service has drained.
  Callback notification;
  ErrorCode result = ErrorCode::OK;
  bool finished = false;
  const bool owner = irq_service_.Invoke(
      IRQ_CHECK, true,
      [this, &notification, &result, &finished](uint32_t events, bool)
      {
        events |= CaptureInterruptEvents();
        if (finished)
        {
          // A higher-priority error may have arrived during the old DMA cleanup.
          // No successor can start before the saved notification is delivered.
          if ((events & IRQ_ERROR) != 0U && result == ErrorCode::OK)
          {
            result = (last_err_ != ErrorCode::OK) ? last_err_ : ErrorCode::FAILED;
            RecoverAfterImmediateFailure(true);
          }
          return;
        }
        if (recovering_ || !busy_ || async_state_ == AsyncState::IDLE)
        {
          I2C_ITConfig(instance_, static_cast<uint16_t>(I2C_IT_EVT | I2C_IT_BUF),
                       DISABLE);
          return;
        }
        if ((events & IRQ_ERROR) != 0U)
        {
          notification = completion_;
          finished = true;
          result = (last_err_ != ErrorCode::OK) ? last_err_ : ErrorCode::FAILED;
          RecoverAfterImmediateFailure(true);
          return;
        }

        const uint32_t sr1 = instance_->STAR1;
        constexpr uint32_t FLAG_SB = I2C_FLAG_SB & 0xFFFFu;
        constexpr uint32_t FLAG_ADDR = I2C_FLAG_ADDR & 0xFFFFu;
        constexpr uint32_t FLAG_ADD10 = I2C_FLAG_ADD10 & 0xFFFFu;
        constexpr uint32_t FLAG_BTF = I2C_FLAG_BTF & 0xFFFFu;
        constexpr uint32_t FLAG_TXE = I2C_FLAG_TXE & 0xFFFFu;
        constexpr uint32_t FLAG_RXNE = I2C_FLAG_RXNE & 0xFFFFu;

        switch (async_state_)
        {
          case AsyncState::START_TX:
            if ((sr1 & FLAG_SB) != 0U)
            {
              // Write DATAR (clearing SB) before re-enabling I2C_IT_EVT so a
              // higher-priority EV ISR cannot preempt on stale SB and mask EVT again.
              if (ten_bit_addr_)
              {
                const uint8_t header =
                    static_cast<uint8_t>(0xF0U | ((async_slave_addr_ >> 7) & 0x06U));
                async_state_ = AsyncState::ADDR10_WR;
                I2C_Send7bitAddress(instance_, header, I2C_Direction_Transmitter);
              }
              else
              {
                async_state_ = AsyncState::ADDR_TX;
                I2C_Send7bitAddress(instance_, Addr7ToAddr8(async_slave_addr_),
                                    I2C_Direction_Transmitter);
              }
              I2C_ITConfig(instance_, I2C_IT_BUF, DISABLE);
              I2C_ITConfig(instance_, I2C_IT_EVT, ENABLE);
            }
            else
            {
              I2C_ITConfig(instance_, I2C_IT_BUF, DISABLE);
              I2C_ITConfig(instance_, I2C_IT_EVT, ENABLE);
            }
            break;

          case AsyncState::ADDR10_WR:
            if ((sr1 & FLAG_ADD10) != 0U)
            {
              async_state_ = AsyncState::ADDR_TX;
              I2C_SendData(instance_, static_cast<uint8_t>(async_slave_addr_ & 0xFFU));
              I2C_ITConfig(instance_, I2C_IT_BUF, DISABLE);
              I2C_ITConfig(instance_, I2C_IT_EVT, ENABLE);
            }
            else
            {
              I2C_ITConfig(instance_, I2C_IT_BUF, DISABLE);
              I2C_ITConfig(instance_, I2C_IT_EVT, ENABLE);
            }
            break;

          case AsyncState::ADDR_TX:
            if ((sr1 & FLAG_ADDR) != 0U)
            {
              ClearAddrFlag();
              if (async_tx_total_ > 0U)
              {
                if (enable_dma_)
                {
                  I2C_ITConfig(instance_, static_cast<uint16_t>(I2C_IT_EVT | I2C_IT_BUF),
                               DISABLE);
                  async_state_ = AsyncState::TX_DMA;
                  StartTxDma(async_tx_total_);
                }
                else
                {
                  async_state_ = AsyncState::TX_IT;
                  I2C_ITConfig(instance_, static_cast<uint16_t>(I2C_IT_EVT | I2C_IT_BUF),
                               ENABLE);
                }
              }
              else
              {
                I2C_AcknowledgeConfig(instance_, ENABLE);
                I2C_NACKPositionConfig(instance_, I2C_NACKPosition_Current);
                async_state_ = AsyncState::START_RX;
                I2C_GenerateSTART(instance_, ENABLE);
                I2C_ITConfig(instance_, I2C_IT_BUF, DISABLE);
                I2C_ITConfig(instance_, I2C_IT_EVT, ENABLE);
              }
            }
            else
            {
              I2C_ITConfig(instance_, I2C_IT_BUF, DISABLE);
              I2C_ITConfig(instance_, I2C_IT_EVT, ENABLE);
            }
            break;

          case AsyncState::TX_IT:
            if (HasMoreTxBytes())
            {
              if ((sr1 & FLAG_TXE) != 0U)
              {
                uint8_t byte = 0U;
                if (NextTxByte(byte))
                {
                  I2C_SendData(instance_, byte);
                }
              }
              I2C_ITConfig(instance_, I2C_IT_EVT, ENABLE);
              I2C_ITConfig(instance_, I2C_IT_BUF, HasMoreTxBytes() ? ENABLE : DISABLE);
            }
            else if ((sr1 & FLAG_BTF) != 0U)
            {
              if (read_)
              {
                I2C_AcknowledgeConfig(instance_, ENABLE);
                I2C_NACKPositionConfig(instance_, I2C_NACKPosition_Current);
                async_state_ = AsyncState::START_RX;
                I2C_GenerateSTART(instance_, ENABLE);
                I2C_ITConfig(instance_, I2C_IT_BUF, DISABLE);
                I2C_ITConfig(instance_, I2C_IT_EVT, ENABLE);
              }
              else
              {
                I2C_ITConfig(instance_, static_cast<uint16_t>(I2C_IT_EVT | I2C_IT_BUF),
                             DISABLE);
                I2C_GenerateSTOP(instance_, ENABLE);
                notification = completion_;
                finished = true;
                result = ErrorCode::OK;
              }
            }
            else
            {
              I2C_ITConfig(instance_, I2C_IT_BUF, DISABLE);
              I2C_ITConfig(instance_, I2C_IT_EVT, ENABLE);
            }
            break;

          case AsyncState::START_RX:
            if ((sr1 & FLAG_SB) != 0U)
            {
              const uint8_t header =
                  ten_bit_addr_
                      ? static_cast<uint8_t>(0xF0U | ((async_slave_addr_ >> 7) & 0x06U))
                      : Addr7ToAddr8(async_slave_addr_);
              async_state_ = AsyncState::ADDR_RX;
              I2C_Send7bitAddress(instance_, header, I2C_Direction_Receiver);
              I2C_ITConfig(instance_, I2C_IT_BUF, DISABLE);
              I2C_ITConfig(instance_, I2C_IT_EVT, ENABLE);
            }
            else
            {
              I2C_ITConfig(instance_, I2C_IT_BUF, DISABLE);
              I2C_ITConfig(instance_, I2C_IT_EVT, ENABLE);
            }
            break;

          case AsyncState::ADDR_RX:
            if ((sr1 & FLAG_ADDR) != 0U)
            {
              if (enable_dma_ && async_data_len_ >= 2U)
              {
                I2C_ITConfig(instance_, static_cast<uint16_t>(I2C_IT_EVT | I2C_IT_BUF),
                             DISABLE);
                async_state_ = AsyncState::RX_DMA;
                StartRxDma(async_data_len_);
                ClearAddrFlag();
              }
              else
              {
                async_rx_idx_ = 0U;
                async_state_ = AsyncState::RX_IT;
                if (async_data_len_ == 1U)
                {
                  I2C_AcknowledgeConfig(instance_, DISABLE);
                  ClearAddrFlag();
                  I2C_GenerateSTOP(instance_, ENABLE);
                  I2C_ITConfig(instance_, static_cast<uint16_t>(I2C_IT_EVT | I2C_IT_BUF),
                               ENABLE);
                }
                else if (async_data_len_ == 2U)
                {
                  I2C_NACKPositionConfig(instance_, I2C_NACKPosition_Next);
                  I2C_AcknowledgeConfig(instance_, DISABLE);
                  ClearAddrFlag();
                  I2C_ITConfig(instance_, I2C_IT_BUF, DISABLE);
                  I2C_ITConfig(instance_, I2C_IT_EVT, ENABLE);
                }
                else if (async_data_len_ == 3U)
                {
                  I2C_NACKPositionConfig(instance_, I2C_NACKPosition_Current);
                  I2C_AcknowledgeConfig(instance_, ENABLE);
                  ClearAddrFlag();
                  I2C_ITConfig(instance_, I2C_IT_BUF, DISABLE);
                  I2C_ITConfig(instance_, I2C_IT_EVT, ENABLE);
                }
                else
                {
                  I2C_NACKPositionConfig(instance_, I2C_NACKPosition_Current);
                  I2C_AcknowledgeConfig(instance_, ENABLE);
                  ClearAddrFlag();
                  I2C_ITConfig(instance_, static_cast<uint16_t>(I2C_IT_EVT | I2C_IT_BUF),
                               ENABLE);
                }
              }
            }
            else
            {
              I2C_ITConfig(instance_, I2C_IT_BUF, DISABLE);
              I2C_ITConfig(instance_, I2C_IT_EVT, ENABLE);
            }
            break;

          case AsyncState::TX_DMA:
            if ((events & IRQ_TX_DONE) != 0U)
            {
              DMA_Cmd(dma_tx_channel_, DISABLE);
              I2C_DMACmd(instance_, DISABLE);
              const uint32_t post_sr1 = instance_->STAR1;
              if ((post_sr1 & CH32_I2C_ERROR_FLAGS) != 0U)
              {
                notification = completion_;
                finished = true;
                result = ((post_sr1 & (I2C_FLAG_AF & 0xFFFFu)) != 0U)
                             ? ErrorCode::NO_RESPONSE
                             : ErrorCode::FAILED;
                RecoverAfterImmediateFailure(true);
              }
              else if ((post_sr1 & FLAG_BTF) != 0U)
              {
                if (read_)
                {
                  I2C_AcknowledgeConfig(instance_, ENABLE);
                  I2C_NACKPositionConfig(instance_, I2C_NACKPosition_Current);
                  async_state_ = AsyncState::START_RX;
                  I2C_GenerateSTART(instance_, ENABLE);
                  I2C_ITConfig(instance_, I2C_IT_BUF, DISABLE);
                  I2C_ITConfig(instance_, I2C_IT_EVT, ENABLE);
                }
                else
                {
                  I2C_ITConfig(instance_, static_cast<uint16_t>(I2C_IT_EVT | I2C_IT_BUF),
                               DISABLE);
                  // Do not busy-wait on BUSY in ISR; StartAsyncTransfer settles
                  // STOP->BUSY.
                  I2C_GenerateSTOP(instance_, ENABLE);
                  notification = completion_;
                  finished = true;
                  result = ErrorCode::OK;
                }
              }
              else
              {
                async_state_ = AsyncState::TX_WAIT_BTF;
                I2C_ITConfig(instance_, I2C_IT_BUF, DISABLE);
                I2C_ITConfig(instance_, I2C_IT_EVT, ENABLE);
              }
            }
            break;

          case AsyncState::TX_WAIT_BTF:
            if ((sr1 & FLAG_BTF) != 0U)
            {
              if (read_)
              {
                I2C_AcknowledgeConfig(instance_, ENABLE);
                I2C_NACKPositionConfig(instance_, I2C_NACKPosition_Current);
                async_state_ = AsyncState::START_RX;
                I2C_GenerateSTART(instance_, ENABLE);
                I2C_ITConfig(instance_, I2C_IT_BUF, DISABLE);
                I2C_ITConfig(instance_, I2C_IT_EVT, ENABLE);
              }
              else
              {
                I2C_ITConfig(instance_, static_cast<uint16_t>(I2C_IT_EVT | I2C_IT_BUF),
                             DISABLE);
                I2C_GenerateSTOP(instance_, ENABLE);
                notification = completion_;
                finished = true;
                result = ErrorCode::OK;
              }
            }
            else
            {
              I2C_ITConfig(instance_, I2C_IT_BUF, DISABLE);
              I2C_ITConfig(instance_, I2C_IT_EVT, ENABLE);
            }
            break;

          case AsyncState::RX_DMA:
            if ((events & IRQ_RX_DONE) != 0U)
            {
              DMA_Cmd(dma_rx_channel_, DISABLE);
              I2C_DMACmd(instance_, DISABLE);
              I2C_DMALastTransferCmd(instance_, DISABLE);
              I2C_GenerateSTOP(instance_, ENABLE);
              notification = completion_;
              finished = true;
              result = ErrorCode::OK;
            }
            break;

          case AsyncState::RX_IT:
          {
            uint32_t rem = (async_data_len_ > async_rx_idx_)
                               ? (async_data_len_ - async_rx_idx_)
                               : 0U;
            auto* dst = static_cast<uint8_t*>(read_buff_.addr_);
            if (rem == 1U)
            {
              if ((sr1 & FLAG_RXNE) != 0U)
              {
                const uint8_t b = I2C_ReceiveData(instance_);
                if (dst != nullptr && async_rx_idx_ < read_buff_.size_)
                {
                  dst[async_rx_idx_] = b;
                }
                ++async_rx_idx_;
                I2C_ITConfig(instance_, static_cast<uint16_t>(I2C_IT_EVT | I2C_IT_BUF),
                             DISABLE);
                notification = completion_;
                finished = true;
                result = ErrorCode::OK;
              }
              else
              {
                I2C_ITConfig(instance_, static_cast<uint16_t>(I2C_IT_EVT | I2C_IT_BUF),
                             ENABLE);
              }
            }
            else if (rem == 2U)
            {
              if ((sr1 & FLAG_BTF) != 0U)
              {
                I2C_ITConfig(instance_, static_cast<uint16_t>(I2C_IT_EVT | I2C_IT_BUF),
                             DISABLE);
                I2C_GenerateSTOP(instance_, ENABLE);
                const uint8_t b0 = I2C_ReceiveData(instance_);
                const uint8_t b1 = I2C_ReceiveData(instance_);
                if (dst != nullptr && async_rx_idx_ < read_buff_.size_)
                {
                  dst[async_rx_idx_] = b0;
                }
                ++async_rx_idx_;
                if (dst != nullptr && async_rx_idx_ < read_buff_.size_)
                {
                  dst[async_rx_idx_] = b1;
                }
                ++async_rx_idx_;
                notification = completion_;
                finished = true;
                result = ErrorCode::OK;
              }
              else
              {
                I2C_ITConfig(instance_, I2C_IT_BUF, DISABLE);
                I2C_ITConfig(instance_, I2C_IT_EVT, ENABLE);
              }
            }
            else if (rem == 3U)
            {
              if ((sr1 & FLAG_BTF) != 0U)
              {
                I2C_AcknowledgeConfig(instance_, DISABLE);
                const uint8_t b = I2C_ReceiveData(instance_);
                if (dst != nullptr && async_rx_idx_ < read_buff_.size_)
                {
                  dst[async_rx_idx_] = b;
                }
                ++async_rx_idx_;
              }
              I2C_ITConfig(instance_, I2C_IT_BUF, DISABLE);
              I2C_ITConfig(instance_, I2C_IT_EVT, ENABLE);
            }
            else if (rem >= 4U)
            {
              if ((sr1 & FLAG_RXNE) != 0U)
              {
                const uint8_t b = I2C_ReceiveData(instance_);
                if (dst != nullptr && async_rx_idx_ < read_buff_.size_)
                {
                  dst[async_rx_idx_] = b;
                }
                ++async_rx_idx_;
                --rem;
              }
              I2C_ITConfig(instance_, I2C_IT_EVT, ENABLE);
              I2C_ITConfig(instance_, I2C_IT_BUF, (rem > 3U) ? ENABLE : DISABLE);
            }
            break;
          }

          case AsyncState::IDLE:
          default:
            break;
        }

        // Check watchdog timeout only after switch() so confirmed hardware
        // completions take precedence with zero duplicated flag logic.
        if (!finished)
        {
          bool timed_out = false;
          {
            Ch32IrqGuard irq_guard;
            if (watchdog_timeout_gen_ != 0U &&
                watchdog_timeout_gen_ == watchdog_running_gen_)
            {
              DisarmAsyncWatchdogLocked();
              timed_out = true;
            }
          }
          if (timed_out)
          {
            notification = completion_;
            finished = true;
            result = ErrorCode::TIMEOUT;
            RecoverAfterImmediateFailure(true);
          }
          return;
        }

        if (result != ErrorCode::OK)
        {
          return;
        }

        if (enable_dma_ && read_ && async_data_len_ >= 2U && read_buff_.size_ &&
            read_buff_.addr_ != dma_buff_.addr_)
        {
          Memory::FastCopy(read_buff_.addr_, dma_buff_.addr_, read_buff_.size_);
        }
        read_buff_ = {};
        completion_ = {};
        read_ = false;
        {
          Ch32IrqGuard irq_guard;
          DisarmAsyncWatchdogLocked();
          busy_ = false;
        }
        async_state_ = AsyncState::IDLE;
        async_tx_segs_[0] = nullptr;
        async_tx_segs_[1] = nullptr;
        async_tx_lens_[0] = 0U;
        async_tx_lens_[1] = 0U;
        async_tx_seg_idx_ = 0U;
        async_tx_seg_off_ = 0U;
        async_tx_total_ = 0U;
        async_data_len_ = 0U;
        async_rx_idx_ = 0U;
        last_err_ = ErrorCode::OK;
        I2C_AcknowledgeConfig(instance_, ENABLE);
        I2C_NACKPositionConfig(instance_, I2C_NACKPosition_Current);
        I2C_ITConfig(instance_, I2C_IT_ERR, ENABLE);
      });
  if (!owner)
  {
    // CH32 runs these IRQs on one core: a losing nested IRQ has interrupted the
    // owner. Acknowledge/mask its level-triggered causes before returning, then leave
    // durable facts for that suspended owner rather than spinning or notifying.
    const uint32_t ev = CaptureInterruptEvents();
    if (from_event)
    {
      I2C_ITConfig(instance_, static_cast<uint16_t>(I2C_IT_EVT | I2C_IT_BUF), DISABLE);
    }
    irq_service_.Publish(ev);
    return;
  }
  if (finished)
  {
    // No old descriptor or controller action follows callback-driven reentry.
    notification.Run(true, result);
  }
}

void CH32I2C::TxDmaIRQHandler() { ServiceInterrupt(false); }

void CH32I2C::RxDmaIRQHandler() { ServiceInterrupt(false); }

void CH32I2C::EventIRQHandler() { ServiceInterrupt(true); }

void CH32I2C::ErrorIRQHandler()
{
  NVIC_ClearPendingIRQ(CH32_I2C_ER_IRQ_MAP[id_]);
  ServiceInterrupt(false);
}

// I2C EV / ER IRQ entries.
extern "C"
{
#if defined(I2C1)
  void I2C1_EV_IRQHandler(void) LIBXR_CH32_WCH_FAST_ISR;
  void I2C1_EV_IRQHandler(void)
  {
    auto* p = LibXR::CH32I2C::map_[ch32_i2c_get_id(I2C1)];
    if (p)
    {
      p->EventIRQHandler();
    }
  }

  void I2C1_ER_IRQHandler(void) LIBXR_CH32_WCH_FAST_ISR;
  void I2C1_ER_IRQHandler(void)
  {
    auto* p = LibXR::CH32I2C::map_[ch32_i2c_get_id(I2C1)];
    if (p)
    {
      p->ErrorIRQHandler();
    }
  }
#endif

#if defined(I2C2)
  void I2C2_EV_IRQHandler(void) LIBXR_CH32_WCH_FAST_ISR;
  void I2C2_EV_IRQHandler(void)
  {
    auto* p = LibXR::CH32I2C::map_[ch32_i2c_get_id(I2C2)];
    if (p)
    {
      p->EventIRQHandler();
    }
  }

  void I2C2_ER_IRQHandler(void) LIBXR_CH32_WCH_FAST_ISR;
  void I2C2_ER_IRQHandler(void)
  {
    auto* p = LibXR::CH32I2C::map_[ch32_i2c_get_id(I2C2)];
    if (p)
    {
      p->ErrorIRQHandler();
    }
  }
#endif
}  // extern "C"

// NOLINTEND(cppcoreguidelines-pro-type-cstyle-cast,performance-no-int-to-ptr)
