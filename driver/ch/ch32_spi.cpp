// NOLINTBEGIN(cppcoreguidelines-pro-type-cstyle-cast,performance-no-int-to-ptr)
#include "ch32_spi.hpp"

#include <atomic>
#include <cstring>

#include "ch32_dma.hpp"
#include "ch32_gpio.hpp"
#include "ch32_interrupt_guard.h"
#include "libxr_mem.hpp"
#include "timebase.hpp"

using namespace LibXR;

namespace
{
class Ch32SpiIrqGuard
{
 public:
  Ch32SpiIrqGuard() : irq_state_(libxr_ch32_interrupt_save_and_disable())
  {
    std::atomic_signal_fence(std::memory_order_acq_rel);
  }

  ~Ch32SpiIrqGuard()
  {
    std::atomic_signal_fence(std::memory_order_acq_rel);
    libxr_ch32_interrupt_restore(irq_state_);
  }

  Ch32SpiIrqGuard(const Ch32SpiIrqGuard&) = delete;
  Ch32SpiIrqGuard& operator=(const Ch32SpiIrqGuard&) = delete;

 private:
  uint32_t irq_state_;
};

template <typename Reg>
inline void DiscardReg(const volatile Reg& reg)
{
  const Reg val = reg;
  (void)val;
}
}  // namespace

CH32SPI* CH32SPI::map_[CH32_SPI_NUMBER] = {nullptr};

bool CH32SPI::MapEnumToCH32Prescaler(SPI::Prescaler p, uint16_t& out)
{
  switch (p)
  {
#if defined(SPI_BaudRatePrescaler_2)
    case SPI::Prescaler::DIV_2:
      out = SPI_BaudRatePrescaler_2;
      return true;
#endif
#if defined(SPI_BaudRatePrescaler_4)
    case SPI::Prescaler::DIV_4:
      out = SPI_BaudRatePrescaler_4;
      return true;
#endif
#if defined(SPI_BaudRatePrescaler_8)
    case SPI::Prescaler::DIV_8:
      out = SPI_BaudRatePrescaler_8;
      return true;
#endif
#if defined(SPI_BaudRatePrescaler_16)
    case SPI::Prescaler::DIV_16:
      out = SPI_BaudRatePrescaler_16;
      return true;
#endif
#if defined(SPI_BaudRatePrescaler_32)
    case SPI::Prescaler::DIV_32:
      out = SPI_BaudRatePrescaler_32;
      return true;
#endif
#if defined(SPI_BaudRatePrescaler_64)
    case SPI::Prescaler::DIV_64:
      out = SPI_BaudRatePrescaler_64;
      return true;
#endif
#if defined(SPI_BaudRatePrescaler_128)
    case SPI::Prescaler::DIV_128:
      out = SPI_BaudRatePrescaler_128;
      return true;
#endif
#if defined(SPI_BaudRatePrescaler_256)
    case SPI::Prescaler::DIV_256:
      out = SPI_BaudRatePrescaler_256;
      return true;
#endif
    default:
      return false;  // 不支持 DIV_1 或 >256 的枚举
  }
}

CH32SPI::CH32SPI(ch32_spi_id_t id, RawData dma_rx, RawData dma_tx, GPIO_TypeDef* sck_port,
                 uint16_t sck_pin, GPIO_TypeDef* miso_port, uint16_t miso_pin,
                 GPIO_TypeDef* mosi_port, uint16_t mosi_pin, uint32_t pin_remap,
                 bool master_mode, bool firstbit_msb, uint16_t prescaler,
                 uint32_t dma_enable_min_size, SPI::Configuration config,
                 std::optional<uint8_t> irq_priority, bool enable_dma)
    : SPI(dma_rx, dma_tx),
      instance_(ch32_spi_get_instance_id(id)),
      dma_rx_channel_(enable_dma ? CH32_SPI_RX_DMA_CHANNEL_MAP[id] : nullptr),
      dma_tx_channel_(enable_dma ? CH32_SPI_TX_DMA_CHANNEL_MAP[id] : nullptr),
      id_(id),
      dma_enable_min_size_(dma_enable_min_size),
      enable_dma_(enable_dma),
      mode_(master_mode ? SPI_Mode_Master : SPI_Mode_Slave),
      datasize_(SPI_DataSize_8b),
      firstbit_(firstbit_msb ? SPI_FirstBit_MSB : SPI_FirstBit_LSB),
      prescaler_(prescaler),
      sck_port_(sck_port),
      sck_pin_(sck_pin),
      miso_port_(miso_port),
      miso_pin_(miso_pin),
      mosi_port_(mosi_port),
      mosi_pin_(mosi_pin)
{
  ASSERT(instance_ != nullptr);

  map_[id] = this;

  // 时钟配置。
  // Clock configuration.
  if (CH32_SPI_APB_MAP[id] == 1)
  {
    RCC_APB1PeriphClockCmd(CH32_SPI_RCC_PERIPH_MAP[id], ENABLE);
  }
  else if (CH32_SPI_APB_MAP[id] == 2)
  {
    RCC_APB2PeriphClockCmd(CH32_SPI_RCC_PERIPH_MAP[id], ENABLE);
  }
  else
  {
    DEV_ASSERT(false);
  }
  if (enable_dma_)
  {
    RCC_AHBPeriphClockCmd(CH32_SPI_RCC_PERIPH_MAP_DMA[id], ENABLE);
  }

  // GPIO 配置。
  // GPIO configuration.
  {
    GPIO_InitTypeDef gpio = {};
    gpio.GPIO_Speed = GPIO_Speed_50MHz;

    // SCK 引脚。
    // SCK.
    RCC_APB2PeriphClockCmd(ch32_get_gpio_periph(sck_port_), ENABLE);
    if (mode_ == SPI_Mode_Master)
    {
      gpio.GPIO_Pin = sck_pin_;
      gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    }
    else
    {
      gpio.GPIO_Pin = sck_pin_;
      gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    }
    GPIO_Init(sck_port_, &gpio);

    // MISO 引脚。
    // MISO.
    RCC_APB2PeriphClockCmd(ch32_get_gpio_periph(miso_port_), ENABLE);
    if (mode_ == SPI_Mode_Master)
    {
      gpio.GPIO_Pin = miso_pin_;
      gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    }
    else
    {
      gpio.GPIO_Pin = miso_pin_;
      gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    }
    GPIO_Init(miso_port_, &gpio);

    // MOSI 引脚。
    // MOSI.
    RCC_APB2PeriphClockCmd(ch32_get_gpio_periph(mosi_port_), ENABLE);
    if (mode_ == SPI_Mode_Master)
    {
      gpio.GPIO_Pin = mosi_pin_;
      gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    }
    else
    {
      gpio.GPIO_Pin = mosi_pin_;
      gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    }
    GPIO_Init(mosi_port_, &gpio);

    if (pin_remap != 0)
    {
      RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);
      GPIO_PinRemapConfig(pin_remap, ENABLE);
    }
  }

  // SPI 基础配置。
  // SPI base configuration.
  {
    SPI_InitTypeDef init = {};
    init.SPI_Direction = SPI_Direction_2Lines_FullDuplex;
    init.SPI_Mode = mode_;
    init.SPI_DataSize = datasize_;
    init.SPI_CPOL =
        (config.clock_polarity == SPI::ClockPolarity::LOW) ? SPI_CPOL_Low : SPI_CPOL_High;
    init.SPI_CPHA =
        (config.clock_phase == SPI::ClockPhase::EDGE_1) ? SPI_CPHA_1Edge : SPI_CPHA_2Edge;
    init.SPI_NSS = nss_;
    init.SPI_BaudRatePrescaler = prescaler_;
    init.SPI_FirstBit = firstbit_;
    init.SPI_CRCPolynomial = 7;

    SPI_Init(instance_, &init);
    SPI_Cmd(instance_, ENABLE);
  }

  if (enable_dma_)
  {
    // DMA 通道基础配置（MADDR/CNTR 在运行时设置）。
    // DMA channel base configuration (MADDR/CNTR set at runtime).
    // RX 通道。
    // RX.
    {
      ch32_dma_callback_t cb = [](void* arg)
      { reinterpret_cast<CH32SPI*>(arg)->RxDmaIRQHandler(); };
      ch32_dma_register_callback(ch32_dma_get_id(dma_rx_channel_), cb, this);

      DMA_InitTypeDef di = {};
      DMA_DeInit(dma_rx_channel_);
      di.DMA_PeripheralBaseAddr = (uint32_t)&instance_->DATAR;
      di.DMA_MemoryBaseAddr = (uint32_t)dma_rx.addr_;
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
    // TX 通道。
    // TX.
    {
      ch32_dma_callback_t cb = [](void* arg)
      { reinterpret_cast<CH32SPI*>(arg)->TxDmaIRQHandler(); };
      ch32_dma_register_callback(ch32_dma_get_id(dma_tx_channel_), cb, this);

      DMA_InitTypeDef di = {};
      DMA_DeInit(dma_tx_channel_);
      di.DMA_PeripheralBaseAddr = (uint32_t)&instance_->DATAR;
      di.DMA_MemoryBaseAddr = 0;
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
  else
  {
    SPI_I2S_ITConfig(instance_, SPI_I2S_IT_TXE, DISABLE);
    SPI_I2S_ITConfig(instance_, SPI_I2S_IT_RXNE, DISABLE);
    SPI_I2S_ITConfig(instance_, SPI_I2S_IT_ERR, DISABLE);
    const IRQn_Type SPI_IRQ = CH32_SPI_IRQ_MAP[id];
    if (irq_priority.has_value())
    {
      NVIC_SetPriority(SPI_IRQ, *irq_priority);
    }
    NVIC_EnableIRQ(SPI_IRQ);
  }

  // 同步基类配置，供速率查询辅助逻辑使用。
  // Sync the base-class configuration for rate-query helpers.
  ASSERT(ValidateConfig(config) == ErrorCode::OK);
  GetConfig() = config;
  GetConfig().prescaler = MapCH32PrescalerToEnum(prescaler_);
}

// SetConfig 会更新 polarity / phase，并同步基类配置。
// SetConfig updates polarity / phase and synchronizes the base-class configuration.
ErrorCode CH32SPI::SetConfig(SPI::Configuration config)
{
  if (auto ec = ValidateConfig(config); ec != ErrorCode::OK)
  {
    return ec;
  }
  if (Busy())
  {
    return ErrorCode::BUSY;
  }

  // 1) 把 SPI::Prescaler → CH32 Prescaler 宏
  uint16_t ch32_presc = 0;
  if (!MapEnumToCH32Prescaler(config.prescaler, ch32_presc))
  {
    return ErrorCode::NOT_SUPPORT;
  }

  // 2) 关 / 复位 / 重新初始化
  SPI_Cmd(instance_, DISABLE);
  SPI_I2S_DeInit(instance_);

  SPI_InitTypeDef init = {};
  init.SPI_Direction = SPI_Direction_2Lines_FullDuplex;
  init.SPI_Mode = mode_;
  init.SPI_DataSize = datasize_;
  init.SPI_CPOL =
      (config.clock_polarity == SPI::ClockPolarity::LOW) ? SPI_CPOL_Low : SPI_CPOL_High;
  init.SPI_CPHA =
      (config.clock_phase == SPI::ClockPhase::EDGE_1) ? SPI_CPHA_1Edge : SPI_CPHA_2Edge;
  init.SPI_NSS = nss_;
  init.SPI_BaudRatePrescaler = ch32_presc;
  init.SPI_FirstBit = firstbit_;
  init.SPI_CRCPolynomial = 7;

  SPI_Init(instance_, &init);
  SPI_Cmd(instance_, ENABLE);

  // 3) 同步本地缓存与基类配置（影响 GetBusSpeed/IsDoubleBuffer）
  prescaler_ = ch32_presc;
  GetConfig() = config;

  return ErrorCode::OK;
}

ErrorCode CH32SPI::PollingTransfer(uint8_t* rx, uint32_t rx_len, const uint8_t* tx,
                                   uint32_t tx_len, uint32_t len, bool in_isr)
{
  const uint32_t POLLING_TIMEOUT_US = in_isr ? 100U : 20000U;
  const auto begin = Timebase::GetMicroseconds();
  auto timed_out = [&]() -> bool
  { return (Timebase::GetMicroseconds() - begin).ToMicrosecond() >= POLLING_TIMEOUT_US; };

  // 逐字节直接读写 STATR / DATAR：短传输的耗时主要在每字节的开销上。
  // STATR / DATAR are accessed directly per byte: short transfers are dominated by the
  // per-byte overhead.
  auto& statr = instance_->STATR;
  auto& datar = instance_->DATAR;
  if ((statr & SPI_I2S_FLAG_RXNE) != 0U)
  {
    DiscardReg(datar);
  }
  for (uint32_t i = 0; i < len; ++i)
  {
    while ((statr & SPI_I2S_FLAG_TXE) == 0U)
    {
      if (timed_out())
      {
        SPI_Cmd(instance_, DISABLE);
        SPI_Cmd(instance_, ENABLE);
        return ErrorCode::TIMEOUT;
      }
    }
    datar = (tx != nullptr && i < tx_len) ? tx[i] : 0x00U;

    while ((statr & SPI_I2S_FLAG_RXNE) == 0U)
    {
      if (timed_out())
      {
        SPI_Cmd(instance_, DISABLE);
        SPI_Cmd(instance_, ENABLE);
        return ErrorCode::TIMEOUT;
      }
    }
    const uint16_t d = datar;
    if (rx != nullptr && i < rx_len)
    {
      rx[i] = static_cast<uint8_t>(d & 0xff);
    }
  }
  return WaitTransferIdle(in_isr);
}

ErrorCode CH32SPI::ReadAndWrite(RawData read_data, ConstRawData write_data,
                                Callback callback, bool in_isr)
{
  if ((read_data.size_ && !read_data.addr_) || (write_data.size_ && !write_data.addr_))
  {
    return ErrorCode::ARG_ERR;
  }
  DEV_ASSERT_FROM_CALLBACK(HasValidBufferOverlap(read_data, write_data), in_isr);
  const size_t need = max(read_data.size_, write_data.size_);
  if (need > UINT16_MAX)
  {
    return ErrorCode::SIZE_ERR;
  }
  RawData rx = {};
  RawData tx = {};
  if (enable_dma_)
  {
    rx = GetRxBuffer();
    tx = GetTxBuffer();
    if (rx.size_ < need || tx.size_ < need)
    {
      return ErrorCode::SIZE_ERR;
    }
  }
  {
    Ch32SpiIrqGuard guard;
    if (Busy())
    {
      return ErrorCode::BUSY;
    }
    if (need > 0U)
    {
      busy_ = true;
    }
  }
  if (!need)
  {
    callback.Run(in_isr, ErrorCode::OK);
    return ErrorCode::OK;
  }

  transfer_second_ = false;
  if (enable_dma_)
  {
    PrepareTxBuffer(write_data, static_cast<uint32_t>(need));
    if (need > dma_enable_min_size_)
    {
      read_buff_ = read_data;
      completion_ = callback;
      StartDmaDuplex(static_cast<uint32_t>(need));
      return ErrorCode::OK;
    }
    const ErrorCode result =
        PollingTransfer(static_cast<uint8_t*>(rx.addr_), static_cast<uint32_t>(need),
                        static_cast<const uint8_t*>(tx.addr_),
                        static_cast<uint32_t>(need), static_cast<uint32_t>(need), in_isr);
    if (result == ErrorCode::OK && read_data.size_ && read_data.addr_ != rx.addr_)
    {
      Memory::FastCopy(read_data.addr_, rx.addr_, read_data.size_);
    }
    busy_ = false;
    callback.Run(in_isr, result);
    return ErrorCode::OK;
  }

  if (need > dma_enable_min_size_)
  {
    StartItDuplex(
        static_cast<uint8_t*>(read_data.addr_), static_cast<uint32_t>(read_data.size_),
        static_cast<const uint8_t*>(write_data.addr_),
        static_cast<uint32_t>(write_data.size_), static_cast<uint32_t>(need), callback);
    return ErrorCode::OK;
  }

  const ErrorCode result = PollingTransfer(
      static_cast<uint8_t*>(read_data.addr_), static_cast<uint32_t>(read_data.size_),
      static_cast<const uint8_t*>(write_data.addr_),
      static_cast<uint32_t>(write_data.size_), static_cast<uint32_t>(need), in_isr);
  busy_ = false;
  callback.Run(in_isr, result);
  return ErrorCode::OK;
}

void CH32SPI::PrepareTxBuffer(ConstRawData write_data, uint32_t need_len)
{
  RawData tx = GetTxBuffer();
  uint8_t* txp = static_cast<uint8_t*>(tx.addr_);

  if (write_data.size_ > 0)
  {
    const uint32_t COPY = (write_data.size_ > need_len) ? need_len : write_data.size_;
    if (txp != write_data.addr_)
    {
      Memory::FastCopy(txp, write_data.addr_, COPY);
    }
    if (COPY < need_len)
    {
      Memory::FastSet(txp + COPY, 0x00, need_len - COPY);
    }
  }
  else
  {
    Memory::FastSet(txp, 0x00, need_len);
  }
}

void CH32SPI::StartDmaDuplex(uint32_t count)
{
  DMA_ClearITPendingBit(CH32_SPI_RX_DMA_IT_MAP[id_]);
  DMA_ClearITPendingBit(CH32_SPI_TX_DMA_IT_MAP[id_]);
  RawData rx = GetRxBuffer(transfer_second_);
  RawData tx = GetTxBuffer(transfer_second_);

  dma_rx_channel_->MADDR = reinterpret_cast<uint32_t>(rx.addr_);
  dma_rx_channel_->CNTR = count;

  dma_tx_channel_->MADDR = reinterpret_cast<uint32_t>(tx.addr_);
  dma_tx_channel_->CNTR = count;

  SPI_I2S_DMACmd(instance_, SPI_I2S_DMAReq_Rx, ENABLE);
  SPI_I2S_DMACmd(instance_, SPI_I2S_DMAReq_Tx, ENABLE);

  DMA_Cmd(dma_rx_channel_, ENABLE);
  DMA_Cmd(dma_tx_channel_, ENABLE);
}

void CH32SPI::StopDma()
{
  SPI_I2S_DMACmd(instance_, SPI_I2S_DMAReq_Rx | SPI_I2S_DMAReq_Tx, DISABLE);
  DMA_Cmd(dma_tx_channel_, DISABLE);
  DMA_Cmd(dma_rx_channel_, DISABLE);
  dma_tx_channel_->CNTR = 0;
  dma_rx_channel_->CNTR = 0;
  DMA_ClearITPendingBit(CH32_SPI_RX_DMA_IT_MAP[id_]);
  DMA_ClearITPendingBit(CH32_SPI_TX_DMA_IT_MAP[id_]);
}

uint8_t CH32SPI::NextItTxByte()
{
  const uint8_t b =
      (it_tx_ptr_ != nullptr && it_tx_idx_ < it_tx_len_) ? it_tx_ptr_[it_tx_idx_] : 0x00U;
  ++it_tx_idx_;
  return b;
}

void CH32SPI::StartItDuplex(uint8_t* rx, uint32_t rx_len, const uint8_t* tx,
                            uint32_t tx_len, uint32_t total, Callback completion)
{
  Ch32SpiIrqGuard guard;
  if ((instance_->STATR & SPI_I2S_FLAG_RXNE) != 0U)
  {
    DiscardReg(instance_->DATAR);
  }
  if ((instance_->STATR & SPI_I2S_FLAG_OVR) != 0U)
  {
    DiscardReg(instance_->DATAR);
    DiscardReg(instance_->STATR);
  }
  read_buff_ = {};
  completion_ = completion;
  it_rx_ptr_ = rx;
  it_rx_len_ = rx_len;
  it_tx_ptr_ = tx;
  it_tx_len_ = tx_len;
  it_rx_idx_ = 0U;
  it_tx_idx_ = 0U;
  it_total_ = total;
  SPI_I2S_ITConfig(instance_, SPI_I2S_IT_RXNE, ENABLE);
  SPI_I2S_ITConfig(instance_, SPI_I2S_IT_ERR, ENABLE);
  if (mode_ == SPI_Mode_Master)
  {
    if ((instance_->STATR & SPI_I2S_FLAG_TXE) != 0U)
    {
      instance_->DATAR = NextItTxByte();
      SPI_I2S_ITConfig(instance_, SPI_I2S_IT_TXE, DISABLE);
    }
    else
    {
      SPI_I2S_ITConfig(instance_, SPI_I2S_IT_TXE, ENABLE);
    }
  }
  else
  {
    SPI_I2S_ITConfig(instance_, SPI_I2S_IT_TXE, ENABLE);
  }
}

ErrorCode CH32SPI::WaitTransferIdle(bool in_isr)
{
  const uint32_t BUSY_TIMEOUT_US = in_isr ? 100U : 20000U;
  const auto begin = Timebase::GetMicroseconds();
  while (SPI_I2S_GetFlagStatus(instance_, SPI_I2S_FLAG_BSY) != RESET)
  {
    if ((Timebase::GetMicroseconds() - begin).ToMicrosecond() >= BUSY_TIMEOUT_US)
    {
      SPI_Cmd(instance_, DISABLE);
      SPI_Cmd(instance_, ENABLE);
      return ErrorCode::FAILED;
    }
  }
  return ErrorCode::OK;
}

void CH32SPI::RxDmaIRQHandler()
{
  if (DMA_GetITStatus(CH32_SPI_RX_DMA_IT_MAP[id_]) == RESET)
  {
    return;
  }
  if (!busy_)
  {
    DMA_ClearITPendingBit(CH32_SPI_RX_DMA_IT_MAP[id_]);
    return;
  }
  StopDma();
  const auto result = WaitTransferIdle(true);
  const auto rx = GetRxBuffer(transfer_second_);
  if (result == ErrorCode::OK && read_buff_.size_ && read_buff_.addr_ != rx.addr_)
  {
    Memory::FastCopy(read_buff_.addr_, rx.addr_, read_buff_.size_);
  }
  auto callback = completion_;
  completion_ = {};
  read_buff_ = {};
  busy_ = false;
  callback.Run(true, result);
}

void CH32SPI::TxDmaIRQHandler()
{
  if (DMA_GetITStatus(CH32_SPI_TX_DMA_IT_MAP[id_]) == RESET)
  {
    return;
  }
  // RX owns duplex retirement and stops both channels. RX may preempt this
  // handler and start a successor, so an old TX tail must never disable DMA.
  DMA_ClearITPendingBit(CH32_SPI_TX_DMA_IT_MAP[id_]);
}

void CH32SPI::SpiIRQHandler()
{
  Callback cb;
  bool active = false;
  ErrorCode result = ErrorCode::OK;
  bool need_wait_idle = false;

  auto retire_locked = [this, &cb, &active](ErrorCode res)
  {
    SPI_I2S_ITConfig(instance_, SPI_I2S_IT_TXE, DISABLE);
    SPI_I2S_ITConfig(instance_, SPI_I2S_IT_RXNE, DISABLE);
    SPI_I2S_ITConfig(instance_, SPI_I2S_IT_ERR, DISABLE);
    if (res != ErrorCode::OK)
    {
      if ((instance_->STATR & SPI_I2S_FLAG_RXNE) != 0U)
      {
        DiscardReg(instance_->DATAR);
      }
      if ((instance_->STATR & SPI_I2S_FLAG_OVR) != 0U)
      {
        DiscardReg(instance_->DATAR);
        DiscardReg(instance_->STATR);
      }
      SPI_Cmd(instance_, DISABLE);
      SPI_Cmd(instance_, ENABLE);
    }
    if (busy_)
    {
      cb = completion_;
      completion_ = {};
      read_buff_ = {};
      it_rx_ptr_ = nullptr;
      it_tx_ptr_ = nullptr;
      it_rx_len_ = 0U;
      it_tx_len_ = 0U;
      it_rx_idx_ = 0U;
      it_tx_idx_ = 0U;
      it_total_ = 0U;
      busy_ = false;
      active = true;
    }
  };

  {
    Ch32SpiIrqGuard guard;
    if (!busy_ || it_total_ == 0U)
    {
      SPI_I2S_ITConfig(instance_, SPI_I2S_IT_TXE, DISABLE);
      SPI_I2S_ITConfig(instance_, SPI_I2S_IT_RXNE, DISABLE);
      SPI_I2S_ITConfig(instance_, SPI_I2S_IT_ERR, DISABLE);
      return;
    }

    const uint16_t sr = instance_->STATR;
    if ((sr & (SPI_I2S_FLAG_OVR | SPI_FLAG_MODF | SPI_FLAG_CRCERR)) != 0U)
    {
      if ((sr & SPI_I2S_FLAG_OVR) != 0U)
      {
        DiscardReg(instance_->DATAR);
        DiscardReg(instance_->STATR);
      }
      if ((sr & SPI_FLAG_MODF) != 0U)
      {
        DiscardReg(instance_->STATR);
        instance_->CTLR1 = instance_->CTLR1;
      }
      if ((sr & SPI_FLAG_CRCERR) != 0U)
      {
        SPI_I2S_ClearFlag(instance_, SPI_FLAG_CRCERR);
      }
      result = ErrorCode::FAILED;
      retire_locked(result);
    }
    else
    {
      if ((sr & SPI_I2S_FLAG_RXNE) != 0U)
      {
        const uint8_t d = static_cast<uint8_t>(instance_->DATAR & 0xFFU);
        if (it_rx_ptr_ != nullptr && it_rx_idx_ < it_rx_len_)
        {
          it_rx_ptr_[it_rx_idx_] = d;
        }
        ++it_rx_idx_;
        if (it_rx_idx_ >= it_total_)
        {
          SPI_I2S_ITConfig(instance_, SPI_I2S_IT_TXE, DISABLE);
          SPI_I2S_ITConfig(instance_, SPI_I2S_IT_RXNE, DISABLE);
          SPI_I2S_ITConfig(instance_, SPI_I2S_IT_ERR, DISABLE);
          need_wait_idle = true;
        }
        else if (mode_ == SPI_Mode_Master && it_tx_idx_ < it_total_)
        {
          if ((instance_->STATR & SPI_I2S_FLAG_TXE) != 0U)
          {
            instance_->DATAR = NextItTxByte();
          }
          else
          {
            SPI_I2S_ITConfig(instance_, SPI_I2S_IT_TXE, ENABLE);
          }
        }
      }

      if (!need_wait_idle && SPI_I2S_GetITStatus(instance_, SPI_I2S_IT_TXE) != RESET)
      {
        if (mode_ == SPI_Mode_Master)
        {
          if (it_tx_idx_ == it_rx_idx_ && it_tx_idx_ < it_total_)
          {
            instance_->DATAR = NextItTxByte();
          }
          SPI_I2S_ITConfig(instance_, SPI_I2S_IT_TXE, DISABLE);
        }
        else
        {
          if (it_tx_idx_ < it_total_)
          {
            instance_->DATAR = NextItTxByte();
          }
          if (it_tx_idx_ >= it_total_)
          {
            SPI_I2S_ITConfig(instance_, SPI_I2S_IT_TXE, DISABLE);
          }
        }
      }
    }
  }

  if (need_wait_idle)
  {
    result = WaitTransferIdle(true);
    Ch32SpiIrqGuard guard;
    retire_locked(result);
  }

  if (active)
  {
    cb.Run(true, result);
  }
}

// 零拷贝传输路径。
// Zero-copy transfer path.
ErrorCode CH32SPI::Transfer(bool second, size_t size, Callback callback, bool in_isr)
{
  auto rx = GetRxBuffer(second);
  auto tx = GetTxBuffer(second);
  if (size > UINT16_MAX || size > rx.size_ || size > tx.size_)
  {
    return ErrorCode::SIZE_ERR;
  }
  {
    Ch32SpiIrqGuard guard;
    if (Busy())
    {
      return ErrorCode::BUSY;
    }
    if (size > 0U)
    {
      busy_ = true;
    }
  }
  if (!size)
  {
    callback.Run(in_isr, ErrorCode::OK);
    return ErrorCode::OK;
  }
  transfer_second_ = second;
  if (size > dma_enable_min_size_)
  {
    if (enable_dma_)
    {
      completion_ = callback;
      read_buff_ = {};
      StartDmaDuplex(static_cast<uint32_t>(size));
    }
    else
    {
      StartItDuplex(static_cast<uint8_t*>(rx.addr_), static_cast<uint32_t>(size),
                    static_cast<const uint8_t*>(tx.addr_), static_cast<uint32_t>(size),
                    static_cast<uint32_t>(size), callback);
    }
    return ErrorCode::OK;
  }
  const auto result =
      PollingTransfer(static_cast<uint8_t*>(rx.addr_), static_cast<uint32_t>(size),
                      static_cast<const uint8_t*>(tx.addr_), static_cast<uint32_t>(size),
                      static_cast<uint32_t>(size), in_isr);
  busy_ = false;
  callback.Run(in_isr, result);
  return ErrorCode::OK;
}

// 总线最大时钟频率（Hz）。
// Maximum bus clock in Hz.
uint32_t CH32SPI::GetMaxBusSpeed() const
{
  RCC_ClocksTypeDef clocks{};
  RCC_GetClocksFreq(&clocks);

  if (CH32_SPI_APB_MAP[id_] == 2)
  {
    return clocks.PCLK2_Frequency;
  }
  else if (CH32_SPI_APB_MAP[id_] == 1)
  {
    return clocks.PCLK1_Frequency;
  }
  return 0u;
}

SPI::Prescaler CH32SPI::GetMinPrescaler() const { return SPI::Prescaler::DIV_2; }

// 可用的最大分频枚举值。
// Maximum available prescaler enumeration.
SPI::Prescaler CH32SPI::GetMaxPrescaler() const
{
#if defined(SPI_BaudRatePrescaler_1024)
  return SPI::Prescaler::DIV_1024;
#elif defined(SPI_BaudRatePrescaler_512)
  return SPI::Prescaler::DIV_512;
#elif defined(SPI_BaudRatePrescaler_256)
  return SPI::Prescaler::DIV_256;
#elif defined(SPI_BaudRatePrescaler_128)
  return SPI::Prescaler::DIV_128;
#elif defined(SPI_BaudRatePrescaler_64)
  return SPI::Prescaler::DIV_64;
#elif defined(SPI_BaudRatePrescaler_32)
  return SPI::Prescaler::DIV_32;
#elif defined(SPI_BaudRatePrescaler_16)
  return SPI::Prescaler::DIV_16;
#elif defined(SPI_BaudRatePrescaler_8)
  return SPI::Prescaler::DIV_8;
#elif defined(SPI_BaudRatePrescaler_4)
  return SPI::Prescaler::DIV_4;
#elif defined(SPI_BaudRatePrescaler_2)
  return SPI::Prescaler::DIV_2;
#else
  return SPI::Prescaler::UNKNOWN;
#endif
}

SPI::Prescaler CH32SPI::MapCH32PrescalerToEnum(uint16_t p)
{
  switch (p)
  {
#if defined(SPI_BaudRatePrescaler_2)
    case SPI_BaudRatePrescaler_2:
      return SPI::Prescaler::DIV_2;
#endif
#if defined(SPI_BaudRatePrescaler_4)
    case SPI_BaudRatePrescaler_4:
      return SPI::Prescaler::DIV_4;
#endif
#if defined(SPI_BaudRatePrescaler_8)
    case SPI_BaudRatePrescaler_8:
      return SPI::Prescaler::DIV_8;
#endif
#if defined(SPI_BaudRatePrescaler_16)
    case SPI_BaudRatePrescaler_16:
      return SPI::Prescaler::DIV_16;
#endif
#if defined(SPI_BaudRatePrescaler_32)
    case SPI_BaudRatePrescaler_32:
      return SPI::Prescaler::DIV_32;
#endif
#if defined(SPI_BaudRatePrescaler_64)
    case SPI_BaudRatePrescaler_64:
      return SPI::Prescaler::DIV_64;
#endif
#if defined(SPI_BaudRatePrescaler_128)
    case SPI_BaudRatePrescaler_128:
      return SPI::Prescaler::DIV_128;
#endif
#if defined(SPI_BaudRatePrescaler_256)
    case SPI_BaudRatePrescaler_256:
      return SPI::Prescaler::DIV_256;
#endif
    default:
      return SPI::Prescaler::UNKNOWN;
  }
}

extern "C"
{
#if defined(SPI1)
  void SPI1_IRQHandler(void) LIBXR_CH32_WCH_FAST_ISR;
  void SPI1_IRQHandler(void)
  {
    auto* p = LibXR::CH32SPI::map_[ch32_spi_get_id(SPI1)];
    if (p)
    {
      p->SpiIRQHandler();
    }
  }
#endif

#if defined(SPI2)
  void SPI2_IRQHandler(void) LIBXR_CH32_WCH_FAST_ISR;
  void SPI2_IRQHandler(void)
  {
    auto* p = LibXR::CH32SPI::map_[ch32_spi_get_id(SPI2)];
    if (p)
    {
      p->SpiIRQHandler();
    }
  }
#endif

#if defined(SPI3)
  void SPI3_IRQHandler(void) LIBXR_CH32_WCH_FAST_ISR;
  void SPI3_IRQHandler(void)
  {
    auto* p = LibXR::CH32SPI::map_[ch32_spi_get_id(SPI3)];
    if (p)
    {
      p->SpiIRQHandler();
    }
  }
#endif
}  // extern "C"

// NOLINTEND(cppcoreguidelines-pro-type-cstyle-cast,performance-no-int-to-ptr)
