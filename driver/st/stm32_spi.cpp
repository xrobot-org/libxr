#include "stm32_spi.hpp"

#include "libxr_def.hpp"
#include "libxr_mem.hpp"
#include "stm32_dcache.hpp"

#ifdef HAL_SPI_MODULE_ENABLED

using namespace LibXR;

STM32SPI* STM32SPI::map[STM32_SPI_NUMBER] = {nullptr};

stm32_spi_id_t STM32_SPI_GetID(SPI_TypeDef* addr)
{
  if (addr == nullptr)
  {  // NOLINT
    return stm32_spi_id_t::STM32_SPI_ID_ERROR;
  }
#ifdef SPI1
  else if (addr == SPI1)
  {  // NOLINT
    return stm32_spi_id_t::STM32_SPI1;
  }
#endif
#ifdef SPI2
  else if (addr == SPI2)
  {  // NOLINT
    return stm32_spi_id_t::STM32_SPI2;
  }
#endif
#ifdef SPI3
  else if (addr == SPI3)
  {  // NOLINT
    return stm32_spi_id_t::STM32_SPI3;
  }
#endif
#ifdef SPI4
  else if (addr == SPI4)
  {  // NOLINT
    return stm32_spi_id_t::STM32_SPI4;
  }
#endif
#ifdef SPI5
  else if (addr == SPI5)
  {  // NOLINT
    return stm32_spi_id_t::STM32_SPI5;
  }
#endif
#ifdef SPI6
  else if (addr == SPI6)
  {  // NOLINT
    return stm32_spi_id_t::STM32_SPI6;
  }
#endif
#ifdef SPI7
  else if (addr == SPI7)
  {  // NOLINT
    return stm32_spi_id_t::STM32_SPI7;
  }
#endif
#ifdef SPI8
  else if (addr == SPI8)
  {  // NOLINT
    return stm32_spi_id_t::STM32_SPI8;
  }
#endif
  else
  {
    return stm32_spi_id_t::STM32_SPI_ID_ERROR;
  }
}

namespace
{
constexpr IRQn_Type SPI_IRQ_MAP[STM32_SPI_NUMBER] = {
#ifdef SPI1
#if defined(SPI1_IRQn)
    SPI1_IRQn,
#else
    NonMaskableInt_IRQn,
#endif
#endif
#ifdef SPI2
#if defined(SPI2_IRQn)
    SPI2_IRQn,
#elif defined(SPI2_3_IRQn)
    SPI2_3_IRQn,
#else
    NonMaskableInt_IRQn,
#endif
#endif
#ifdef SPI3
#if defined(SPI3_IRQn)
    SPI3_IRQn,
#elif defined(SPI2_3_IRQn)
    SPI2_3_IRQn,
#else
    NonMaskableInt_IRQn,
#endif
#endif
#ifdef SPI4
#if defined(SPI4_IRQn)
    SPI4_IRQn,
#else
    NonMaskableInt_IRQn,
#endif
#endif
#ifdef SPI5
#if defined(SPI5_IRQn)
    SPI5_IRQn,
#else
    NonMaskableInt_IRQn,
#endif
#endif
#ifdef SPI6
#if defined(SPI6_IRQn)
    SPI6_IRQn,
#else
    NonMaskableInt_IRQn,
#endif
#endif
#ifdef SPI7
#if defined(SPI7_IRQn)
    SPI7_IRQn,
#else
    NonMaskableInt_IRQn,
#endif
#endif
#ifdef SPI8
#if defined(SPI8_IRQn)
    SPI8_IRQn,
#else
    NonMaskableInt_IRQn,
#endif
#endif
};

#if defined(SPI_IT_EOT)
constexpr bool SPI_DMA_NEEDS_IRQ = true;
#else
constexpr bool SPI_DMA_NEEDS_IRQ = false;
#endif

#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
constexpr bool IsCacheAlignedSpan(RawData buf)
{
  return buf.size_ == 0U ||
         (buf.addr_ != nullptr &&
          (reinterpret_cast<uintptr_t>(buf.addr_) % HW_CACHE_LINE_SIZE) == 0U &&
          (buf.size_ % HW_CACHE_LINE_SIZE) == 0U);
}
#endif

SPI::Prescaler MapHalPrescaler(uint32_t hal_presc)
{
  switch (hal_presc)
  {
#ifdef SPI_BAUDRATEPRESCALER_1
    case SPI_BAUDRATEPRESCALER_1:
      return SPI::Prescaler::DIV_1;
#endif
#ifdef SPI_BAUDRATEPRESCALER_2
    case SPI_BAUDRATEPRESCALER_2:
      return SPI::Prescaler::DIV_2;
#endif
#ifdef SPI_BAUDRATEPRESCALER_4
    case SPI_BAUDRATEPRESCALER_4:
      return SPI::Prescaler::DIV_4;
#endif
#ifdef SPI_BAUDRATEPRESCALER_8
    case SPI_BAUDRATEPRESCALER_8:
      return SPI::Prescaler::DIV_8;
#endif
#ifdef SPI_BAUDRATEPRESCALER_16
    case SPI_BAUDRATEPRESCALER_16:
      return SPI::Prescaler::DIV_16;
#endif
#ifdef SPI_BAUDRATEPRESCALER_32
    case SPI_BAUDRATEPRESCALER_32:
      return SPI::Prescaler::DIV_32;
#endif
#ifdef SPI_BAUDRATEPRESCALER_64
    case SPI_BAUDRATEPRESCALER_64:
      return SPI::Prescaler::DIV_64;
#endif
#ifdef SPI_BAUDRATEPRESCALER_128
    case SPI_BAUDRATEPRESCALER_128:
      return SPI::Prescaler::DIV_128;
#endif
#ifdef SPI_BAUDRATEPRESCALER_256
    case SPI_BAUDRATEPRESCALER_256:
      return SPI::Prescaler::DIV_256;
#endif
#ifdef SPI_BAUDRATEPRESCALER_512
    case SPI_BAUDRATEPRESCALER_512:
      return SPI::Prescaler::DIV_512;
#endif
#ifdef SPI_BAUDRATEPRESCALER_1024
    case SPI_BAUDRATEPRESCALER_1024:
      return SPI::Prescaler::DIV_1024;
#endif
    default:
      return SPI::Prescaler::UNKNOWN;
  }
}
}  // namespace

STM32SPI::STM32SPI(SPI_HandleTypeDef* spi_handle, RawData rx, RawData tx,
                   uint32_t dma_enable_min_size)
    : SPI(rx, tx),
      spi_handle_(spi_handle),
      id_(spi_handle == nullptr ? STM32_SPI_ID_ERROR
                                : STM32_SPI_GetID(spi_handle->Instance)),
      dma_enable_min_size_(dma_enable_min_size)
{
  ASSERT(spi_handle_ != nullptr);
  ASSERT(id_ != STM32_SPI_ID_ERROR);
  ASSERT(spi_handle_->Init.DataSize == SPI_DATASIZE_8BIT);
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
  if (spi_handle_->hdmarx != nullptr)
  {
    ASSERT(IsCacheAlignedSpan(rx));
  }
  if (spi_handle_->hdmatx != nullptr)
  {
    ASSERT(IsCacheAlignedSpan(tx));
  }
#endif

  GetConfig().clock_polarity = (spi_handle_->Init.CLKPolarity == SPI_POLARITY_HIGH)
                                   ? SPI::ClockPolarity::HIGH
                                   : SPI::ClockPolarity::LOW;
  GetConfig().clock_phase = (spi_handle_->Init.CLKPhase == SPI_PHASE_2EDGE)
                                ? SPI::ClockPhase::EDGE_2
                                : SPI::ClockPhase::EDGE_1;
  GetConfig().prescaler = MapHalPrescaler(spi_handle_->Init.BaudRatePrescaler);

  map[id_] = this;
}

void STM32SPI::RecoverFailedDmaStart(HAL_StatusTypeDef st)
{
  // HAL_BUSY 表示别处的传输占着句柄，不能中止；
  // HAL_ERROR 且状态非 READY 只可能来自本次启动。
  // HAL_BUSY means another transfer owns the handle and must not be aborted;
  // HAL_ERROR with a non-READY state can only come from this start.
  if (st == HAL_ERROR && spi_handle_->State != HAL_SPI_STATE_READY)
  {
    (void)HAL_SPI_Abort(spi_handle_);
  }
}

ErrorCode STM32SPI::ReadAndWrite(RawData read_data, ConstRawData write_data,
                                 Callback callback, bool in_isr)
{
  return StartTransfer(read_data, write_data, false, false,
                       max(read_data.size_, write_data.size_), callback, in_isr);
}

ErrorCode STM32SPI::SetConfig(SPI::Configuration config)
{
  if (transfer_active_ || spi_handle_->State != HAL_SPI_STATE_READY)
  {
    return ErrorCode::BUSY;
  }
  if (auto ec = ValidateConfig(config); ec != ErrorCode::OK)
  {
    return ec;
  }
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
  if (config.double_buffer)
  {
    const size_t rx_total =
        IsDoubleBuffer() ? (GetRxBuffer(false).size_ * 2U) : GetRxBuffer(false).size_;
    const size_t tx_total =
        IsDoubleBuffer() ? (GetTxBuffer(false).size_ * 2U) : GetTxBuffer(false).size_;
    if ((spi_handle_->hdmarx != nullptr &&
         ((rx_total / 2U) % HW_CACHE_LINE_SIZE) != 0U) ||
        (spi_handle_->hdmatx != nullptr && ((tx_total / 2U) % HW_CACHE_LINE_SIZE) != 0U))
    {
      return ErrorCode::SIZE_ERR;
    }
  }
#endif

  uint32_t clk_polarity = SPI_POLARITY_LOW;
  switch (config.clock_polarity)
  {
    case SPI::ClockPolarity::LOW:
      clk_polarity = SPI_POLARITY_LOW;
      break;
    case SPI::ClockPolarity::HIGH:
      clk_polarity = SPI_POLARITY_HIGH;
      break;
  }

  uint32_t clk_phase = SPI_PHASE_1EDGE;
  switch (config.clock_phase)
  {
    case SPI::ClockPhase::EDGE_1:
      clk_phase = SPI_PHASE_1EDGE;
      break;
    case SPI::ClockPhase::EDGE_2:
      clk_phase = SPI_PHASE_2EDGE;
      break;
  }

  bool ok = true;
  uint32_t hal_presc = 0;

  switch (config.prescaler)
  {
#ifdef SPI_BAUDRATEPRESCALER_1
    case Prescaler::DIV_1:
      hal_presc = SPI_BAUDRATEPRESCALER_1;
      break;
#endif
#ifdef SPI_BAUDRATEPRESCALER_2
    case Prescaler::DIV_2:
      hal_presc = SPI_BAUDRATEPRESCALER_2;
      break;
#endif
#ifdef SPI_BAUDRATEPRESCALER_4
    case Prescaler::DIV_4:
      hal_presc = SPI_BAUDRATEPRESCALER_4;
      break;
#endif
#ifdef SPI_BAUDRATEPRESCALER_8
    case Prescaler::DIV_8:
      hal_presc = SPI_BAUDRATEPRESCALER_8;
      break;
#endif
#ifdef SPI_BAUDRATEPRESCALER_16
    case Prescaler::DIV_16:
      hal_presc = SPI_BAUDRATEPRESCALER_16;
      break;
#endif
#ifdef SPI_BAUDRATEPRESCALER_32
    case Prescaler::DIV_32:
      hal_presc = SPI_BAUDRATEPRESCALER_32;
      break;
#endif
#ifdef SPI_BAUDRATEPRESCALER_64
    case Prescaler::DIV_64:
      hal_presc = SPI_BAUDRATEPRESCALER_64;
      break;
#endif
#ifdef SPI_BAUDRATEPRESCALER_128
    case Prescaler::DIV_128:
      hal_presc = SPI_BAUDRATEPRESCALER_128;
      break;
#endif
#ifdef SPI_BAUDRATEPRESCALER_256
    case Prescaler::DIV_256:
      hal_presc = SPI_BAUDRATEPRESCALER_256;
      break;
#endif
#ifdef SPI_BAUDRATEPRESCALER_512
    case Prescaler::DIV_512:
      hal_presc = SPI_BAUDRATEPRESCALER_512;
      break;
#endif
#ifdef SPI_BAUDRATEPRESCALER_1024
    case Prescaler::DIV_1024:
      hal_presc = SPI_BAUDRATEPRESCALER_1024;
      break;
#endif
    default:
      ok = false;
      break;
  }

  if (!ok)
  {
    return ErrorCode::NOT_SUPPORT;
  }

  const auto old_init = spi_handle_->Init;
  spi_handle_->Init.CLKPolarity = clk_polarity;
  spi_handle_->Init.CLKPhase = clk_phase;
  spi_handle_->Init.BaudRatePrescaler = hal_presc;

  const HAL_StatusTypeDef st = HAL_SPI_Init(spi_handle_);
  if (st != HAL_OK)
  {
    spi_handle_->Init = old_init;
    return st == HAL_BUSY ? ErrorCode::BUSY : ErrorCode::INIT_ERR;
  }

  GetConfig() = config;
  return ErrorCode::OK;
}

uint32_t STM32SPI::GetMaxBusSpeed() const
{
  SPI_TypeDef* inst = spi_handle_ ? spi_handle_->Instance : nullptr;
  if (!inst)
  {
    return 0u;
  }

#if defined(HAL_RCC_MODULE_ENABLED)
// 1) 优先读取独立 SPI 内核时钟。
// 1) Prefer dedicated SPI kernel clock when available.
// H7: 分组宏 SPI123 / SPI45 / SPI6
#if defined(RCC_PERIPHCLK_SPI123) || defined(RCC_PERIPHCLK_SPI45) || \
    defined(RCC_PERIPHCLK_SPI6)
  // SPI1/2/3 → RCC_PERIPHCLK_SPI123
  if (
#ifdef SPI1
      inst == SPI1 ||
#endif
#ifdef SPI2
      inst == SPI2 ||
#endif
#ifdef SPI3
      inst == SPI3 ||
#endif
      false)
  {
#ifdef RCC_PERIPHCLK_SPI123
    return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_SPI123);
#endif
  }
  // SPI4/5 → RCC_PERIPHCLK_SPI45
  if (
#ifdef SPI4
      inst == SPI4 ||
#endif
#ifdef SPI5
      inst == SPI5 ||
#endif
      false)
  {
#ifdef RCC_PERIPHCLK_SPI45
    return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_SPI45);
#endif
  }
// SPI6 → RCC_PERIPHCLK_SPI6
#ifdef SPI6
  if (inst == SPI6)
  {
#ifdef RCC_PERIPHCLK_SPI6
    return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_SPI6);
#endif
  }
#endif
#endif  // H7 分组

// 其它系列：通常是逐个 SPIx 宏
#if defined(RCC_PERIPHCLK_SPI1)
#ifdef SPI1
  if (inst == SPI1) return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_SPI1);
#endif
#endif
#if defined(RCC_PERIPHCLK_SPI2)
#ifdef SPI2
  if (inst == SPI2) return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_SPI2);
#endif
#endif
#if defined(RCC_PERIPHCLK_SPI3)
#ifdef SPI3
  if (inst == SPI3) return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_SPI3);
#endif
#endif
#if defined(RCC_PERIPHCLK_SPI4)
#ifdef SPI4
  if (inst == SPI4) return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_SPI4);
#endif
#endif
#if defined(RCC_PERIPHCLK_SPI5)
#ifdef SPI5
  if (inst == SPI5) return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_SPI5);
#endif
#endif
#if defined(RCC_PERIPHCLK_SPI6)
#ifdef SPI6
  if (inst == SPI6) return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_SPI6);
#endif
#endif
#if defined(RCC_PERIPHCLK_SPI2_I2S)
#ifdef SPI2
  if (inst == SPI2) return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_SPI2_I2S);
#endif
#endif
#if defined(RCC_PERIPHCLK_SPI3_I2S)
#ifdef SPI3
  if (inst == SPI3) return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_SPI3_I2S);
#endif
#endif
#endif  // HAL_RCC_MODULE_ENABLED

  // 2) 回退到所在 APB 的 PCLK（HAL_RCC_GetPCLK*Freq 为函数而非宏，不可用 #ifdef）。
  // 2) Fallback to APB PCLK (HAL_RCC_GetPCLK*Freq are functions, not preprocessor
  //    macros).
#if defined(STM32H7) && defined(SPI6)
  if (inst == SPI6)
  {
    return HAL_RCCEx_GetD3PCLK1Freq();
  }
#endif

#if defined(STM32C0) || defined(STM32F0) || defined(STM32G0) || defined(STM32U0)
  return HAL_RCC_GetPCLK1Freq();
#elif defined(STM32WB0) || defined(STM32WL3)
  // WB0/WL3 SPI instances without an independent kernel clock selector run from 16 MHz.
  return 16000000U;
#else
  // 大多数双 APB 系列：SPI1/4/5/6/7/8 → APB2；SPI2/3 → APB1。
  if (
#ifdef SPI1
      inst == SPI1 ||
#endif
#ifdef SPI4
      inst == SPI4 ||
#endif
#ifdef SPI5
      inst == SPI5 ||
#endif
#ifdef SPI6
      inst == SPI6 ||
#endif
#ifdef SPI7
      inst == SPI7 ||
#endif
#ifdef SPI8
      inst == SPI8 ||
#endif
      false)
  {
    return HAL_RCC_GetPCLK2Freq();
  }
  return HAL_RCC_GetPCLK1Freq();
#endif
}

STM32SPI::Prescaler STM32SPI::GetMinPrescaler() const
{
#if defined(SPI_BAUDRATEPRESCALER_1)
  return Prescaler::DIV_1;
#elif defined(SPI_BAUDRATEPRESCALER_2)
  return Prescaler::DIV_2;
#else
  return Prescaler::UNKNOWN;
#endif
}

STM32SPI::Prescaler STM32SPI::GetMaxPrescaler() const
{
#if defined(SPI_BAUDRATEPRESCALER_1024)
  return Prescaler::DIV_1024;
#elif defined(SPI_BAUDRATEPRESCALER_512)
  return Prescaler::DIV_512;
#elif defined(SPI_BAUDRATEPRESCALER_256)
  return Prescaler::DIV_256;
#elif defined(SPI_BAUDRATEPRESCALER_128)
  return Prescaler::DIV_128;
#elif defined(SPI_BAUDRATEPRESCALER_64)
  return Prescaler::DIV_64;
#elif defined(SPI_BAUDRATEPRESCALER_32)
  return Prescaler::DIV_32;
#elif defined(SPI_BAUDRATEPRESCALER_16)
  return Prescaler::DIV_16;
#elif defined(SPI_BAUDRATEPRESCALER_8)
  return Prescaler::DIV_8;
#elif defined(SPI_BAUDRATEPRESCALER_4)
  return Prescaler::DIV_4;
#elif defined(SPI_BAUDRATEPRESCALER_2)
  return Prescaler::DIV_2;
#elif defined(SPI_BAUDRATEPRESCALER_1)
  return Prescaler::DIV_1;
#else
  return Prescaler::UNKNOWN;
#endif
}

ErrorCode STM32SPI::Transfer(bool second, size_t size, Callback callback, bool in_isr)
{
  return StartTransfer({}, {}, true, second, size, callback, in_isr);
}

ErrorCode STM32SPI::StartTransfer(RawData read_data, ConstRawData write_data, bool shared,
                                  bool second, size_t size, Callback callback,
                                  bool in_isr)
{
  if (spi_handle_->Init.DataSize != SPI_DATASIZE_8BIT)
  {
    return ErrorCode::NOT_SUPPORT;
  }
  if (spi_handle_->State != HAL_SPI_STATE_READY || transfer_active_)
  {
    return ErrorCode::BUSY;
  }
  if (size > UINT16_MAX)
  {
    return ErrorCode::SIZE_ERR;
  }
  if ((read_data.size_ && !read_data.addr_) || (write_data.size_ && !write_data.addr_))
  {
    return ErrorCode::ARG_ERR;
  }
  if (size == 0U)
  {
    callback.Run(in_isr, ErrorCode::OK);
    return ErrorCode::OK;
  }
  const bool read = shared || read_data.size_ != 0U;
  const bool write = shared || write_data.size_ != 0U;
  const auto rx = GetRxBuffer(second);
  const auto tx = GetTxBuffer(second);
  if ((read && (rx.size_ < size || !rx.addr_)) ||
      (write && (tx.size_ < size || !tx.addr_)))
  {
    return ErrorCode::SIZE_ERR;
  }
  if (!shared && write)
  {
    if (tx.addr_ != write_data.addr_)
    {
      Memory::FastCopy(tx.addr_, write_data.addr_, write_data.size_);
    }
    if (write_data.size_ < size)
    {
      Memory::FastSet(static_cast<uint8_t*>(tx.addr_) + write_data.size_, 0,
                      size - write_data.size_);
    }
  }
  const bool need_tx_dma =
      write || (read && spi_handle_->Init.Direction == SPI_DIRECTION_2LINES);
  const bool has_dma = (!need_tx_dma || spi_handle_->hdmatx != nullptr) &&
                       (!read || spi_handle_->hdmarx != nullptr);
  // Follow size > dma_enable_min_size_ uniformly across task and ISR contexts.
  // Route transfers above threshold through _IT only when required DMA handles are absent
  // so 2-line RX DMA never touches a null hdmatx.
  const bool above_threshold = (size > dma_enable_min_size_);
  const bool use_dma = above_threshold && has_dma;
  const bool use_it = !use_dma && above_threshold;
  if (use_it || (use_dma && SPI_DMA_NEEDS_IRQ))
  {
    const IRQn_Type spi_irqn =
        (id_ < STM32_SPI_NUMBER) ? SPI_IRQ_MAP[id_] : NonMaskableInt_IRQn;
    REQUIRE(spi_irqn != NonMaskableInt_IRQn && NVIC_GetEnableIRQ(spi_irqn) != 0U);
  }
  if (use_dma && write)
  {
    STM32_CleanDCacheByAddr(tx.addr_, size);
  }
  // Invalidate before RX DMA as well: dirty lines must not evict over incoming bytes.
  if (use_dma && read)
  {
    STM32_InvalidateDCacheByAddr(rx.addr_, size);
  }
  completion_ = callback;
  read_buff_ = shared ? RawData{} : read_data;
  transfer_rx_ = read ? RawData{rx.addr_, size} : RawData{};
  dma_read_ = use_dma && read;
  transfer_active_ = true;
  auto* rx_ptr = static_cast<uint8_t*>(rx.addr_);
  auto* tx_ptr = static_cast<uint8_t*>(tx.addr_);
  if (use_dma || use_it)
  {
    HAL_StatusTypeDef status;
    if (read && write)
    {
      status = use_dma ? HAL_SPI_TransmitReceive_DMA(spi_handle_, tx_ptr, rx_ptr, size)
                       : HAL_SPI_TransmitReceive_IT(spi_handle_, tx_ptr, rx_ptr, size);
    }
    else if (write)
    {
      status = use_dma ? HAL_SPI_Transmit_DMA(spi_handle_, tx_ptr, size)
                       : HAL_SPI_Transmit_IT(spi_handle_, tx_ptr, size);
    }
    else
    {
      status = use_dma ? HAL_SPI_Receive_DMA(spi_handle_, rx_ptr, size)
                       : HAL_SPI_Receive_IT(spi_handle_, rx_ptr, size);
    }
    if (status != HAL_OK)
    {
      transfer_active_ = false;
      completion_ = {};
      RecoverFailedDmaStart(status);
      read_buff_ = {};
      transfer_rx_ = {};
      dma_read_ = false;
      return status == HAL_BUSY ? ErrorCode::BUSY : ErrorCode::FAILED;
    }
    return ErrorCode::OK;
  }
  HAL_StatusTypeDef status;
  if (read && write)
  {
    status = HAL_SPI_TransmitReceive(spi_handle_, tx_ptr, rx_ptr, size, 20);
  }
  else if (write)
  {
    status = HAL_SPI_Transmit(spi_handle_, tx_ptr, size, 20);
  }
  else
  {
    status = HAL_SPI_Receive(spi_handle_, rx_ptr, size, 20);
  }
  FinishTransfer(in_isr, status == HAL_OK ? ErrorCode::OK
                                          : (status == HAL_TIMEOUT ? ErrorCode::TIMEOUT
                                                                   : ErrorCode::FAILED));
  return ErrorCode::OK;
}

void STM32SPI::FinishTransfer(bool in_isr, ErrorCode result)
{
  if (!transfer_active_)
  {
    return;
  }
  // Clear before abort/notification: an abort IRQ or a raw callback must not settle
  // twice.
  transfer_active_ = false;
  if (result != ErrorCode::OK)
  {
    (void)HAL_SPI_Abort(spi_handle_);
  }
  if (transfer_rx_.size_)
  {
    if (dma_read_)
    {
      STM32_InvalidateDCacheByAddr(transfer_rx_.addr_, transfer_rx_.size_);
    }
    if (result == ErrorCode::OK && read_buff_.size_ &&
        read_buff_.addr_ != transfer_rx_.addr_)
    {
      Memory::FastCopy(read_buff_.addr_, transfer_rx_.addr_, read_buff_.size_);
    }
  }
  auto callback = completion_;
  completion_ = {};
  read_buff_ = {};
  transfer_rx_ = {};
  dma_read_ = false;
  callback.Run(in_isr, result);
}

extern "C" void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef* hspi)
{
  const auto id = STM32_SPI_GetID(hspi->Instance);
  if (id == STM32_SPI_ID_ERROR)
  {
    return;
  }
  auto* spi = STM32SPI::map[id];
  if (spi)
  {
    spi->FinishTransfer(true, ErrorCode::OK);
  }
}

extern "C" void HAL_SPI_RxCpltCallback(SPI_HandleTypeDef* hspi)
{
  const auto id = STM32_SPI_GetID(hspi->Instance);
  if (id == STM32_SPI_ID_ERROR)
  {
    return;
  }
  auto* spi = STM32SPI::map[id];
  if (spi)
  {
    spi->FinishTransfer(true, ErrorCode::OK);
  }
}

extern "C" void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef* hspi)
{
  const auto id = STM32_SPI_GetID(hspi->Instance);
  if (id == STM32_SPI_ID_ERROR)
  {
    return;
  }
  auto* spi = STM32SPI::map[id];
  if (spi)
  {
    spi->FinishTransfer(true, ErrorCode::OK);
  }
}

extern "C" void HAL_SPI_ErrorCallback(SPI_HandleTypeDef* hspi)
{
  const auto id = STM32_SPI_GetID(hspi->Instance);
  if (id == STM32_SPI_ID_ERROR)
  {
    return;
  }
  auto* spi = STM32SPI::map[id];
  if (spi)
  {
    spi->FinishTransfer(true, ErrorCode::FAILED);
  }
}

#endif
