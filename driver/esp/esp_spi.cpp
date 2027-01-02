#include "esp_spi.hpp"

#include <algorithm>
#include <array>
#include <cstdlib>
#include <cstring>

#include "driver/gpio.h"
#include "driver/spi_common.h"
#include "esp_attr.h"
#if SOC_CACHE_INTERNAL_MEM_VIA_L1CACHE
#include "esp_cache.h"
#endif
#include "esp_clk_tree.h"
#include "esp_err.h"
#include "esp_memory_utils.h"
#if SOC_CACHE_INTERNAL_MEM_VIA_L1CACHE
#include "esp_private/esp_cache_private.h"
#endif
#include "esp_private/periph_ctrl.h"
#include "esp_private/spi_common_internal.h"
#include "esp_timer.h"
#if SOC_GDMA_SUPPORTED
#include "esp_private/gdma.h"
#endif
#include "esp_rom_gpio.h"
#include "hal/spi_hal.h"
#include "libxr_def.hpp"
#include "libxr_mem.hpp"
#include "soc/spi_periph.h"
#include "timebase.hpp"

namespace LibXR
{
namespace
{

uint8_t ResolveSpiMode(SPI::ClockPolarity polarity, SPI::ClockPhase phase)
{
  if (polarity == SPI::ClockPolarity::LOW)
  {
    return (phase == SPI::ClockPhase::EDGE_1) ? 0U : 1U;
  }
  return (phase == SPI::ClockPhase::EDGE_1) ? 2U : 3U;
}

spi_dma_ctx_t* ToDmaCtx(void* ctx) { return reinterpret_cast<spi_dma_ctx_t*>(ctx); }

uint64_t GetNowUs() { return static_cast<uint64_t>(Timebase::GetMicroseconds()); }

uint64_t CalcPollingTimeoutUs(size_t size, uint32_t bus_hz, bool in_isr)
{
  if (in_isr)
  {
    return 100ULL;
  }
  const uint32_t safe_hz = (bus_hz == 0U) ? 1U : bus_hz;
  const uint64_t bits = static_cast<uint64_t>(size) * 8ULL;
  const uint64_t wire_time_us = (bits * 1000000ULL + safe_hz - 1ULL) / safe_hz;
  // Keep a generous margin for bus contention / APB jitter while staying
  // time-based.
  return std::max<uint64_t>(100ULL, wire_time_us * 8ULL + 50ULL);
}

void WritePaddedBuffer(spi_dev_t* hw, const uint8_t* tx, size_t size)
{
  static constexpr std::array<uint8_t, SOC_SPI_MAXIMUM_BUFFER_SIZE> ZERO = {};
  alignas(4) std::array<uint8_t, SOC_SPI_MAXIMUM_BUFFER_SIZE> tx_pad;
  const uint8_t* tx_data = (tx != nullptr) ? tx : ZERO.data();
  if ((tx != nullptr) && ((size & 3U) != 0U))
  {
    // spi_ll_write_buffer reads full 32-bit words; pad non-4-byte tails to avoid OOB
    // read.
    const size_t padded = (size + 3U) & ~static_cast<size_t>(3U);
    std::memcpy(tx_pad.data(), tx, size);
    std::memset(tx_pad.data() + size, 0, padded - size);
    tx_data = tx_pad.data();
  }
  spi_ll_write_buffer(hw, tx_data, size * 8U);
}

inline void ClearDmaEnableBits(spi_dev_t* hw)
{
  spi_ll_dma_rx_enable(hw, false);
  spi_ll_dma_tx_enable(hw, false);
#if CONFIG_IDF_TARGET_ESP32S2
  spi_dma_ll_rx_disable(hw);
  spi_dma_ll_tx_disable(hw);
#endif
}

bool ApplySpiConfigBounded(spi_dev_t* hw)
{
#if CONFIG_IDF_TARGET_ESP32 || CONFIG_IDF_TARGET_ESP32S2
  spi_ll_apply_config(hw);
  return true;
#else
  hw->cmd.update = 1;
  const int64_t start_us = esp_timer_get_time();
  while (hw->cmd.update != 0U)
  {
    if ((esp_timer_get_time() - start_us) >= 100LL)
    {
      return false;
    }
  }
  return true;
#endif
}

#if SOC_GDMA_SUPPORTED
esp_err_t DmaReset(gdma_channel_handle_t chan) { return gdma_reset(chan); }

esp_err_t DmaStart(gdma_channel_handle_t chan, const void* desc)
{
  return gdma_start(chan, reinterpret_cast<intptr_t>(desc));
}
#else
esp_err_t DmaReset(spi_dma_chan_handle_t chan)
{
  spi_dma_reset(chan);
  return ESP_OK;
}

esp_err_t DmaStart(spi_dma_chan_handle_t chan, const void* desc)
{
  spi_dma_start(chan, const_cast<void*>(desc));
  return ESP_OK;
}
#endif

#if SOC_CACHE_INTERNAL_MEM_VIA_L1CACHE
bool CacheSyncDmaBuffer(const void* addr, size_t size, int flags, size_t cache_align)
{
  if ((addr == nullptr) || (size == 0U))
  {
    return true;
  }

  const size_t sync_size =
      ((flags & ESP_CACHE_MSYNC_FLAG_UNALIGNED) != 0)
          ? size
          : (((size + cache_align - 1U) / cache_align) * cache_align);
  return esp_cache_msync(const_cast<void*>(addr), sync_size, flags) == ESP_OK;
}
#endif

size_t ResolveDmaCacheAlignment()
{
  size_t align = 4U;
#if SOC_CACHE_INTERNAL_MEM_VIA_L1CACHE
  size_t int_align = 0U;
  if (esp_cache_get_alignment(MALLOC_CAP_INTERNAL, &int_align) == ESP_OK &&
      int_align > 0U)
  {
    align = std::max(align, int_align);
  }
#endif
  return align;
}

bool IsDmaBufferAligned(RawData buf, size_t align)
{
  if ((buf.addr_ == nullptr) || (buf.size_ == 0U) || !esp_ptr_dma_capable(buf.addr_))
  {
    return false;
  }
  return (reinterpret_cast<uintptr_t>(buf.addr_) % align) == 0U &&
         (buf.size_ % align) == 0U;
}

}  // namespace

ESP32SPI::ESP32SPI(spi_host_device_t host, int sclk_pin, int miso_pin, int mosi_pin,
                   RawData dma_rx, RawData dma_tx, SPI::Configuration config,
                   uint32_t dma_enable_min_size, bool enable_dma)
    : SPI(dma_rx, dma_tx),
      host_(host),
      sclk_pin_(sclk_pin),
      miso_pin_(miso_pin),
      mosi_pin_(mosi_pin),
      dma_enable_min_size_(dma_enable_min_size),
      dma_requested_(enable_dma),
      dma_cache_align_(ResolveDmaCacheAlignment())
{
  ASSERT(host_ != SPI1_HOST);
  ASSERT(host_ < SPI_HOST_MAX);
  ASSERT(static_cast<int>(host_) < SOC_SPI_PERIPH_NUM);
  ASSERT(dma_rx.addr_ != nullptr);
  ASSERT(dma_tx.addr_ != nullptr);
  ASSERT(dma_rx.size_ > 0U);
  ASSERT(dma_tx.size_ > 0U);
  if (dma_requested_)
  {
    const bool rx_ok = IsDmaBufferAligned(dma_rx, dma_cache_align_);
    const bool tx_ok = IsDmaBufferAligned(dma_tx, dma_cache_align_);
    const bool db_ok =
        !config.double_buffer ||
        (IsDmaBufferAligned({dma_rx.addr_, dma_rx.size_ / 2U}, dma_cache_align_) &&
         IsDmaBufferAligned({dma_tx.addr_, dma_tx.size_ / 2U}, dma_cache_align_));
    REQUIRE(rx_ok && tx_ok && db_ok);
  }

  if (InitializeHardware() != ErrorCode::OK)
  {
    REQUIRE(false);
    return;
  }

  if (ConfigurePins() != ErrorCode::OK)
  {
    REQUIRE(false);
    return;
  }

  if (InstallInterrupt() != ErrorCode::OK)
  {
    REQUIRE(false);
    return;
  }

  if (dma_requested_)
  {
    const ErrorCode dma_ans = InitDmaBackend(dma_rx.size_, dma_tx.size_);
    REQUIRE(dma_ans == ErrorCode::OK);
    if (dma_ans != ErrorCode::OK)
    {
      return;
    }
  }

  if (SetConfig(config) != ErrorCode::OK)
  {
    REQUIRE(false);
    return;
  }
}

bool ESP32SPI::Acquire() { return !busy_.TestAndSet(); }

void ESP32SPI::Release() { busy_.Clear(); }

void ESP32SPI::ConfigureMasterRegisters()
{
  spi_ll_master_init(hw_);

  const spi_line_mode_t line_mode = {
      .cmd_lines = 1,
      .addr_lines = 1,
      .data_lines = 1,
  };
  spi_ll_master_set_line_mode(hw_, line_mode);
  spi_ll_set_half_duplex(hw_, false);
  spi_ll_set_tx_lsbfirst(hw_, false);
  spi_ll_set_rx_lsbfirst(hw_, false);
  spi_ll_set_mosi_delay(hw_, 0, 0);
  spi_ll_enable_mosi(hw_, 1);
  spi_ll_enable_miso(hw_, 1);
  spi_ll_set_dummy(hw_, 0);
  spi_ll_set_command_bitlen(hw_, 0);
  spi_ll_set_addr_bitlen(hw_, 0);
  spi_ll_set_command(hw_, 0, 0, false);
  spi_ll_set_address(hw_, 0, 0, false);
  hw_->user.usr_command = 0;
  hw_->user.usr_addr = 0;
  PERIPH_RCC_ATOMIC()
  {
    (void)__DECLARE_RCC_ATOMIC_ENV;
    spi_ll_set_clk_source(hw_, SPI_CLK_SRC_DEFAULT);
  }
  ClearDmaEnableBits(hw_);
}

ErrorCode ESP32SPI::InitializeHardware()
{
  if (initialized_)
  {
    return ErrorCode::OK;
  }

  if ((host_ <= SPI1_HOST) || (host_ >= SPI_HOST_MAX) ||
      (static_cast<int>(host_) >= SOC_SPI_PERIPH_NUM))
  {
    return ErrorCode::ARG_ERR;
  }

  const auto& signal = spi_periph_signal[host_];
  hw_ = signal.hw;
  if (hw_ == nullptr)
  {
    return ErrorCode::NOT_SUPPORT;
  }

  PERIPH_RCC_ATOMIC()
  {
    (void)__DECLARE_RCC_ATOMIC_ENV;
    spi_ll_enable_bus_clock(host_, true);
    spi_ll_reset_register(host_);
    spi_ll_enable_clock(host_, true);
  }
  ConfigureMasterRegisters();

  if (ResolveClockSource(source_clock_hz_) != ErrorCode::OK)
  {
    return ErrorCode::INIT_ERR;
  }

  spi_ll_disable_int(hw_);
  spi_ll_clear_int_stat(hw_);
  initialized_ = true;
  return ErrorCode::OK;
}

ErrorCode ESP32SPI::ConfigurePins()
{
  if (!initialized_ || (hw_ == nullptr))
  {
    return ErrorCode::STATE_ERR;
  }

  const auto& signal = spi_periph_signal[host_];

  if (sclk_pin_ >= 0)
  {
    if (!GPIO_IS_VALID_OUTPUT_GPIO(sclk_pin_))
    {
      return ErrorCode::ARG_ERR;
    }
    esp_rom_gpio_pad_select_gpio(static_cast<uint32_t>(sclk_pin_));
    esp_rom_gpio_connect_out_signal(sclk_pin_, signal.spiclk_out, false, false);
    gpio_input_enable(static_cast<gpio_num_t>(sclk_pin_));
    esp_rom_gpio_connect_in_signal(sclk_pin_, signal.spiclk_in, false);
  }

  if (mosi_pin_ >= 0)
  {
    if (!GPIO_IS_VALID_OUTPUT_GPIO(mosi_pin_))
    {
      return ErrorCode::ARG_ERR;
    }
    esp_rom_gpio_pad_select_gpio(static_cast<uint32_t>(mosi_pin_));
    esp_rom_gpio_connect_out_signal(mosi_pin_, signal.spid_out, false, false);
    gpio_input_enable(static_cast<gpio_num_t>(mosi_pin_));
    esp_rom_gpio_connect_in_signal(mosi_pin_, signal.spid_in, false);
  }

  if (miso_pin_ >= 0)
  {
    if (!GPIO_IS_VALID_GPIO(miso_pin_))
    {
      return ErrorCode::ARG_ERR;
    }
    gpio_input_enable(static_cast<gpio_num_t>(miso_pin_));
    esp_rom_gpio_connect_in_signal(miso_pin_, signal.spiq_in, false);
  }

  return ErrorCode::OK;
}

ErrorCode ESP32SPI::ResolveClockSource(uint32_t& source_hz)
{
  source_hz = 0;
  const esp_err_t err =
      esp_clk_tree_src_get_freq_hz(static_cast<soc_module_clk_t>(SPI_CLK_SRC_DEFAULT),
                                   ESP_CLK_TREE_SRC_FREQ_PRECISION_CACHED, &source_hz);
  if ((err != ESP_OK) || (source_hz == 0))
  {
    return ErrorCode::INIT_ERR;
  }
  return ErrorCode::OK;
}

ErrorCode ESP32SPI::InstallInterrupt()
{
  if (intr_installed_)
  {
    return ErrorCode::OK;
  }

  const int irq_source = static_cast<int>(spi_periph_signal[host_].irq);
  if (esp_intr_alloc(irq_source, 0, &ESP32SPI::SpiIsrEntry, this, &intr_handle_) !=
      ESP_OK)
  {
    intr_handle_ = nullptr;
    return ErrorCode::INIT_ERR;
  }

  intr_installed_ = true;
  return ErrorCode::OK;
}

ErrorCode ESP32SPI::InitDmaBackend(size_t rx_size, size_t tx_size)
{
  if (dma_enabled_)
  {
    return ErrorCode::OK;
  }

  spi_dma_ctx_t* ctx = nullptr;
  if (spicommon_dma_chan_alloc(host_, SPI_DMA_CH_AUTO, &ctx) != ESP_OK)
  {
    return ErrorCode::INIT_ERR;
  }

  const size_t cfg_max_size = std::max(rx_size, tx_size);
  int actual_max_size = 0;
  if (spicommon_dma_desc_alloc(ctx, static_cast<int>(cfg_max_size), &actual_max_size) !=
      ESP_OK)
  {
    (void)spicommon_dma_chan_free(ctx);
    return ErrorCode::INIT_ERR;
  }

  dma_ctx_ = ctx;
  dma_enabled_ = true;
  dma_max_transfer_bytes_ = std::min<size_t>(
      {static_cast<size_t>(actual_max_size), rx_size, tx_size, MAX_DMA_TRANSFER_BYTES});

  if (dma_max_transfer_bytes_ == 0U)
  {
    return ErrorCode::INIT_ERR;
  }

  return ErrorCode::OK;
}

void ESP32SPI::SpiIsrEntry(void* arg)
{
  auto* spi = static_cast<ESP32SPI*>(arg);
  if (spi != nullptr)
  {
    spi->HandleInterrupt();
  }
}

void ESP32SPI::HandleInterrupt()
{
  if ((hw_ == nullptr) || !initialized_)
  {
    return;
  }

  if (!async_running_.IsSet())
  {
    spi_ll_clear_int_stat(hw_);
    return;
  }

  if (!spi_ll_usr_is_done(hw_))
  {
    return;
  }

  if (it_active_)
  {
    if (it_enable_rx_ && (it_rx_ptr_ != nullptr))
    {
      spi_ll_read_buffer(hw_, it_rx_ptr_ + it_offset_, it_chunk_ * 8U);
    }
    it_offset_ += it_chunk_;
    if (it_offset_ < it_total_)
    {
      if (!StartNextItChunk())
      {
        (void)ResetAndReapplyConfig();
        FinishAsync(true, ErrorCode::TIMEOUT);
      }
      return;
    }
  }

  FinishAsync(true, ErrorCode::OK);
}

void ESP32SPI::FinishAsync(bool in_isr, ErrorCode ec)
{
  if (!async_running_.IsSet())
  {
    return;
  }

  [[maybe_unused]] const bool was_it = it_active_;
  spi_ll_disable_int(hw_);
  spi_ll_clear_int_stat(hw_);
  ClearDmaEnableBits(hw_);
#if CONFIG_IDF_TARGET_ESP32
  // Keep ESP32 SPI DMA workaround state in sync with transfer lifecycle.
  if (!was_it && dma_enabled_)
  {
    spi_dma_ctx_t* ctx = ToDmaCtx(dma_ctx_);
    if (ctx != nullptr)
    {
      spicommon_dmaworkaround_idle(ctx->tx_dma_chan.chan_id);
    }
  }
#endif

#if SOC_CACHE_INTERNAL_MEM_VIA_L1CACHE
  if (!was_it && (ec == ErrorCode::OK) && (async_rx_.size_ > 0U) &&
      !CacheSyncDmaBuffer(async_rx_.addr_, async_rx_.size_, ESP_CACHE_MSYNC_FLAG_DIR_M2C,
                          dma_cache_align_))
  {
    ec = ErrorCode::FAILED;
  }
#endif

  if ((ec == ErrorCode::OK) && (read_back_.size_ > 0U) &&
      (read_back_.addr_ != async_rx_.addr_))
  {
    Memory::FastCopy(read_back_.addr_, async_rx_.addr_, read_back_.size_);
  }

  auto callback = completion_;
  completion_ = {};
  it_active_ = false;
  it_tx_ptr_ = nullptr;
  it_rx_ptr_ = nullptr;
  it_total_ = 0U;
  it_offset_ = 0U;
  it_chunk_ = 0U;
  it_enable_rx_ = false;
  async_rx_ = {};
  read_back_ = {nullptr, 0};
  async_running_.Clear();
  Release();
  callback.Run(in_isr, ec);
}

ErrorCode ESP32SPI::SetConfig(SPI::Configuration config)
{
  if (!initialized_ || (hw_ == nullptr))
  {
    return ErrorCode::STATE_ERR;
  }
  if (!Acquire())
  {
    return ErrorCode::BUSY;
  }

  ErrorCode ec = ErrorCode::OK;
  if (config.prescaler == Prescaler::UNKNOWN)
  {
    ec = ErrorCode::ARG_ERR;
  }
  else if (static_cast<uint8_t>(config.prescaler) >
           static_cast<uint8_t>(GetMaxPrescaler()))
  {
    ec = ErrorCode::NOT_SUPPORT;
  }
  else
  {
    ec = ValidateConfig(config);
    if ((ec == ErrorCode::OK) && dma_requested_ && config.double_buffer)
    {
      const size_t rx_total =
          IsDoubleBuffer() ? (GetRxBuffer(false).size_ * 2U) : GetRxBuffer(false).size_;
      const size_t tx_total =
          IsDoubleBuffer() ? (GetTxBuffer(false).size_ * 2U) : GetTxBuffer(false).size_;
      const RawData rx_slot{GetRxBuffer(false).addr_, rx_total / 2U};
      const RawData tx_slot{GetTxBuffer(false).addr_, tx_total / 2U};
      if (!IsDmaBufferAligned(rx_slot, dma_cache_align_) ||
          !IsDmaBufferAligned(tx_slot, dma_cache_align_))
      {
        ec = ErrorCode::SIZE_ERR;
      }
    }
  }

  if (ec != ErrorCode::OK)
  {
    Release();
    return ec;
  }

  const uint32_t div = PrescalerToDiv(config.prescaler);
  if ((div == 0) || (source_clock_hz_ == 0))
  {
    Release();
    return ErrorCode::ARG_ERR;
  }

  const uint32_t target_hz = source_clock_hz_ / div;
  if (target_hz == 0)
  {
    Release();
    return ErrorCode::ARG_ERR;
  }

  const int applied_hz = spi_ll_master_set_clock(hw_, static_cast<int>(source_clock_hz_),
                                                 static_cast<int>(target_hz), 128);
  if (applied_hz <= 0)
  {
    Release();
    return ErrorCode::INIT_ERR;
  }

  const uint8_t mode = ResolveSpiMode(config.clock_polarity, config.clock_phase);
  spi_ll_master_set_mode(hw_, mode);
  if (!ApplySpiConfigBounded(hw_))
  {
    initialized_ = false;
    Release();
    return ErrorCode::TIMEOUT;
  }
  applied_clock_hz_ = static_cast<uint32_t>(applied_hz);
  GetConfig() = config;

  Release();
  return ErrorCode::OK;
}

bool ESP32SPI::CanUseDma(size_t size) const
{
#if SOC_GDMA_SUPPORTED
  const bool above_threshold = (size > dma_enable_min_size_);
#else
  // Classic ESP32 / ESP32-S2 bind SPI_DMA permanently when DMA is enabled;
  // mixing CPU buffer writes (W0..W15) desynchronizes the SPI_DMA FIFO.
  const bool above_threshold = (size > 0U);
#endif
  return dma_requested_ && dma_enabled_ && (dma_ctx_ != nullptr) && above_threshold &&
         (size <= dma_max_transfer_bytes_);
}

ErrorCode ESP32SPI::EnsureReadyAndAcquire()
{
  if (!initialized_)
  {
    return ErrorCode::INIT_ERR;
  }
  if (!Acquire())
  {
    return ErrorCode::BUSY;
  }
  return ErrorCode::OK;
}

ErrorCode ESP32SPI::FinalizeSyncResult(Callback callback, bool in_isr, ErrorCode ec)
{
  callback.Run(in_isr, ec);
  return ErrorCode::OK;
}

ErrorCode ESP32SPI::ReturnAsyncStartResult(ErrorCode ec, bool started, bool dma_active)
{
  if (!started)
  {
    if (dma_active)
    {
      if (auto* ctx = ToDmaCtx(dma_ctx_))
      {
#if SOC_GDMA_SUPPORTED
        (void)gdma_stop(ctx->rx_dma_chan);
        (void)gdma_stop(ctx->tx_dma_chan);
#endif
        (void)DmaReset(ctx->rx_dma_chan);
        (void)DmaReset(ctx->tx_dma_chan);
#if CONFIG_IDF_TARGET_ESP32
        if (dma_enabled_)
        {
          spicommon_dmaworkaround_idle(ctx->tx_dma_chan.chan_id);
        }
#endif
      }
    }
    spi_ll_disable_int(hw_);
    spi_ll_clear_int_stat(hw_);
    Release();
  }
  return ec;
}

void ESP32SPI::ConfigureTransferRegisters(size_t size)
{
  static constexpr spi_line_mode_t LINE_MODE = {
      .cmd_lines = 1,
      .addr_lines = 1,
      .data_lines = 1,
  };
  const size_t bitlen = size * 8U;

  spi_ll_master_set_line_mode(hw_, LINE_MODE);
  spi_ll_set_mosi_bitlen(hw_, bitlen);
  spi_ll_set_miso_bitlen(hw_, bitlen);
  spi_ll_set_command_bitlen(hw_, 0);
  spi_ll_set_addr_bitlen(hw_, 0);
  spi_ll_set_command(hw_, 0, 0, false);
  spi_ll_set_address(hw_, 0, 0, false);
  hw_->user.usr_command = 0;
  hw_->user.usr_addr = 0;
}

ErrorCode ESP32SPI::StartAsyncTransfer(const uint8_t* tx, uint8_t* rx, size_t size,
                                       bool enable_rx, RawData read_back,
                                       Callback callback, bool& started, bool& dma_active)
{
  started = false;
  dma_active = false;

  if (!CanUseDma(size))
  {
    return ErrorCode::NOT_SUPPORT;
  }
  if ((tx == nullptr) || (size == 0U))
  {
    return ErrorCode::ARG_ERR;
  }

  spi_dma_ctx_t* ctx = ToDmaCtx(dma_ctx_);
  if (ctx == nullptr)
  {
    return ErrorCode::INIT_ERR;
  }

  dma_active = true;
#if CONFIG_IDF_TARGET_ESP32
  // Mark channel active before touching shared Classic ESP32 SPI_DMA registers so
  // a concurrent controller reset defers until this channel becomes idle.
  spicommon_dmaworkaround_transfer_active(ctx->tx_dma_chan.chan_id);
#endif

  const bool rx_enabled = enable_rx && (rx != nullptr);
  ConfigureTransferRegisters(size);

#if SOC_CACHE_INTERNAL_MEM_VIA_L1CACHE
  if (!CacheSyncDmaBuffer(tx, size,
                          ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_UNALIGNED,
                          dma_cache_align_))
  {
    return ErrorCode::FAILED;
  }
#endif

  if (enable_rx && (rx != nullptr))
  {
#if SOC_CACHE_INTERNAL_MEM_VIA_L1CACHE
    // Flush dirty cache lines and invalidate before RX DMA so cache eviction
    // cannot overwrite DMA-written SRAM.
    if (!CacheSyncDmaBuffer(
            rx, size, ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_INVALIDATE,
            dma_cache_align_))
    {
      return ErrorCode::FAILED;
    }
#endif
    spicommon_dma_desc_setup_link(ctx->dmadesc_rx, rx, static_cast<int>(size), true);
    if (DmaReset(ctx->rx_dma_chan) != ESP_OK)
    {
      return ErrorCode::INIT_ERR;
    }
    spi_hal_hw_prepare_rx(hw_);
    if (DmaStart(ctx->rx_dma_chan, ctx->dmadesc_rx) != ESP_OK)
    {
      return ErrorCode::INIT_ERR;
    }
  }
#if CONFIG_IDF_TARGET_ESP32
  else
  {
    // Keep ESP32 full-duplex TX-only DMA behavior aligned with IDF workaround.
    spi_ll_dma_rx_enable(hw_, true);
    (void)DmaStart(ctx->rx_dma_chan, nullptr);
  }
#endif

  spicommon_dma_desc_setup_link(ctx->dmadesc_tx, tx, static_cast<int>(size), false);
  if (DmaReset(ctx->tx_dma_chan) != ESP_OK)
  {
    return ErrorCode::INIT_ERR;
  }
  spi_hal_hw_prepare_tx(hw_);
  if (DmaStart(ctx->tx_dma_chan, ctx->dmadesc_tx) != ESP_OK)
  {
    return ErrorCode::INIT_ERR;
  }

  completion_ = callback;
  read_back_ = read_back;
  async_rx_ = {rx, rx_enabled ? size : 0U};
  started = true;

  // On ESP32 classic, enable data lines only after DMA descriptors/channels are
  // ready.
  spi_ll_enable_mosi(hw_, 1);
  spi_ll_enable_miso(hw_, rx_enabled ? 1 : 0);
  spi_ll_clear_int_stat(hw_);
  if (!ApplySpiConfigBounded(hw_))
  {
    started = false;
    completion_ = {};
    read_back_ = {nullptr, 0};
    async_rx_ = {};
    initialized_ = false;
    return ErrorCode::TIMEOUT;
  }
  spi_ll_enable_int(hw_);
  (void)async_running_.TestAndSet();
  spi_ll_user_start(hw_);

  return ErrorCode::OK;
}

bool ESP32SPI::StartNextItChunk()
{
  const size_t chunk = std::min(it_total_ - it_offset_, MAX_POLLING_TRANSFER_BYTES);
  it_chunk_ = chunk;
  const uint8_t* tx_chunk = (it_tx_ptr_ != nullptr) ? (it_tx_ptr_ + it_offset_) : nullptr;

  ConfigureTransferRegisters(chunk);
  spi_ll_enable_mosi(hw_, 1);
  spi_ll_enable_miso(hw_, it_enable_rx_ ? 1 : 0);
  WritePaddedBuffer(hw_, tx_chunk, chunk);
  spi_ll_clear_int_stat(hw_);
  if (!ApplySpiConfigBounded(hw_))
  {
    return false;
  }
  spi_ll_enable_int(hw_);
  spi_ll_user_start(hw_);
  return true;
}

ErrorCode ESP32SPI::StartItTransfer(const uint8_t* tx, uint8_t* rx, size_t size,
                                    bool enable_rx, RawData read_back, Callback callback)
{
  spi_ll_disable_int(hw_);
  spi_ll_clear_int_stat(hw_);
  ClearDmaEnableBits(hw_);

  const bool rx_enabled = enable_rx && (rx != nullptr);
  completion_ = callback;
  read_back_ = read_back;
  async_rx_ = {rx, rx_enabled ? size : 0U};
  it_tx_ptr_ = tx;
  it_rx_ptr_ = rx;
  it_total_ = size;
  it_offset_ = 0U;
  it_chunk_ = 0U;
  it_enable_rx_ = rx_enabled;
  it_active_ = true;
  (void)async_running_.TestAndSet();

  if (!StartNextItChunk())
  {
    spi_ll_disable_int(hw_);
    spi_ll_clear_int_stat(hw_);
    (void)ResetAndReapplyConfig();
    completion_ = {};
    it_active_ = false;
    it_tx_ptr_ = nullptr;
    it_rx_ptr_ = nullptr;
    it_total_ = 0U;
    it_offset_ = 0U;
    it_chunk_ = 0U;
    it_enable_rx_ = false;
    async_rx_ = {};
    read_back_ = {nullptr, 0};
    async_running_.Clear();
    Release();
    return ErrorCode::TIMEOUT;
  }
  return ErrorCode::OK;
}

ErrorCode ESP32SPI::ExecuteChunk(const uint8_t* tx, uint8_t* rx, size_t size,
                                 bool enable_rx, bool in_isr)
{
  if ((size == 0U) || (size > MAX_POLLING_TRANSFER_BYTES))
  {
    return ErrorCode::SIZE_ERR;
  }

  ClearDmaEnableBits(hw_);
  ConfigureTransferRegisters(size);
  spi_ll_enable_mosi(hw_, 1);
  spi_ll_enable_miso(hw_, enable_rx ? 1 : 0);
  WritePaddedBuffer(hw_, tx, size);
  spi_ll_clear_int_stat(hw_);
  if (!ApplySpiConfigBounded(hw_))
  {
    (void)ResetAndReapplyConfig();
    return ErrorCode::TIMEOUT;
  }
  spi_ll_user_start(hw_);

  const uint32_t active_hz =
      (applied_clock_hz_ != 0U) ? applied_clock_hz_ : GetBusSpeed();
  const uint64_t timeout_us = CalcPollingTimeoutUs(size, active_hz, in_isr);
  const uint64_t start_us = GetNowUs();
  while (!spi_ll_usr_is_done(hw_))
  {
    if ((GetNowUs() - start_us) > timeout_us)
    {
      (void)ResetAndReapplyConfig();
      return ErrorCode::TIMEOUT;
    }
  }

  if (enable_rx && (rx != nullptr))
  {
    spi_ll_read_buffer(hw_, rx, size * 8U);
  }
  spi_ll_clear_int_stat(hw_);
  return ErrorCode::OK;
}

bool ESP32SPI::ResetAndReapplyConfig()
{
  // Stop hardware before releasing ownership so CS never deasserts mid-shift.
  spi_ll_disable_int(hw_);
  if (auto* ctx = ToDmaCtx(dma_ctx_))
  {
#if SOC_GDMA_SUPPORTED
    (void)gdma_stop(ctx->rx_dma_chan);
    (void)gdma_stop(ctx->tx_dma_chan);
#endif
    (void)DmaReset(ctx->rx_dma_chan);
    (void)DmaReset(ctx->tx_dma_chan);
  }
  PERIPH_RCC_ATOMIC()
  {
    (void)__DECLARE_RCC_ATOMIC_ENV;
    spi_ll_reset_register(host_);
    spi_ll_enable_clock(host_, true);
  }
  ConfigureMasterRegisters();
  const auto config = GetConfig();
  const uint32_t divider = PrescalerToDiv(config.prescaler);
  spi_ll_master_set_mode(hw_, ResolveSpiMode(config.clock_polarity, config.clock_phase));
  if (divider != 0U && source_clock_hz_ != 0U)
  {
    const int applied_hz =
        spi_ll_master_set_clock(hw_, static_cast<int>(source_clock_hz_),
                                static_cast<int>(source_clock_hz_ / divider), 128);
    if (applied_hz > 0)
    {
      applied_clock_hz_ = static_cast<uint32_t>(applied_hz);
    }
  }
  if (!ApplySpiConfigBounded(hw_))
  {
    initialized_ = false;
    return false;
  }
  spi_ll_clear_int_stat(hw_);
  return true;
}

ErrorCode ESP32SPI::ExecuteTransfer(const uint8_t* tx, uint8_t* rx, size_t size,
                                    bool enable_rx, bool in_isr)
{
  size_t offset = 0U;
  while (offset < size)
  {
    const size_t remain = size - offset;
    const size_t chunk = std::min(remain, MAX_POLLING_TRANSFER_BYTES);
    const uint8_t* tx_chunk = (tx != nullptr) ? (tx + offset) : nullptr;
    uint8_t* rx_chunk = (enable_rx && (rx != nullptr)) ? (rx + offset) : nullptr;

    const ErrorCode ec = ExecuteChunk(tx_chunk, rx_chunk, chunk, enable_rx, in_isr);
    if (ec != ErrorCode::OK)
    {
      return ec;
    }
    offset += chunk;
  }

  return ErrorCode::OK;
}

ErrorCode ESP32SPI::ReadAndWrite(RawData read_data, ConstRawData write_data,
                                 Callback callback, bool in_isr)
{
  if ((read_data.size_ && !read_data.addr_) || (write_data.size_ && !write_data.addr_))
  {
    return ErrorCode::ARG_ERR;
  }
  const size_t need = std::max(read_data.size_, write_data.size_);
  if (need == 0U)
  {
    return FinalizeSyncResult(callback, in_isr, ErrorCode::OK);
  }

  const ErrorCode lock_ec = EnsureReadyAndAcquire();
  if (lock_ec != ErrorCode::OK)
  {
    return lock_ec;
  }

  RawData rx = GetRxBuffer();
  RawData tx = GetTxBuffer();
  if (rx.size_ < need || tx.size_ < need)
  {
    Release();
    return ErrorCode::SIZE_ERR;
  }

  auto* tx_ptr = static_cast<uint8_t*>(tx.addr_);
  if (write_data.size_ > 0U && write_data.addr_ != tx_ptr)
  {
    Memory::FastCopy(tx_ptr, write_data.addr_, write_data.size_);
  }
  if (need > write_data.size_)
  {
    Memory::FastSet(tx_ptr + write_data.size_, 0x00, need - write_data.size_);
  }

  if (CanUseDma(need))
  {
    bool started = false;
    bool dma_active = false;
    const ErrorCode ec =
        StartAsyncTransfer(tx_ptr, static_cast<uint8_t*>(rx.addr_), need, true, read_data,
                           callback, started, dma_active);
    return ReturnAsyncStartResult(ec, started, dma_active);
  }
#if !SOC_GDMA_SUPPORTED
  if (dma_enabled_)
  {
    Release();
    return (need > dma_max_transfer_bytes_) ? ErrorCode::SIZE_ERR : ErrorCode::INIT_ERR;
  }
#endif
  if (need > dma_enable_min_size_)
  {
    if (intr_installed_)
    {
      return StartItTransfer(tx_ptr, static_cast<uint8_t*>(rx.addr_), need, true,
                             read_data, callback);
    }
    Release();
    return ErrorCode::NOT_SUPPORT;
  }

  const ErrorCode ec =
      ExecuteTransfer(tx_ptr, static_cast<uint8_t*>(rx.addr_), need, true, in_isr);
  if (ec == ErrorCode::OK)
  {
    if (read_data.size_ > 0U && read_data.addr_ != rx.addr_)
    {
      Memory::FastCopy(read_data.addr_, rx.addr_, read_data.size_);
    }
  }

  Release();
  return FinalizeSyncResult(callback, in_isr, ec);
}

ErrorCode ESP32SPI::Transfer(bool second, size_t size, Callback callback, bool in_isr)
{
  if (size == 0U)
  {
    return FinalizeSyncResult(callback, in_isr, ErrorCode::OK);
  }

  const ErrorCode lock_ec = EnsureReadyAndAcquire();
  if (lock_ec != ErrorCode::OK)
  {
    return lock_ec;
  }

  RawData rx = GetRxBuffer(second);
  RawData tx = GetTxBuffer(second);
  if (rx.size_ < size || tx.size_ < size)
  {
    Release();
    return ErrorCode::SIZE_ERR;
  }

  if (CanUseDma(size))
  {
    bool started = false;
    bool dma_active = false;
    const ErrorCode ec = StartAsyncTransfer(static_cast<const uint8_t*>(tx.addr_),
                                            static_cast<uint8_t*>(rx.addr_), size, true,
                                            {nullptr, 0}, callback, started, dma_active);
    return ReturnAsyncStartResult(ec, started, dma_active);
  }
#if !SOC_GDMA_SUPPORTED
  if (dma_enabled_)
  {
    Release();
    return (size > dma_max_transfer_bytes_) ? ErrorCode::SIZE_ERR : ErrorCode::INIT_ERR;
  }
#endif
  if (size > dma_enable_min_size_)
  {
    if (intr_installed_)
    {
      return StartItTransfer(static_cast<const uint8_t*>(tx.addr_),
                             static_cast<uint8_t*>(rx.addr_), size, true, {nullptr, 0},
                             callback);
    }
    Release();
    return ErrorCode::NOT_SUPPORT;
  }

  const ErrorCode ec =
      ExecuteTransfer(static_cast<const uint8_t*>(tx.addr_),
                      static_cast<uint8_t*>(rx.addr_), size, true, in_isr);

  Release();
  return FinalizeSyncResult(callback, in_isr, ec);
}

uint32_t ESP32SPI::GetMaxBusSpeed() const { return source_clock_hz_; }

SPI::Prescaler ESP32SPI::GetMaxPrescaler() const
{
#if CONFIG_IDF_TARGET_ESP32 || CONFIG_IDF_TARGET_ESP32S2
  return Prescaler::DIV_65536;
#else
  return Prescaler::DIV_1024;
#endif
}

}  // namespace LibXR
