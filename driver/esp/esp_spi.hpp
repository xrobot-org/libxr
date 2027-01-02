#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_def.hpp"
#include "esp_intr_alloc.h"
#include "hal/spi_ll.h"
#include "hal/spi_types.h"
#include "soc/soc_caps.h"
#include "spi.hpp"

namespace LibXR
{

/**
 * @class ESP32SPI
 * @brief ESP32 SPI 主机驱动实现，支持 DMA 与轮询传输
 *        ESP32 SPI master driver supporting DMA and polling transfers.
 */
class ESP32SPI : public SPI
{
 public:
  /**
   * @brief 构造 ESP32SPI 主机驱动实例 / Construct an ESP32SPI master driver instance.
   * @param host ESP-IDF SPI 主机设备 / ESP-IDF SPI host device.
   * @param sclk_pin SCLK 引脚号 / SCLK pin number.
   * @param miso_pin MISO 引脚号 / MISO pin number.
   * @param mosi_pin MOSI 引脚号 / MOSI pin number.
   * @param dma_rx RX DMA 缓冲区（必须位于支持 DMA 的内部存储器，且按 4 B 与芯片
   *               D-Cache 行大小对齐且长度为整数倍；若启用 `double_buffer`，
   *               每半区 `size / 2` 也必须非零且满足对齐与倍数要求）/
   *               RX DMA buffer (must reside in DMA-capable internal RAM, with 4 B and
   *               chip cache-line aligned address and size multiple; when
   *               `double_buffer` is enabled, each half-buffer (`size / 2`) must also
   *               be non-zero and satisfy the alignment and size-multiple requirement).
   * @param dma_tx TX DMA 缓冲区（必须位于支持 DMA 的内部存储器，且按 4 B 与芯片
   *               D-Cache 行大小对齐且长度为整数倍；若启用 `double_buffer`，
   *               每半区 `size / 2` 也必须非零且满足对齐与倍数要求）/
   *               TX DMA buffer (must reside in DMA-capable internal RAM, with 4 B and
   *               chip cache-line aligned address and size multiple; when
   *               `double_buffer` is enabled, each half-buffer (`size / 2`) must also
   *               be non-zero and satisfy the alignment and size-multiple requirement).
   * @param config 初始 SPI 总线配置 / Initial SPI bus configuration.
   * @param dma_enable_min_size 轮询传输的最大字节数阈值（GDMA 芯片或 `enable_dma=false`
   *                            时，长度不超过该值走轮询，超过该值优先走 DMA、否则走中断；
   *                            `ESP32`/`ESP32-S2` 在 `enable_dma=true` 时，所有通过容量与
   *                            DMA 上限检查的非零传输均走 DMA）/
   *                            Polling transfer byte threshold (on GDMA targets or with
   *                            DMA disabled, transfers of at most this size use polling,
   *                            while larger transfers use DMA when available or
   *                            interrupts otherwise; on `ESP32` and `ESP32-S2` with DMA
   *                            enabled, all accepted non-zero transfers use DMA).
   * @param enable_dma 是否允许使用 DMA / Whether DMA mode is enabled.
   */
  ESP32SPI(spi_host_device_t host, int sclk_pin, int miso_pin, int mosi_pin,
           RawData dma_rx, RawData dma_tx,
           SPI::Configuration config =
               {
                   SPI::ClockPolarity::LOW,
                   SPI::ClockPhase::EDGE_1,
                   SPI::Prescaler::DIV_8,
                   false,
               },
           uint32_t dma_enable_min_size = 3U, bool enable_dma = true);

  ErrorCode ReadAndWrite(RawData read_data, ConstRawData write_data, Callback callback,
                         bool in_isr = false) override;

  ErrorCode SetConfig(SPI::Configuration config) override;

  ErrorCode Transfer(bool second, size_t size, Callback callback,
                     bool in_isr = false) override;

  uint32_t GetMaxBusSpeed() const override;

  Prescaler GetMaxPrescaler() const override;

 private:
  static constexpr size_t MAX_POLLING_TRANSFER_BYTES = SOC_SPI_MAXIMUM_BUFFER_SIZE;
  static constexpr size_t MAX_DMA_TRANSFER_BYTES = SPI_LL_DMA_MAX_BIT_LEN / 8U;

  bool Acquire();

  void Release();

  void ConfigureMasterRegisters();

  ErrorCode InitializeHardware();

  bool ResetAndReapplyConfig();

  ErrorCode ConfigurePins();

  ErrorCode ResolveClockSource(uint32_t& source_hz);

  ErrorCode InstallInterrupt();

  ErrorCode InitDmaBackend(size_t rx_size, size_t tx_size);

  static void SpiIsrEntry(void* arg);

  void HandleInterrupt();

  void FinishAsync(bool in_isr, ErrorCode ec);

  bool CanUseDma(size_t size) const;

  ErrorCode EnsureReadyAndAcquire();

  static ErrorCode FinalizeSyncResult(Callback callback, bool in_isr, ErrorCode ec);

  ErrorCode ReturnAsyncStartResult(ErrorCode ec, bool started, bool dma_active);

  ErrorCode StartAsyncTransfer(const uint8_t* tx, uint8_t* rx, size_t size,
                               bool enable_rx, RawData read_back, Callback callback,
                               bool& started, bool& dma_active);

  ErrorCode StartItTransfer(const uint8_t* tx, uint8_t* rx, size_t size, bool enable_rx,
                            RawData read_back, Callback callback);

  bool StartNextItChunk();

  void ConfigureTransferRegisters(size_t size);

  ErrorCode ExecuteChunk(const uint8_t* tx, uint8_t* rx, size_t size, bool enable_rx,
                         bool in_isr);

  ErrorCode ExecuteTransfer(const uint8_t* tx, uint8_t* rx, size_t size, bool enable_rx,
                            bool in_isr);

  spi_host_device_t host_;
  spi_dev_t* hw_ = nullptr;
  int sclk_pin_;
  int miso_pin_;
  int mosi_pin_;
  uint32_t source_clock_hz_ = 0;
  class AtomicFlag
  {
   public:
    LIBXR_ALWAYS_INLINE void Clear() noexcept
    {
      value_.store(0U, std::memory_order_release);
    }
    [[nodiscard]] LIBXR_ALWAYS_INLINE bool IsSet() const noexcept
    {
      return value_.load(std::memory_order_acquire) != 0U;
    }
    [[nodiscard]] LIBXR_ALWAYS_INLINE bool TestAndSet() noexcept
    {
      return value_.exchange(1U, std::memory_order_acq_rel) != 0U;
    }

   private:
    std::atomic<uint32_t> value_{0U};
  };

  AtomicFlag busy_{};
  bool initialized_ = false;
  uint32_t applied_clock_hz_ = 0U;
  uint32_t dma_enable_min_size_ = 3U;
  bool dma_requested_ = true;
  intr_handle_t intr_handle_ = nullptr;
  bool intr_installed_ = false;
  bool dma_enabled_ = false;
  void* dma_ctx_ = nullptr;
  size_t dma_max_transfer_bytes_ = 0;
  size_t dma_cache_align_ = 4U;
  AtomicFlag async_running_{};
  bool it_active_ = false;
  const uint8_t* it_tx_ptr_ = nullptr;
  uint8_t* it_rx_ptr_ = nullptr;
  size_t it_total_ = 0U;
  size_t it_offset_ = 0U;
  size_t it_chunk_ = 0U;
  bool it_enable_rx_ = false;
  RawData read_back_ = {nullptr, 0};
  Callback completion_;
  RawData async_rx_;
};

}  // namespace LibXR
