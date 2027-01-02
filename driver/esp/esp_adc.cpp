#include "esp_adc.hpp"

#include <cstring>

#include "esp_adc/adc_cali_scheme.h"
#include "esp_clk_tree.h"
#include "esp_private/adc_private.h"
#include "esp_private/adc_share_hw_ctrl.h"
#include "esp_private/esp_clk_tree_common.h"
#include "esp_private/gpio.h"
#include "esp_private/sar_periph_ctrl.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#if SOC_ADC_DIG_CTRL_SUPPORTED && !SOC_ADC_RTC_CTRL_SUPPORTED && (SOC_ADC_PERIPH_NUM > 1)
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#endif
#include "hal/adc_hal_common.h"
#include "hal/adc_ll.h"
#if CONFIG_IDF_TARGET_ESP32 || CONFIG_IDF_TARGET_ESP32S2 || CONFIG_IDF_TARGET_ESP32S3
#define sens_dev_t sens_dev_s
#include "hal/adc_oneshot_hal.h"
#undef sens_dev_t
#else
#include "hal/adc_oneshot_hal.h"
#endif

#if defined(CONFIG_IDF_TARGET_ESP32) && CONFIG_IDF_TARGET_ESP32 && \
    defined(CONFIG_ESP_WIFI_ENABLED) && CONFIG_ESP_WIFI_ENABLED
#include "esp_wifi.h"
#endif

#ifndef ANALOG_CLOCK_ENABLE
#define ANALOG_CLOCK_ENABLE() ((void)0)
#endif
#ifndef ANALOG_CLOCK_DISABLE
#define ANALOG_CLOCK_DISABLE() ((void)0)
#endif

extern portMUX_TYPE rtc_spinlock;

namespace LibXR
{

static_assert(SOC_ADC_MAX_CHANNEL_NUM <= 32);

namespace
{

constexpr uint32_t DEFAULT_LINE_FITTING_VREF_MV = 1100U;
constexpr int64_t ONESHOT_CONVERT_TIMEOUT_US = 2000LL;
#if SOC_ADC_DIG_CTRL_SUPPORTED && !SOC_ADC_RTC_CTRL_SUPPORTED && (SOC_ADC_PERIPH_NUM > 1)
StaticSemaphore_t shared_oneshot_mutex_buf;
SemaphoreHandle_t shared_oneshot_mutex = nullptr;
#endif

bool ConvertOneshotBounded(adc_oneshot_hal_ctx_t* hal, int& out_raw)
{
  const uint32_t event = (hal->unit == ADC_UNIT_1) ? ADC_LL_EVENT_ADC1_ONESHOT_DONE
                                                   : ADC_LL_EVENT_ADC2_ONESHOT_DONE;
  uint32_t read_delay_us = 0U;

  adc_oneshot_ll_clear_event(event);
  adc_oneshot_ll_disable_all_unit();
  adc_oneshot_ll_enable(hal->unit);

  const int64_t start_us = esp_timer_get_time();

#if SOC_ADC_DIG_CTRL_SUPPORTED && !SOC_ADC_RTC_CTRL_SUPPORTED
  const uint32_t adc_ctrl_clk =
      hal->clk_src_freq_hz / (ADC_LL_CLKM_DIV_NUM_DEFAULT +
                              ADC_LL_CLKM_DIV_A_DEFAULT / ADC_LL_CLKM_DIV_B_DEFAULT + 1U);
  uint32_t sample_delay_us = (adc_ctrl_clk > 0U && adc_ctrl_clk < APB_CLK_FREQ / 8U)
                                 ? (((1000U * 1000U) / adc_ctrl_clk + 1U) * 3U)
                                 : 0U;
  adc_oneshot_ll_start(false);
  esp_rom_delay_us(sample_delay_us);
  adc_oneshot_ll_start(true);
#if ADC_LL_DELAY_CYCLE_AFTER_DONE_SIGNAL
  const uint32_t sar_clk = adc_ctrl_clk / ADC_LL_DIGI_SAR_CLK_DIV_DEFAULT;
  if (sar_clk > 0U)
  {
    read_delay_us =
        ((1000U * 1000U) / sar_clk + 1U) * ADC_LL_DELAY_CYCLE_AFTER_DONE_SIGNAL;
  }
#endif
#elif CONFIG_IDF_TARGET_ESP32 || CONFIG_IDF_TARGET_ESP32S2 || CONFIG_IDF_TARGET_ESP32S3
  if (hal->unit == ADC_UNIT_1)
  {
    while (HAL_FORCE_READ_U32_REG_FIELD(SENS.sar_slave_addr1, meas_status) != 0)
    {
      if ((esp_timer_get_time() - start_us) >= ONESHOT_CONVERT_TIMEOUT_US)
      {
        adc_oneshot_ll_disable_all_unit();
        return false;
      }
    }
#if CONFIG_IDF_TARGET_ESP32
    SENS.sar_meas_start1.meas1_start_sar = 0;
    SENS.sar_meas_start1.meas1_start_sar = 1;
#else
    SENS.sar_meas1_ctrl2.meas1_start_sar = 0;
    SENS.sar_meas1_ctrl2.meas1_start_sar = 1;
#endif
  }
  else
  {
    adc_oneshot_ll_start(hal->unit);
  }
#else
  adc_oneshot_ll_start(hal->unit);
#endif

  while (!adc_oneshot_ll_get_event(event))
  {
    if ((esp_timer_get_time() - start_us) >= ONESHOT_CONVERT_TIMEOUT_US)
    {
      adc_oneshot_ll_disable_all_unit();
      return false;
    }
  }

  esp_rom_delay_us(read_delay_us);
  out_raw = adc_oneshot_ll_get_raw_result(hal->unit);
  bool valid = true;
#if SOC_ADC_ARBITER_SUPPORTED
  if (hal->unit == ADC_UNIT_2)
  {
    valid = adc_oneshot_ll_raw_check_valid(ADC_UNIT_2, out_raw);
    if (!valid)
    {
      out_raw = -1;
    }
  }
#endif
  adc_oneshot_ll_disable_all_unit();
  return valid;
}

}  // namespace

ESP32ADC::Channel::Channel() : parent_(nullptr), idx_(0), channel_num_(0) {}

ESP32ADC::Channel::Channel(ESP32ADC* parent, uint8_t idx, uint8_t channel_num)
    : parent_(parent), idx_(idx), channel_num_(channel_num)
{
}

float ESP32ADC::Channel::Read() { return parent_ ? parent_->ReadChannel(idx_) : 0.f; }

ESP32ADC::ESP32ADC(adc_unit_t unit, const adc_channel_t* channels, uint8_t num_channels,
                   uint32_t freq, adc_atten_t attenuation, adc_bitwidth_t bitwidth,
                   float reference_voltage, size_t dma_buf_size)
    : unit_(unit),
      num_channels_(num_channels),
      attenuation_(attenuation),
      bitwidth_(ResolveBitwidth(bitwidth)),
      reference_voltage_(reference_voltage),
      max_raw_((1U << static_cast<uint8_t>(bitwidth_)) - 1U)
{
  ASSERT(channels != nullptr);
  ASSERT(num_channels_ > 0U);
  ASSERT(reference_voltage_ > 0.0f);
  ASSERT(max_raw_ != 0U);
  ASSERT(num_channels_ <= SOC_ADC_MAX_CHANNEL_NUM);
  if ((channels == nullptr) || (num_channels_ == 0U) || (reference_voltage_ <= 0.0f) ||
      (max_raw_ == 0U) || (num_channels_ > SOC_ADC_MAX_CHANNEL_NUM))
  {
    return;
  }

  channels_ = new Channel[num_channels_];
  channel_ids_ = new adc_channel_t[num_channels_];
  latest_voltage_bits_ = new std::atomic<uint32_t>[num_channels_];
  instance_mutex_ = xSemaphoreCreateMutexStatic(&instance_mutex_buf_);
  REQUIRE(instance_mutex_ != nullptr);
  ready_mask_.store(0U, std::memory_order_release);

  for (uint8_t i = 0; i < SOC_ADC_MAX_CHANNEL_NUM; ++i)
  {
    channel_idx_map_[i] = INVALID_CHANNEL_IDX;
    cali_handles_[i] = nullptr;
  }

  for (uint8_t i = 0; i < num_channels_; ++i)
  {
    ASSERT(IsValidChannel(channels[i]));
    const uint8_t ch = static_cast<uint8_t>(channels[i]);
    ASSERT(channel_idx_map_[ch] == INVALID_CHANNEL_IDX);
    if (!IsValidChannel(channels[i]) || (channel_idx_map_[ch] != INVALID_CHANNEL_IDX))
    {
      return;
    }

    channels_[i] = Channel(this, i, ch);
    channel_ids_[i] = channels[i];
    channel_idx_map_[ch] = i;
    latest_voltage_bits_[i].store(0U, std::memory_order_relaxed);
  }

#if defined(CONFIG_IDF_TARGET_ESP32) && CONFIG_IDF_TARGET_ESP32 && \
    defined(CONFIG_ESP_WIFI_ENABLED) && CONFIG_ESP_WIFI_ENABLED
  if (unit_ == ADC_UNIT_2)
  {
    wifi_mode_t wifi_mode = WIFI_MODE_NULL;
    const esp_err_t wifi_mode_err = esp_wifi_get_mode(&wifi_mode);
    const bool wifi_active = (wifi_mode_err == ESP_OK) && (wifi_mode != WIFI_MODE_NULL);
    ASSERT(!wifi_active);
    if (wifi_active)
    {
      return;
    }
  }
#endif

  (void)InitCalibration();

  const ContinuousInitResult cont_ans = InitContinuous(freq, dma_buf_size);
  if (cont_ans == ContinuousInitResult::STARTED)
  {
    valid_ = true;
    return;
  }

  if (cont_ans == ContinuousInitResult::FAILED)
  {
    REQUIRE(false);
    return;
  }

  const bool oneshot_ok = InitOneshot();
  REQUIRE(oneshot_ok);
  if (!oneshot_ok)
  {
    return;
  }

  valid_ = true;
}

ESP32ADC::Channel& ESP32ADC::GetChannel(uint8_t idx)
{
  ASSERT(idx < num_channels_);
  return channels_[idx];
}

float ESP32ADC::ReadChannel(uint8_t idx)
{
  ASSERT(valid_);
  ASSERT(idx < num_channels_);
  if (!valid_ || (idx >= num_channels_))
  {
    return 0.f;
  }

  if (backend_ == Backend::CONTINUOUS_DMA)
  {
#if SOC_ADC_DIG_CTRL_SUPPORTED && SOC_ADC_DMA_SUPPORTED
    if (!xPortInIsrContext())
    {
      const uint32_t ch_bit = (1U << idx);
      if ((ready_mask_.load(std::memory_order_acquire) & ch_bit) == 0U)
      {
        if ((instance_mutex_ != nullptr) &&
            (xSemaphoreTake(instance_mutex_, portMAX_DELAY) == pdTRUE))
        {
          if ((ready_mask_.load(std::memory_order_acquire) & ch_bit) == 0U)
          {
            DrainContinuousFrames(continuous_prime_timeout_ms_);
          }
          else
          {
            DrainContinuousFrames(0U);
          }
          (void)xSemaphoreGive(instance_mutex_);
        }
      }
      else if ((instance_mutex_ != nullptr) &&
               (xSemaphoreTake(instance_mutex_, 0) == pdTRUE))
      {
        DrainContinuousFrames(0U);
        (void)xSemaphoreGive(instance_mutex_);
      }
    }
#endif
    const uint32_t bits = latest_voltage_bits_[idx].load(std::memory_order_acquire);
    float voltage = 0.0f;
    std::memcpy(&voltage, &bits, sizeof(voltage));
    return voltage;
  }

  DEV_ASSERT(backend_ == Backend::ONESHOT);
  DEV_ASSERT(oneshot_inited_ && (oneshot_hal_ != nullptr));
  if (xPortInIsrContext() || !oneshot_inited_ || (oneshot_hal_ == nullptr))
  {
    return 0.f;
  }

  if ((instance_mutex_ == nullptr) ||
      (xSemaphoreTake(instance_mutex_, portMAX_DELAY) != pdTRUE))
  {
    return 0.f;
  }

#if SOC_ADC_DIG_CTRL_SUPPORTED && !SOC_ADC_RTC_CTRL_SUPPORTED && (SOC_ADC_PERIPH_NUM > 1)
  if ((shared_oneshot_mutex == nullptr) ||
      (xSemaphoreTake(shared_oneshot_mutex, portMAX_DELAY) != pdTRUE))
  {
    (void)xSemaphoreGive(instance_mutex_);
    return 0.f;
  }
  // Acquire both IDF unit locks in fixed order so native IDF adc_oneshot_read()
  // on either unit cannot touch shared APB_SARADC registers mid-conversion.
  if (adc_lock_try_acquire(ADC_UNIT_1) != ESP_OK)
  {
    (void)xSemaphoreGive(shared_oneshot_mutex);
    (void)xSemaphoreGive(instance_mutex_);
    return 0.f;
  }
  if (adc_lock_try_acquire(ADC_UNIT_2) != ESP_OK)
  {
    (void)adc_lock_release(ADC_UNIT_1);
    (void)xSemaphoreGive(shared_oneshot_mutex);
    (void)xSemaphoreGive(instance_mutex_);
    return 0.f;
  }
#else
  const esp_err_t lock_err = adc_lock_try_acquire(unit_);

  if (lock_err != ESP_OK)
  {
    (void)xSemaphoreGive(instance_mutex_);
    return 0.f;
  }
#endif

  int raw = 0;
  bool converted = false;
  bool clk_src_enabled = false;

  portENTER_CRITICAL(&rtc_spinlock);

#if SOC_ADC_DIG_CTRL_SUPPORTED && !SOC_ADC_RTC_CTRL_SUPPORTED
  const esp_err_t clk_on =
      esp_clk_tree_enable_src(static_cast<soc_module_clk_t>(oneshot_hal_->clk_src), true);

  clk_src_enabled = (clk_on == ESP_OK);
#else
  clk_src_enabled = true;
#endif

  if (clk_src_enabled)
  {
    ANALOG_CLOCK_ENABLE();
    adc_oneshot_hal_setup(oneshot_hal_, channel_ids_[idx]);
#if SOC_ADC_CALIBRATION_V1_SUPPORTED
    adc_set_hw_calibration_code(unit_, attenuation_);
#endif
  }

  portEXIT_CRITICAL(&rtc_spinlock);

  if (clk_src_enabled)
  {
    converted = ConvertOneshotBounded(oneshot_hal_, raw);
  }

#if SOC_ADC_DIG_CTRL_SUPPORTED && !SOC_ADC_RTC_CTRL_SUPPORTED
  if (clk_src_enabled)
  {
    portENTER_CRITICAL(&rtc_spinlock);
    ANALOG_CLOCK_DISABLE();
    const esp_err_t clk_off = esp_clk_tree_enable_src(
        static_cast<soc_module_clk_t>(oneshot_hal_->clk_src), false);
    portEXIT_CRITICAL(&rtc_spinlock);

    if (clk_off != ESP_OK)
    {
      converted = false;
    }
  }
#else
  if (clk_src_enabled)
  {
    portENTER_CRITICAL(&rtc_spinlock);
    ANALOG_CLOCK_DISABLE();
    portEXIT_CRITICAL(&rtc_spinlock);
  }
#endif

#if SOC_ADC_DIG_CTRL_SUPPORTED && !SOC_ADC_RTC_CTRL_SUPPORTED && (SOC_ADC_PERIPH_NUM > 1)
  const esp_err_t unlock_err_2 = adc_lock_release(ADC_UNIT_2);
  const esp_err_t unlock_err_1 = adc_lock_release(ADC_UNIT_1);
  const esp_err_t unlock_err =
      ((unlock_err_1 == ESP_OK) && (unlock_err_2 == ESP_OK)) ? ESP_OK : ESP_FAIL;
  (void)xSemaphoreGive(shared_oneshot_mutex);
#else
  const esp_err_t unlock_err = adc_lock_release(unit_);
#endif
  (void)xSemaphoreGive(instance_mutex_);

  if ((unlock_err != ESP_OK) || !converted)
  {
    return 0.f;
  }

  return RawToVoltage(idx, static_cast<uint16_t>(raw));
}

#if SOC_ADC_DIG_CTRL_SUPPORTED && !SOC_ADC_RTC_CTRL_SUPPORTED && (SOC_ADC_PERIPH_NUM > 1)
bool ESP32ADC::EnsureSharedOneshotMutex()
{
  portENTER_CRITICAL(&rtc_spinlock);
  if (shared_oneshot_mutex == nullptr)
  {
    shared_oneshot_mutex = xSemaphoreCreateMutexStatic(&shared_oneshot_mutex_buf);
  }
  const bool ok = (shared_oneshot_mutex != nullptr);
  portEXIT_CRITICAL(&rtc_spinlock);
  return ok;
}
#endif

adc_bitwidth_t ESP32ADC::ResolveBitwidth(adc_bitwidth_t bitwidth)
{
  if (bitwidth == ADC_BITWIDTH_DEFAULT)
  {
    return static_cast<adc_bitwidth_t>(SOC_ADC_RTC_MAX_BITWIDTH);
  }
  return bitwidth;
}

bool ESP32ADC::InitCalibration()
{
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
  bool calibrated = false;

  for (uint8_t i = 0; i < num_channels_; ++i)
  {
    adc_cali_curve_fitting_config_t config = {};
    config.unit_id = unit_;
    config.chan = channel_ids_[i];
    config.atten = attenuation_;
    config.bitwidth = bitwidth_;

    adc_cali_handle_t handle = nullptr;
    const esp_err_t err = adc_cali_create_scheme_curve_fitting(&config, &handle);
    if (err != ESP_OK)
    {
      continue;
    }

    cali_handles_[i] = handle;
    calibrated = true;
  }

  return calibrated;
#elif ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
  adc_cali_line_fitting_config_t config = {};
  config.unit_id = unit_;
  config.atten = attenuation_;
  config.bitwidth = bitwidth_;
#if CONFIG_IDF_TARGET_ESP32
  config.default_vref = DEFAULT_LINE_FITTING_VREF_MV;
#endif

  adc_cali_handle_t handle = nullptr;
  const esp_err_t err = adc_cali_create_scheme_line_fitting(&config, &handle);
  if (err != ESP_OK)
  {
    return false;
  }

  for (uint8_t i = 0; i < num_channels_; ++i)
  {
    cali_handles_[i] = handle;
  }

  return true;
#else
  return false;
#endif
}

float ESP32ADC::RawToVoltage(uint8_t idx, uint16_t raw) const
{
  ASSERT(idx < num_channels_);
  if (idx >= num_channels_)
  {
    return 0.f;
  }

  if (cali_handles_[idx] != nullptr)
  {
    int voltage_mv = 0;
    const esp_err_t err =
        adc_cali_raw_to_voltage(cali_handles_[idx], static_cast<int>(raw), &voltage_mv);

    if (err == ESP_OK)
    {
      return static_cast<float>(voltage_mv) / 1000.0f;
    }
  }

  return Normalize(static_cast<float>(raw));
}

float ESP32ADC::Normalize(float raw) const
{
  return (raw / static_cast<float>(max_raw_)) * reference_voltage_;
}

uint32_t ESP32ADC::ClampSampleFreq(uint32_t freq)
{
  if (freq < SOC_ADC_SAMPLE_FREQ_THRES_LOW)
  {
    return SOC_ADC_SAMPLE_FREQ_THRES_LOW;
  }
  if (freq > SOC_ADC_SAMPLE_FREQ_THRES_HIGH)
  {
    return SOC_ADC_SAMPLE_FREQ_THRES_HIGH;
  }
  return freq;
}

uint32_t ESP32ADC::AlignUp(uint32_t value, uint32_t align)
{
  if (align == 0U)
  {
    return value;
  }
  return (value + align - 1U) / align * align;
}

bool ESP32ADC::IsValidChannel(adc_channel_t channel) const
{
  const int channel_count = SOC_ADC_CHANNEL_NUM(static_cast<int>(unit_));
  const int channel_num = static_cast<int>(channel);
  return (channel_count > 0) && (channel_num >= 0) && (channel_num < channel_count);
}

void ESP32ADC::ConfigureAnalogPad(adc_channel_t channel) const
{
  int io_num = -1;
  if ((adc_channel_to_io(unit_, channel, &io_num) == ESP_OK) && (io_num >= 0))
  {
    (void)gpio_config_as_analog(static_cast<gpio_num_t>(io_num));
  }
}

}  // namespace LibXR
