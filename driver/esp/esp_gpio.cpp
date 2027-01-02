#include "esp_gpio.hpp"

#include <array>
#include <atomic>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "soc/soc_caps.h"
#if (SOC_RTCIO_PIN_COUNT > 0) && !defined(SOC_GPIO_SUPPORT_RTC_INDEPENDENT)
#include "hal/rtc_io_hal.h"
#include "soc/rtc_io_periph.h"

extern "C" portMUX_TYPE rtc_spinlock;
#endif

namespace LibXR
{
namespace
{

consteval std::array<portMUX_TYPE, GPIO_NUM_MAX> MakePinLocks()
{
  std::array<portMUX_TYPE, GPIO_NUM_MAX> locks{};
  for (auto& lock : locks)
  {
    lock = portMUX_INITIALIZER_UNLOCKED;
  }
  return locks;
}

constinit std::array<portMUX_TYPE, GPIO_NUM_MAX> pin_locks = MakePinLocks();

// 32-bit per-pin configured trigger state (`gpio_int_type_t`), updated under
// `pin_locks[pin]` and read lock-free in `InterruptDispatcher`.
constinit std::array<std::atomic<uint32_t>, GPIO_NUM_MAX> pin_intr_types{};

// Per-pin ISR handler registration state, accessed exclusively under `pin_locks[pin]`.
constinit std::array<uint32_t, GPIO_NUM_MAX> pin_handler_added{};

constinit portMUX_TYPE service_init_mux = portMUX_INITIALIZER_UNLOCKED;
constinit SemaphoreHandle_t service_init_sem = nullptr;
StaticSemaphore_t service_init_sem_buf;
constinit std::atomic<uint32_t> isr_service_ready{0U};

constexpr bool IsEdgeIntrType(gpio_int_type_t type)
{
  return (type == GPIO_INTR_POSEDGE) || (type == GPIO_INTR_NEGEDGE) ||
         (type == GPIO_INTR_ANYEDGE);
}

bool EnsureIsrServiceInstalled()
{
  if (isr_service_ready.load(std::memory_order_acquire) != 0U)
  {
    return true;
  }
  if (xPortInIsrContext())
  {
    return false;
  }

  SemaphoreHandle_t sem = nullptr;
  portENTER_CRITICAL(&service_init_mux);
  if (service_init_sem == nullptr)
  {
    service_init_sem = xSemaphoreCreateMutexStatic(&service_init_sem_buf);
  }
  sem = service_init_sem;
  portEXIT_CRITICAL(&service_init_mux);
  if (sem == nullptr)
  {
    return false;
  }

  if (xSemaphoreTake(sem, portMAX_DELAY) != pdTRUE)
  {
    return false;
  }
  bool ok = (isr_service_ready.load(std::memory_order_relaxed) != 0U);
  if (!ok)
  {
    ok = (gpio_install_isr_service(0) == ESP_OK);
    if (ok)
    {
      isr_service_ready.store(1U, std::memory_order_release);
    }
  }
  (void)xSemaphoreGive(sem);
  return ok;
}

}  // namespace

void ESP32GPIO::ApplyPull(gpio_hal_context_t* hal, gpio_num_t gpio_num, Pull pull)
{
#if (SOC_RTCIO_PIN_COUNT > 0) && !defined(SOC_GPIO_SUPPORT_RTC_INDEPENDENT)
  const int rtc_idx =
      (gpio_num >= 0 && gpio_num < SOC_GPIO_PIN_COUNT) ? rtc_io_num_map[gpio_num] : -1;
  if (rtc_idx >= 0)
  {
    portENTER_CRITICAL_SAFE(&rtc_spinlock);
    rtcio_hal_function_select(rtc_idx, RTCIO_LL_FUNC_DIGITAL);
    rtcio_hal_pullup_disable(rtc_idx);
    rtcio_hal_pulldown_disable(rtc_idx);
    if (pull == Pull::UP)
    {
      rtcio_hal_pullup_enable(rtc_idx);
    }
    else if (pull == Pull::DOWN)
    {
      rtcio_hal_pulldown_enable(rtc_idx);
    }
    portEXIT_CRITICAL_SAFE(&rtc_spinlock);
    return;
  }
#endif

  gpio_hal_pullup_dis(hal, gpio_num);
  gpio_hal_pulldown_dis(hal, gpio_num);
  if (pull == Pull::UP)
  {
    gpio_hal_pullup_en(hal, gpio_num);
  }
  else if (pull == Pull::DOWN)
  {
    gpio_hal_pulldown_en(hal, gpio_num);
  }
}

ErrorCode ESP32GPIO::EnableInterrupt()
{
  if (!GPIO_IS_VALID_GPIO(gpio_num_))
  {
    return ErrorCode::ARG_ERR;
  }
  if (xPortInIsrContext())
  {
    return ErrorCode::FAILED;
  }
  if (!EnsureIsrServiceInstalled())
  {
    return ErrorCode::INIT_ERR;
  }

  gpio_hal_context_t hal = {.dev = LibXREspGpioHw()};
  ErrorCode result = ErrorCode::OK;

  portENTER_CRITICAL_SAFE(&pin_locks[gpio_num_]);
  if (pin_handler_added[gpio_num_] == 0U)
  {
    const auto saved_type = static_cast<gpio_int_type_t>(
        pin_intr_types[gpio_num_].load(std::memory_order_relaxed));
    const bool is_edge = IsEdgeIntrType(saved_type);

    // Keep hardware trigger disarmed while seeding `gpio_context.isr_core_id` and
    // `isr_clr_on_entry_mask`, then arm `int_ena` once via `gpio_isr_handler_add`.
    gpio_hal_intr_disable(&hal, gpio_num_);
    gpio_hal_set_intr_type(&hal, gpio_num_, GPIO_INTR_DISABLE);
    const esp_err_t core_err = gpio_intr_enable(gpio_num_);
    gpio_hal_intr_disable(&hal, gpio_num_);

    const esp_err_t type_err =
        (core_err == ESP_OK)
            ? gpio_set_intr_type(gpio_num_, is_edge ? saved_type : GPIO_INTR_POSEDGE)
            : core_err;
    if (!is_edge)
    {
      gpio_hal_set_intr_type(&hal, gpio_num_, GPIO_INTR_DISABLE);
      gpio_hal_clear_intr_status_bit(&hal, gpio_num_);
    }

    if (type_err != ESP_OK)
    {
      result = ErrorCode::INIT_ERR;
    }
    else if (gpio_isr_handler_add(
                 gpio_num_, ESP32GPIO::InterruptDispatcher,
                 reinterpret_cast<void*>(static_cast<uintptr_t>(gpio_num_))) != ESP_OK)
    {
      result = ErrorCode::INIT_ERR;
    }
    else
    {
      pin_handler_added[gpio_num_] = 1U;
    }
  }
  else if (gpio_intr_enable(gpio_num_) != ESP_OK)
  {
    result = ErrorCode::FAILED;
  }
  portEXIT_CRITICAL_SAFE(&pin_locks[gpio_num_]);

  return result;
}

ErrorCode ESP32GPIO::DisableInterrupt()
{
  if (!GPIO_IS_VALID_GPIO(gpio_num_))
  {
    return ErrorCode::ARG_ERR;
  }

  gpio_hal_context_t hal = {.dev = LibXREspGpioHw()};
  portENTER_CRITICAL_SAFE(&pin_locks[gpio_num_]);
  if (pin_handler_added[gpio_num_] != 0U)
  {
    gpio_hal_intr_disable(&hal, gpio_num_);
  }
  portEXIT_CRITICAL_SAFE(&pin_locks[gpio_num_]);
  return ErrorCode::OK;
}

ErrorCode ESP32GPIO::SetConfig(Configuration config)
{
  if (!GPIO_IS_VALID_GPIO(gpio_num_))
  {
    return ErrorCode::ARG_ERR;
  }

  const bool needs_output_pad = (config.pull != Pull::NONE) ||
                                (config.direction == Direction::OUTPUT_PUSH_PULL) ||
                                (config.direction == Direction::OUTPUT_OPEN_DRAIN);
  if (needs_output_pad && !GPIO_IS_VALID_OUTPUT_GPIO(gpio_num_))
  {
    return ErrorCode::NOT_SUPPORT;
  }

  gpio_int_type_t intr_type = GPIO_INTR_DISABLE;
  switch (config.direction)
  {
    case Direction::FALL_INTERRUPT:
      intr_type = GPIO_INTR_NEGEDGE;
      break;
    case Direction::RISING_INTERRUPT:
      intr_type = GPIO_INTR_POSEDGE;
      break;
    case Direction::FALL_RISING_INTERRUPT:
      intr_type = GPIO_INTR_ANYEDGE;
      break;
    default:
      break;
  }

  gpio_hal_context_t hal = {.dev = LibXREspGpioHw()};
  portENTER_CRITICAL_SAFE(&pin_locks[gpio_num_]);

  // Disarm pin trigger first under per-pin serialization so concurrent task/ISR
  // calls cannot interleave fields or latch spurious edges on intermediate states.
  gpio_hal_set_intr_type(&hal, gpio_num_, GPIO_INTR_DISABLE);
  if (intr_type == GPIO_INTR_DISABLE)
  {
    pin_intr_types[gpio_num_].store(static_cast<uint32_t>(GPIO_INTR_DISABLE),
                                    std::memory_order_release);
  }

  // Align with ST/CH reconfigure semantics: no full reset, only re-apply mode fields.
  gpio_hal_set_output_enable_ctrl(&hal, gpio_num_, false, false);
  gpio_hal_func_sel(&hal, gpio_num_, PIN_FUNC_GPIO);
  ApplyPull(&hal, gpio_num_, config.pull);
  gpio_hal_od_disable(&hal, gpio_num_);

  switch (config.direction)
  {
    case Direction::INPUT:
    case Direction::FALL_INTERRUPT:
    case Direction::RISING_INTERRUPT:
    case Direction::FALL_RISING_INTERRUPT:
      gpio_hal_input_enable(&hal, gpio_num_);
      gpio_hal_output_disable(&hal, gpio_num_);
      break;
    case Direction::OUTPUT_PUSH_PULL:
      gpio_hal_input_disable(&hal, gpio_num_);
      gpio_hal_matrix_out_default(&hal, gpio_num_);
      gpio_hal_output_enable(&hal, gpio_num_);
      break;
    case Direction::OUTPUT_OPEN_DRAIN:
      gpio_hal_input_enable(&hal, gpio_num_);
      gpio_hal_matrix_out_default(&hal, gpio_num_);
      gpio_hal_output_enable(&hal, gpio_num_);
      gpio_hal_od_enable(&hal, gpio_num_);
      break;
  }

  gpio_hal_clear_intr_status_bit(&hal, gpio_num_);
  if (intr_type != GPIO_INTR_DISABLE)
  {
    pin_intr_types[gpio_num_].store(static_cast<uint32_t>(intr_type),
                                    std::memory_order_release);
    gpio_hal_set_intr_type(&hal, gpio_num_, intr_type);
  }

  portEXIT_CRITICAL_SAFE(&pin_locks[gpio_num_]);
  return ErrorCode::OK;
}

void IRAM_ATTR ESP32GPIO::InterruptDispatcher(void* arg)
{
  auto gpio_num = static_cast<gpio_num_t>(reinterpret_cast<uintptr_t>(arg));
  const bool valid = (gpio_num >= 0) && (gpio_num < GPIO_NUM_MAX);
  DEV_ASSERT_FROM_CALLBACK(valid, true);
  if (!valid)
  {
    return;
  }

  if (pin_intr_types[gpio_num].load(std::memory_order_acquire) ==
      static_cast<uint32_t>(GPIO_INTR_DISABLE))
  {
    return;
  }

  auto gpio = map_[gpio_num];
  if (gpio)
  {
    gpio->callback_.Run(true);
  }
}

}  // namespace LibXR
