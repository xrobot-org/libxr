#include "esp_i2c.hpp"

#include <algorithm>

#include "esp_clk_tree.h"
#include "esp_private/periph_ctrl.h"
#include "esp_rom_gpio.h"
#include "esp_rom_sys.h"
#include "hal/gpio_hal.h"
#include "libxr_def.hpp"
#if CONFIG_IDF_TARGET_ESP32 || CONFIG_IDF_TARGET_ESP32S2
#include "soc/dport_reg.h"
#endif

namespace LibXR
{
namespace
{

constexpr uint8_t ACK_VALUE = I2C_MASTER_ACK;
constexpr uint8_t NACK_VALUE = I2C_MASTER_NACK;
constexpr uint8_t CHECK_ACK = 1U;
constexpr uint8_t NO_CHECK_ACK = 0U;

inline void SetBusClockAtomic(i2c_port_t port, bool enable)
{
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-variable"
#endif
  PERIPH_RCC_ATOMIC() { i2c_ll_enable_bus_clock(port, enable); }
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif
}

inline void ResetBusRegisterAtomic(i2c_port_t port)
{
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-variable"
#endif
  PERIPH_RCC_ATOMIC()
  {
#if CONFIG_IDF_TARGET_ESP32
    // hal/esp32/include/hal/i2c_ll.h writes whole words to DPORT_PERIP_RST_EN_REG,
    // which clobbers held reset bits of unrelated peripherals. Toggle only this I2C bit.
    const uint32_t rst_mask = (port == I2C_NUM_0)
                                  ? DPORT_I2C_EXT0_RST
                                  : ((port == I2C_NUM_1) ? DPORT_I2C_EXT1_RST : 0U);
    if (rst_mask != 0U)
    {
      DPORT_SET_PERI_REG_MASK(DPORT_PERIP_RST_EN_REG, rst_mask);
      DPORT_CLEAR_PERI_REG_MASK(DPORT_PERIP_RST_EN_REG, rst_mask);
    }
#elif CONFIG_IDF_TARGET_ESP32S2
    const uint32_t rst_mask = (port == I2C_NUM_0)
                                  ? DPORT_I2C_EXT0_RST_M
                                  : ((port == I2C_NUM_1) ? DPORT_I2C_EXT1_RST_M : 0U);
    if (rst_mask != 0U)
    {
      SET_PERI_REG_MASK(DPORT_PERIP_RST_EN0_REG, rst_mask);
      CLEAR_PERI_REG_MASK(DPORT_PERIP_RST_EN0_REG, rst_mask);
    }
#else
    i2c_ll_reset_register(port);
#endif
  }
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif
}

void WriteCommand(i2c_dev_t* dev, int cmd_idx, uint8_t op_code, uint8_t ack_val,
                  uint8_t ack_exp, uint8_t ack_en, uint8_t byte_num)
{
  i2c_ll_hw_cmd_t cmd = {};
  cmd.op_code = op_code;
  cmd.ack_val = ack_val;
  cmd.ack_exp = ack_exp;
  cmd.ack_en = ack_en;
  cmd.byte_num = byte_num;
  i2c_ll_master_write_cmd_reg(dev, cmd, cmd_idx);
}

}  // namespace

ESP32I2C::ESP32I2C(i2c_port_t port_num, int scl_pin, int sda_pin, uint32_t clock_speed,
                   bool enable_internal_pullup, uint32_t timeout_ms)
    : port_num_(port_num),
      scl_pin_(scl_pin),
      sda_pin_(sda_pin),
      enable_internal_pullup_(enable_internal_pullup),
      config_{clock_speed}
{
  UNUSED(timeout_ms);
  ASSERT(port_num_ >= 0);
  ASSERT(port_num_ < SOC_I2C_NUM);
  ASSERT(GPIO_IS_VALID_OUTPUT_GPIO(static_cast<gpio_num_t>(scl_pin_)));
  ASSERT(GPIO_IS_VALID_OUTPUT_GPIO(static_cast<gpio_num_t>(sda_pin_)));
  ASSERT(config_.clock_speed > 0U);
  static_assert(FIFO_LEN > 2U);

  if (InitHardware() != ErrorCode::OK)
  {
    REQUIRE(false);
    return;
  }
}

bool ESP32I2C::Acquire() { return busy_.exchange(1U, std::memory_order_acq_rel) == 0U; }

void ESP32I2C::Release() { busy_.store(0U, std::memory_order_release); }

bool ESP32I2C::IsValid7BitAddr(uint16_t addr) { return addr <= 0x7FU; }

ErrorCode ESP32I2C::EnsureInitialized(bool in_isr)
{
  if (initialized_ && intr_installed_)
  {
    return ErrorCode::OK;
  }
  if (in_isr)
  {
    return ErrorCode::INIT_ERR;
  }
  return InitHardware();
}

ErrorCode ESP32I2C::ResolveClockSource(uint32_t& source_hz)
{
  source_hz = 0U;
  const esp_err_t err =
      esp_clk_tree_src_get_freq_hz(static_cast<soc_module_clk_t>(I2C_CLK_SRC_DEFAULT),
                                   ESP_CLK_TREE_SRC_FREQ_PRECISION_CACHED, &source_hz);
  if ((err != ESP_OK) || (source_hz == 0U))
  {
    return ErrorCode::INIT_ERR;
  }
  return ErrorCode::OK;
}

ErrorCode ESP32I2C::ApplyConfig()
{
  if ((hal_.dev == nullptr) || (config_.clock_speed == 0U))
  {
    return ErrorCode::ARG_ERR;
  }

  uint32_t source_clock_hz = source_clock_hz_;
  if (source_clock_hz == 0U && ResolveClockSource(source_clock_hz) != ErrorCode::OK)
  {
    return ErrorCode::INIT_ERR;
  }

  // ESP-IDF supports Standard/Fast mode. Reject values before entering the
  // LL timing calculation, whose preconditions are enforced with assertions.
  if (config_.clock_speed > 400000U || config_.clock_speed > source_clock_hz / 28U)
  {
    return ErrorCode::NOT_SUPPORT;
  }
#if CONFIG_IDF_TARGET_ESP32 || CONFIG_IDF_TARGET_ESP32S2
  // These targets have no module-clock divider and 10-bit START/STOP counters.
  if (source_clock_hz / config_.clock_speed / 2U > I2C_SCL_START_HOLD_TIME_V)
  {
    return ErrorCode::NOT_SUPPORT;
  }
#else
  // The LL implementation uses an 8-bit module-clock divider (encoded minus one).
  if (source_clock_hz / (config_.clock_speed * 1024U) + 1U > 256U)
  {
    return ErrorCode::NOT_SUPPORT;
  }
#endif

  source_clock_hz_ = source_clock_hz;
  PERIPH_RCC_ATOMIC()
  {
    (void)__DECLARE_RCC_ATOMIC_ENV;
    i2c_ll_set_source_clk(hal_.dev, I2C_CLK_SRC_DEFAULT);
  }
  // ESP32's timing calculation compensates for the currently selected filter.
  i2c_ll_master_set_filter(hal_.dev, 7U);
  _i2c_hal_set_bus_timing(&hal_, static_cast<int>(config_.clock_speed),
                          I2C_CLK_SRC_DEFAULT, static_cast<int>(source_clock_hz_));
  i2c_ll_update(hal_.dev);

  return ErrorCode::OK;
}

ErrorCode ESP32I2C::InitHardware()
{
  if (initialized_)
  {
    return ErrorCode::OK;
  }

  if ((port_num_ < 0) || (port_num_ >= SOC_I2C_NUM) ||
      (static_cast<size_t>(port_num_) >= SOC_I2C_NUM))
  {
    return ErrorCode::OUT_OF_RANGE;
  }

  if (!GPIO_IS_VALID_OUTPUT_GPIO(static_cast<gpio_num_t>(scl_pin_)) ||
      !GPIO_IS_VALID_OUTPUT_GPIO(static_cast<gpio_num_t>(sda_pin_)))
  {
    return ErrorCode::ARG_ERR;
  }

  SetBusClockAtomic(port_num_, true);
  ResetBusRegisterAtomic(port_num_);

  _i2c_hal_init(&hal_, static_cast<int>(port_num_));
  if (hal_.dev == nullptr)
  {
    return ErrorCode::INIT_ERR;
  }

  i2c_hal_master_init(&hal_);
  i2c_ll_disable_intr_mask(hal_.dev, I2C_LL_MASTER_EVENT_INTR);
  i2c_ll_clear_intr_mask(hal_.dev, I2C_LL_MASTER_EVENT_INTR);

  ErrorCode err = ConfigurePins();
  if (err != ErrorCode::OK)
  {
    return err;
  }

  err = InstallInterrupt();
  if (err != ErrorCode::OK)
  {
    return err;
  }

  err = ApplyConfig();
  if (err != ErrorCode::OK)
  {
    return err;
  }

  initialized_ = true;
  return ErrorCode::OK;
}

ErrorCode ESP32I2C::ConfigurePins()
{
  if (hal_.dev == nullptr)
  {
    return ErrorCode::STATE_ERR;
  }

  const auto& sig = i2c_periph_signal[port_num_];
  const gpio_num_t sda_gpio = static_cast<gpio_num_t>(sda_pin_);
  const gpio_num_t scl_gpio = static_cast<gpio_num_t>(scl_pin_);

  gpio_set_level(sda_gpio, 1);
  esp_rom_gpio_pad_select_gpio(static_cast<uint32_t>(sda_pin_));
  gpio_set_direction(sda_gpio, GPIO_MODE_INPUT_OUTPUT_OD);
  gpio_set_pull_mode(sda_gpio,
                     enable_internal_pullup_ ? GPIO_PULLUP_ONLY : GPIO_FLOATING);
  esp_rom_gpio_connect_out_signal(sda_pin_, sig.sda_out_sig, false, false);
  esp_rom_gpio_connect_in_signal(sda_pin_, sig.sda_in_sig, false);

  gpio_set_level(scl_gpio, 1);
  esp_rom_gpio_pad_select_gpio(static_cast<uint32_t>(scl_pin_));
  gpio_set_direction(scl_gpio, GPIO_MODE_INPUT_OUTPUT_OD);
  gpio_set_pull_mode(scl_gpio,
                     enable_internal_pullup_ ? GPIO_PULLUP_ONLY : GPIO_FLOATING);
  esp_rom_gpio_connect_out_signal(scl_pin_, sig.scl_out_sig, false, false);
  esp_rom_gpio_connect_in_signal(scl_pin_, sig.scl_in_sig, false);

  return ErrorCode::OK;
}

ErrorCode ESP32I2C::StartAsyncTransaction(uint16_t slave_addr,
                                          const uint8_t* write_prefix_payload,
                                          size_t write_prefix_size,
                                          const uint8_t* write_payload, size_t write_size,
                                          uint8_t* read_payload, size_t read_size,
                                          Callback callback, bool in_isr)
{
  if (!initialized_ || !intr_installed_ || (hal_.dev == nullptr))
  {
    return ErrorCode::INIT_ERR;
  }
  if (!IsValid7BitAddr(slave_addr))
  {
    return ErrorCode::ARG_ERR;
  }
  if ((write_prefix_size > 0U) && (write_prefix_payload == nullptr))
  {
    return ErrorCode::ARG_ERR;
  }
  if ((write_size > 0U) && (write_payload == nullptr))
  {
    return ErrorCode::ARG_ERR;
  }
  if ((read_size > 0U) && (read_payload == nullptr))
  {
    return ErrorCode::ARG_ERR;
  }
  if ((write_prefix_size == 0U) && (write_size == 0U) && (read_size == 0U))
  {
    callback.Run(in_isr, ErrorCode::OK);
    return ErrorCode::OK;
  }

  if (!Acquire())
  {
    return ErrorCode::BUSY;
  }

  if (i2c_ll_is_bus_busy(hal_.dev) || async_running_)
  {
    Release();
    return ErrorCode::BUSY;
  }

  i2c_ll_disable_intr_mask(hal_.dev, I2C_LL_MASTER_EVENT_INTR);
  i2c_ll_clear_intr_mask(hal_.dev, I2C_LL_INTR_MASK);
  i2c_ll_txfifo_rst(hal_.dev);
  i2c_ll_rxfifo_rst(hal_.dev);

  async_callback_ = callback;
  async_running_ = true;
  async_slave_addr_ = slave_addr;
  async_write_prefix_payload_ = write_prefix_payload;
  async_write_prefix_size_ = write_prefix_size;
  async_write_prefix_offset_ = 0U;
  async_write_payload_ = write_payload;
  async_write_size_ = write_size;
  async_write_offset_ = 0U;
  async_read_payload_ = read_payload;
  async_read_size_ = read_size;
  async_read_offset_ = 0U;
  async_pending_read_chunk_ = 0U;
  async_write_phase_done_ = !((write_prefix_size > 0U) || (write_size > 0U));
  async_write_addr_sent_ = false;
  async_read_addr_sent_ = false;

  const ErrorCode kick = KickAsyncTransaction();
  if (kick == ErrorCode::PENDING)
  {
    return ErrorCode::OK;
  }
  if (kick == ErrorCode::OK)
  {
    FinishAsync(in_isr, ErrorCode::OK);
    return ErrorCode::OK;
  }

  i2c_ll_disable_intr_mask(hal_.dev, I2C_LL_MASTER_EVENT_INTR);
  i2c_ll_clear_intr_mask(hal_.dev, I2C_LL_INTR_MASK);
  ResetAsyncState();
  Release();
  return kick;
}

ErrorCode ESP32I2C::KickAsyncTransaction()
{
  if (!async_running_ || (hal_.dev == nullptr))
  {
    return ErrorCode::STATE_ERR;
  }

  const uint8_t write_addr =
      static_cast<uint8_t>((async_slave_addr_ << 1U) | I2C_MASTER_WRITE);
  const uint8_t read_addr =
      static_cast<uint8_t>((async_slave_addr_ << 1U) | I2C_MASTER_READ);
  const size_t fifo_len = FIFO_LEN;
  const size_t write_chunk_cap = (fifo_len > 1U) ? (fifo_len - 1U) : 0U;
  static_assert(write_chunk_cap > 0U);

  while (true)
  {
    if (async_pending_read_chunk_ > 0U)
    {
      i2c_ll_read_rxfifo(hal_.dev, async_read_payload_ + async_read_offset_,
                         static_cast<uint8_t>(async_pending_read_chunk_));
      async_read_offset_ += async_pending_read_chunk_;
      async_pending_read_chunk_ = 0U;
    }

    int cmd_idx = 0;

    if (!async_write_phase_done_)
    {
      if (!async_write_addr_sent_)
      {
        WriteCommand(hal_.dev, cmd_idx++, I2C_LL_CMD_RESTART, ACK_VALUE, ACK_VALUE,
                     NO_CHECK_ACK, 0U);
        i2c_ll_write_txfifo(hal_.dev, &write_addr, 1U);
        WriteCommand(hal_.dev, cmd_idx++, I2C_LL_CMD_WRITE, ACK_VALUE, ACK_VALUE,
                     CHECK_ACK, 1U);
        async_write_addr_sent_ = true;
      }

      if (async_write_prefix_offset_ < async_write_prefix_size_)
      {
        const size_t chunk = std::min(
            async_write_prefix_size_ - async_write_prefix_offset_, write_chunk_cap);
        i2c_ll_write_txfifo(hal_.dev,
                            async_write_prefix_payload_ + async_write_prefix_offset_,
                            static_cast<uint8_t>(chunk));
        async_write_prefix_offset_ += chunk;

        WriteCommand(hal_.dev, cmd_idx++, I2C_LL_CMD_WRITE, ACK_VALUE, ACK_VALUE,
                     CHECK_ACK, static_cast<uint8_t>(chunk));
        WriteCommand(hal_.dev, cmd_idx++, I2C_LL_CMD_END, ACK_VALUE, ACK_VALUE,
                     NO_CHECK_ACK, 0U);
      }
      else if (async_write_offset_ < async_write_size_)
      {
        const size_t chunk =
            std::min(async_write_size_ - async_write_offset_, write_chunk_cap);
        i2c_ll_write_txfifo(hal_.dev, async_write_payload_ + async_write_offset_,
                            static_cast<uint8_t>(chunk));
        async_write_offset_ += chunk;

        WriteCommand(hal_.dev, cmd_idx++, I2C_LL_CMD_WRITE, ACK_VALUE, ACK_VALUE,
                     CHECK_ACK, static_cast<uint8_t>(chunk));
        WriteCommand(hal_.dev, cmd_idx++, I2C_LL_CMD_END, ACK_VALUE, ACK_VALUE,
                     NO_CHECK_ACK, 0U);
      }
      else if (async_read_size_ == 0U)
      {
        WriteCommand(hal_.dev, cmd_idx++, I2C_LL_CMD_STOP, ACK_VALUE, ACK_VALUE,
                     NO_CHECK_ACK, 0U);
#if SOC_I2C_STOP_INDEPENDENT
        WriteCommand(hal_.dev, cmd_idx++, I2C_LL_CMD_END, ACK_VALUE, ACK_VALUE,
                     NO_CHECK_ACK, 0U);
#endif
        async_write_phase_done_ = true;
      }
      else
      {
        async_write_phase_done_ = true;
      }

      if (cmd_idx > 0)
      {
        i2c_ll_clear_intr_mask(hal_.dev, I2C_LL_INTR_MASK);
        i2c_ll_enable_intr_mask(hal_.dev, I2C_LL_MASTER_EVENT_INTR);
        i2c_hal_master_trans_start(&hal_);
        return ErrorCode::PENDING;
      }

      continue;
    }

    if (async_read_size_ > 0U)
    {
      if (!async_read_addr_sent_)
      {
        WriteCommand(hal_.dev, cmd_idx++, I2C_LL_CMD_RESTART, ACK_VALUE, ACK_VALUE,
                     NO_CHECK_ACK, 0U);
        i2c_ll_write_txfifo(hal_.dev, &read_addr, 1U);
        WriteCommand(hal_.dev, cmd_idx++, I2C_LL_CMD_WRITE, ACK_VALUE, ACK_VALUE,
                     CHECK_ACK, 1U);
        async_read_addr_sent_ = true;
      }

      if (async_read_offset_ < async_read_size_)
      {
        const size_t chunk = std::min(async_read_size_ - async_read_offset_, fifo_len);
        const bool is_last = (async_read_offset_ + chunk) >= async_read_size_;

        if (!is_last)
        {
          WriteCommand(hal_.dev, cmd_idx++, I2C_LL_CMD_READ, ACK_VALUE, ACK_VALUE,
                       NO_CHECK_ACK, static_cast<uint8_t>(chunk));
          WriteCommand(hal_.dev, cmd_idx++, I2C_LL_CMD_END, ACK_VALUE, ACK_VALUE,
                       NO_CHECK_ACK, 0U);
        }
        else if (chunk == 1U)
        {
          WriteCommand(hal_.dev, cmd_idx++, I2C_LL_CMD_READ, NACK_VALUE, ACK_VALUE,
                       NO_CHECK_ACK, 1U);
        }
        else
        {
          WriteCommand(hal_.dev, cmd_idx++, I2C_LL_CMD_READ, ACK_VALUE, ACK_VALUE,
                       NO_CHECK_ACK, static_cast<uint8_t>(chunk - 1U));
          WriteCommand(hal_.dev, cmd_idx++, I2C_LL_CMD_READ, NACK_VALUE, ACK_VALUE,
                       NO_CHECK_ACK, 1U);
        }

        if (is_last)
        {
          WriteCommand(hal_.dev, cmd_idx++, I2C_LL_CMD_STOP, ACK_VALUE, ACK_VALUE,
                       NO_CHECK_ACK, 0U);
#if SOC_I2C_STOP_INDEPENDENT
          WriteCommand(hal_.dev, cmd_idx++, I2C_LL_CMD_END, ACK_VALUE, ACK_VALUE,
                       NO_CHECK_ACK, 0U);
#endif
        }

        async_pending_read_chunk_ = chunk;
      }

      if (cmd_idx > 0)
      {
        i2c_ll_clear_intr_mask(hal_.dev, I2C_LL_INTR_MASK);
        i2c_ll_enable_intr_mask(hal_.dev, I2C_LL_MASTER_EVENT_INTR);
        i2c_hal_master_trans_start(&hal_);
        return ErrorCode::PENDING;
      }
    }

    return ErrorCode::OK;
  }
}

void ESP32I2C::ResetAsyncState()
{
  async_callback_ = {};
  async_running_ = false;
  async_write_prefix_payload_ = nullptr;
  async_write_prefix_size_ = 0U;
  async_write_prefix_offset_ = 0U;
  async_write_payload_ = nullptr;
  async_write_size_ = 0U;
  async_write_offset_ = 0U;
  async_read_payload_ = nullptr;
  async_read_size_ = 0U;
  async_read_offset_ = 0U;
  async_pending_read_chunk_ = 0U;
  async_write_phase_done_ = true;
  async_write_addr_sent_ = false;
  async_read_addr_sent_ = false;
}

void ESP32I2C::FinishAsync(bool in_isr, ErrorCode ec)
{
  if (!async_running_)
  {
    return;
  }

  if (hal_.dev != nullptr)
  {
    i2c_ll_disable_intr_mask(hal_.dev, I2C_LL_MASTER_EVENT_INTR);
    i2c_ll_clear_intr_mask(hal_.dev, I2C_LL_INTR_MASK);
  }

  auto callback = async_callback_;
  ResetAsyncState();
  Release();

  callback.Run(in_isr, ec);
}

ErrorCode ESP32I2C::InstallInterrupt()
{
  if (intr_installed_)
  {
    return ErrorCode::OK;
  }

  const int irq = i2c_periph_signal[port_num_].irq;
  if (irq <= 0)
  {
    return ErrorCode::NOT_SUPPORT;
  }

  if (esp_intr_alloc(irq, 0, I2cIsrEntry, this, &intr_handle_) != ESP_OK)
  {
    intr_handle_ = nullptr;
    return ErrorCode::INIT_ERR;
  }

  intr_installed_ = true;
  return ErrorCode::OK;
}

void ESP32I2C::I2cIsrEntry(void* arg)
{
  auto* self = static_cast<ESP32I2C*>(arg);
  if (self != nullptr)
  {
    self->HandleInterrupt();
  }
}

void ESP32I2C::HandleInterrupt()
{
  if (hal_.dev == nullptr)
  {
    return;
  }

  const uint32_t intr = hal_.dev->int_raw.val;
  if ((intr & I2C_LL_MASTER_EVENT_INTR) == 0U)
  {
    return;
  }

  if (!async_running_)
  {
    i2c_ll_disable_intr_mask(hal_.dev, I2C_LL_MASTER_EVENT_INTR);
    i2c_ll_clear_intr_mask(hal_.dev, I2C_LL_INTR_MASK);
    return;
  }

  i2c_ll_disable_intr_mask(hal_.dev, I2C_LL_MASTER_EVENT_INTR);
  i2c_ll_clear_intr_mask(hal_.dev, I2C_LL_INTR_MASK);

  auto handle_bus_error = [&](ErrorCode ec)
  {
    i2c_hal_master_fsm_rst(&hal_);
    i2c_ll_update(hal_.dev);
#if CONFIG_IDF_TARGET_ESP32
    // Classic ESP32 lacks FSM_RST: first reset releases open-drain drivers; wait
    // bounded pull-up rise time so un-reset does not sample SDA=0 and latch bus_busy.
    ResetBusRegisterAtomic(port_num_);
    gpio_hal_context_t gpio_hal = {.dev = GPIO_HAL_GET_HW(0)};
    const gpio_num_t scl_gpio = static_cast<gpio_num_t>(scl_pin_);
    const gpio_num_t sda_gpio = static_cast<gpio_num_t>(sda_pin_);
    for (uint32_t k = 0U; k < 20U; ++k)
    {
      if ((gpio_hal_get_level(&gpio_hal, scl_gpio) != 0) &&
          (gpio_hal_get_level(&gpio_hal, sda_gpio) != 0))
      {
        break;
      }
      esp_rom_delay_us(1U);
    }
    ResetBusRegisterAtomic(port_num_);
    _i2c_hal_init(&hal_, static_cast<int>(port_num_));
    i2c_hal_master_init(&hal_);
    i2c_ll_enable_fifo_mode(hal_.dev, true);
    i2c_ll_disable_intr_mask(hal_.dev, I2C_LL_INTR_MASK);
    i2c_ll_clear_intr_mask(hal_.dev, I2C_LL_INTR_MASK);
    (void)ApplyConfig();
#endif
    FinishAsync(true, ec);
  };

  if ((intr & I2C_LL_INTR_NACK) != 0U)
  {
    handle_bus_error(ErrorCode::NO_RESPONSE);
    return;
  }
  if ((intr & I2C_LL_INTR_TIMEOUT) != 0U)
  {
    handle_bus_error(ErrorCode::TIMEOUT);
    return;
  }
  if ((intr & I2C_LL_INTR_ARBITRATION) != 0U)
  {
    handle_bus_error(ErrorCode::FAILED);
    return;
  }

  if ((intr & (I2C_LL_INTR_MST_COMPLETE | I2C_LL_INTR_END_DETECT)) == 0U)
  {
    return;
  }

  const ErrorCode kick = KickAsyncTransaction();
  if (kick == ErrorCode::PENDING)
  {
    return;
  }

  FinishAsync(true, kick);
}

ErrorCode ESP32I2C::SetConfig(Configuration config)
{
  if (config.clock_speed == 0U)
  {
    return ErrorCode::ARG_ERR;
  }

  if (!initialized_)
  {
    const ErrorCode init_err = InitHardware();
    if (init_err != ErrorCode::OK)
    {
      return init_err;
    }
  }

  if (!Acquire())
  {
    return ErrorCode::BUSY;
  }

  if (i2c_ll_is_bus_busy(hal_.dev))
  {
    Release();
    return ErrorCode::BUSY;
  }

  const Configuration previous_config = config_;
  config_ = config;
  const ErrorCode ans = ApplyConfig();
  if (ans != ErrorCode::OK)
  {
    config_ = previous_config;
  }
  Release();
  return ans;
}

ErrorCode ESP32I2C::Read(uint16_t slave_addr, RawData read_data, Callback callback,
                         bool in_isr)
{
  const ErrorCode init_ec = EnsureInitialized(in_isr);
  if (init_ec != ErrorCode::OK)
  {
    return init_ec;
  }
  if (!IsValid7BitAddr(slave_addr))
  {
    return ErrorCode::ARG_ERR;
  }
  if ((read_data.size_ > 0U) && (read_data.addr_ == nullptr))
  {
    return ErrorCode::ARG_ERR;
  }
  return StartAsyncTransaction(slave_addr, nullptr, 0U, nullptr, 0U,
                               static_cast<uint8_t*>(read_data.addr_), read_data.size_,
                               callback, in_isr);
}

ErrorCode ESP32I2C::Write(uint16_t slave_addr, ConstRawData prefix,
                          ConstRawData write_data, Callback callback, bool in_isr)
{
  const ErrorCode init_ec = EnsureInitialized(in_isr);
  if (init_ec != ErrorCode::OK)
  {
    return init_ec;
  }
  if (!IsValid7BitAddr(slave_addr))
  {
    return ErrorCode::ARG_ERR;
  }
  if (((prefix.size_ > 0U) && (prefix.addr_ == nullptr)) ||
      ((write_data.size_ > 0U) && (write_data.addr_ == nullptr)))
  {
    return ErrorCode::ARG_ERR;
  }
  return StartAsyncTransaction(slave_addr, static_cast<const uint8_t*>(prefix.addr_),
                               prefix.size_,
                               static_cast<const uint8_t*>(write_data.addr_),
                               write_data.size_, nullptr, 0U, callback, in_isr);
}

ErrorCode ESP32I2C::WriteRead(uint16_t slave_addr, ConstRawData write_data,
                              RawData read_data, Callback callback, bool in_isr)
{
  const ErrorCode init_ec = EnsureInitialized(in_isr);
  if (init_ec != ErrorCode::OK)
  {
    return init_ec;
  }
  if (!IsValid7BitAddr(slave_addr))
  {
    return ErrorCode::ARG_ERR;
  }
  if (((write_data.size_ > 0U) && (write_data.addr_ == nullptr)) ||
      ((read_data.size_ > 0U) && (read_data.addr_ == nullptr)))
  {
    return ErrorCode::ARG_ERR;
  }
  if (write_data.size_ == 0U)
  {
    return Read(slave_addr, read_data, callback, in_isr);
  }
  if (read_data.size_ == 0U)
  {
    return Write(slave_addr, {}, write_data, callback, in_isr);
  }
  return StartAsyncTransaction(slave_addr, static_cast<const uint8_t*>(write_data.addr_),
                               write_data.size_, nullptr, 0U,
                               static_cast<uint8_t*>(read_data.addr_), read_data.size_,
                               callback, in_isr);
}

}  // namespace LibXR
