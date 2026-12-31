#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "driver/gpio.h"
#include "esp_def.hpp"
#include "esp_intr_alloc.h"
#include "hal/i2c_hal.h"
#include "hal/i2c_types.h"
#include "i2c.hpp"
#include "soc/i2c_periph.h"
#include "soc/soc_caps.h"

namespace LibXR
{

/**
 * @class ESP32I2C
 * @brief ESP32 I2C 主机驱动实现 / ESP32 I2C master driver implementation.
 */
class ESP32I2C : public I2C
{
 public:
  static constexpr int PIN_NO_CHANGE =
      -1;  ///< 兼容保留常量（构造函数不接受此值）/ Compatibility-retained constant (not
           ///< accepted by constructor).

  /**
   * @brief 构造 ESP32I2C 主机驱动实例 / Construct an ESP32I2C master driver instance.
   * @param port_num I2C 端口号 / I2C port number.
   * @param scl_pin 有效 SCL 输出 GPIO 编号（不支持 `PIN_NO_CHANGE`） /
   *                Valid SCL output GPIO number (`PIN_NO_CHANGE` unsupported).
   * @param sda_pin 有效 SDA 输出 GPIO 编号（不支持 `PIN_NO_CHANGE`） /
   *                Valid SDA output GPIO number (`PIN_NO_CHANGE` unsupported).
   * @param clock_speed 通信时钟速率（Hz） / Bus clock frequency in Hz.
   * @param enable_internal_pullup 是否启用片上弱上拉 / Enable internal pull-ups.
   * @param timeout_ms 保留兼容构造参数（中断驱动路径使用硬件 I2C 总线超时） /
   *        Compatibility parameter (interrupt-driven path uses hardware bus timeout).
   */
  ESP32I2C(i2c_port_t port_num, int scl_pin, int sda_pin, uint32_t clock_speed = 400000U,
           bool enable_internal_pullup = true, uint32_t timeout_ms = 100U);

  ErrorCode Read(uint16_t slave_addr, RawData read_data, Callback callback,
                 bool in_isr = false) override;

  ErrorCode Write(uint16_t slave_addr, ConstRawData prefix, ConstRawData write_data,
                  Callback callback, bool in_isr = false) override;

  ErrorCode WriteRead(uint16_t slave_addr, ConstRawData write_data, RawData read_data,
                      Callback callback, bool in_isr = false) override;

  ErrorCode SetConfig(Configuration config) override;

  /**
   * @brief 获取绑定的 ESP-IDF I2C 端口号 / Get the bound ESP-IDF I2C port number.
   * @return I2C 端口号 / I2C port number.
   */
  i2c_port_t Port() const { return port_num_; }

 private:
  static constexpr size_t FIFO_LEN = SOC_I2C_FIFO_LEN;

  bool Acquire();
  void Release();

  ErrorCode InitHardware();
  ErrorCode ConfigurePins();
  ErrorCode ApplyConfig();
  ErrorCode ResolveClockSource(uint32_t& source_hz);
  ErrorCode EnsureInitialized(bool in_isr);
  ErrorCode StartAsyncTransaction(uint16_t slave_addr,
                                  const uint8_t* write_prefix_payload,
                                  size_t write_prefix_size, const uint8_t* write_payload,
                                  size_t write_size, uint8_t* read_payload,
                                  size_t read_size, Callback callback, bool in_isr);
  ErrorCode KickAsyncTransaction();
  void ResetAsyncState();
  void FinishAsync(bool in_isr, ErrorCode ec);
  static bool IsValid7BitAddr(uint16_t addr);
  ErrorCode InstallInterrupt();
  static void I2cIsrEntry(void* arg);
  void HandleInterrupt();

  i2c_port_t port_num_;
  int scl_pin_;
  int sda_pin_;
  bool enable_internal_pullup_;
  bool initialized_ = false;
  Configuration config_{};
  i2c_hal_context_t hal_ = {};
  uint32_t source_clock_hz_ = 0U;
  std::atomic<uint32_t> busy_{0U};
  intr_handle_t intr_handle_ = nullptr;
  bool intr_installed_ = false;

  bool async_running_ = false;
  Callback async_callback_{};
  uint16_t async_slave_addr_ = 0U;
  const uint8_t* async_write_prefix_payload_ = nullptr;
  size_t async_write_prefix_size_ = 0U;
  size_t async_write_prefix_offset_ = 0U;
  const uint8_t* async_write_payload_ = nullptr;
  size_t async_write_size_ = 0U;
  size_t async_write_offset_ = 0U;
  uint8_t* async_read_payload_ = nullptr;
  size_t async_read_size_ = 0U;
  size_t async_read_offset_ = 0U;
  size_t async_pending_read_chunk_ = 0U;
  bool async_write_phase_done_ = true;
  bool async_write_addr_sent_ = false;
  bool async_read_addr_sent_ = false;
};

}  // namespace LibXR
