#pragma once

#include "watchdog.hpp"

#include DEF2STR(LIBXR_CH32_CONFIG_FILE)

namespace LibXR
{

/**
 * @brief CH32 IWDG 看门狗驱动 / CH32 independent watchdog driver
 *
 * IWDG 由 LSI 计时，启动后只有复位才能停下。构造时按超时时间配置并启动。
 * The IWDG counts on the LSI and, once started, stops only on a reset. The constructor
 * configures it for the timeout and starts it.
 */
class CH32Watchdog : public Watchdog
{
 public:
  /**
   * @brief 构造并启动看门狗 / Construct and start the watchdog
   * @param timeout_ms 溢出时间（毫秒） / Overflow time in milliseconds
   * @param feed_ms 自动喂狗周期（毫秒） / Auto feed interval in milliseconds
   * @param lsi_hz LSI 频率，CH32V2/V3 为约 40 kHz / LSI frequency, about 40 kHz on
   *        CH32V2/V3
   */
  explicit CH32Watchdog(uint32_t timeout_ms = 1000, uint32_t feed_ms = 250,
                        uint32_t lsi_hz = 40000);

  /**
   * @brief 配置看门狗参数 / Configure watchdog parameters.
   * @param config 目标超时与喂狗周期配置 / Target timeout and auto-feed configuration.
   * @note `Start()` 前直接写入硬件；`Start()` 后仅记录挂起配置并由 `Feed()`
   *       非阻塞分阶段应用，避免阻塞调用方或在自动喂狗线程睡眠期提前触发复位。 /
   *       Before `Start()`, writes hardware directly; after `Start()`, stages the config
   *       for non-blocking `Feed()` application so callers do not block and sleeping
   *       auto-feed threads are not reset prematurely.
   * @return ErrorCode 操作结果 / Operation result.
   */
  ErrorCode SetConfig(const Configuration& config) override;

  ErrorCode Feed() override;

  ErrorCode Start() override;

  ErrorCode Stop() override;

 private:
  struct PendingConfig
  {
    uint32_t timeout_ms = 0U;
    uint32_t feed_ms = 0U;
    uint16_t reload = 0U;
    uint8_t prescaler = 0U;
  };

  enum class SyncStage : uint8_t
  {
    IDLE = 0U,
    RLR_WRITTEN,
    WAIT_COMMIT
  };

  uint32_t lsi_hz_;           ///< LSI 频率 / LSI frequency (Hz)
  uint8_t active_pr_ = 0U;    ///< 当前生效分频编码 / Active prescaler code
  uint16_t active_rlr_ = 0U;  ///< 当前生效重载值 / Active reload value
  PendingConfig target_{};
  bool config_dirty_ = false;
  bool started_ = false;
  SyncStage sync_stage_ = SyncStage::IDLE;
};

}  // namespace LibXR
