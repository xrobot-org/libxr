#pragma once

#include "main.h"
#include "watchdog.hpp"

#if defined(HAL_IWDG_MODULE_ENABLED)

namespace LibXR
{

/**
 * @brief STM32 IWDG 看门狗驱动 / STM32 independent watchdog driver
 *
 */
class STM32Watchdog : public Watchdog
{
 public:
  /**
   * @brief 构造 STM32 IWDG 看门狗驱动对象 / Construct an STM32 IWDG watchdog driver.
   * @param hiwdg HAL IWDG 句柄 / HAL IWDG handle.
   * @param timeout_ms 看门狗超时时间（ms） / Watchdog timeout in milliseconds.
   * @param feed_ms 自动喂狗周期（ms） / Automatic feed period in milliseconds.
   * @param clock LSI 时钟频率（Hz） / LSI clock frequency in Hz.
   */
  explicit STM32Watchdog(IWDG_HandleTypeDef* hiwdg, uint32_t timeout_ms = 1000,
                         uint32_t feed_ms = 250, uint32_t clock = LSI_VALUE);

  /**
   * @brief 配置看门狗参数 / Configure watchdog parameters.
   * @param config 目标超时与喂狗周期配置 / Target timeout and auto-feed configuration.
   * @note `Start()` 之前直接写入 `hiwdg_->Init` 与软件周期；`Start()` 之后仅在临界区记录
   *       挂起配置并递增代际号，延迟到 `Feed()` 上下文通过非阻塞两步状态机写入 `IWDG`
   * 硬件， 既防止休眠中的喂狗线程因提前缩窗复位，也避免在 `Feed()` 内忙等 `IWDG->SR`。
   *       Before `Start()`, updates `hiwdg_->Init` and software intervals directly. After
   *       `Start()`, stages the pending configuration and bumps `pending_gen_` under a
   *       brief critical section for non-blocking two-step commit inside `Feed()`,
   *       avoiding early reset of a sleeping feeder thread and blocking `SR` waits.
   * @return ErrorCode 操作结果 / Operation result.
   */
  ErrorCode SetConfig(const Configuration& config) override;

  /**
   * @brief 喂狗并推进非阻塞 IWDG 重配状态机 / Refresh watchdog and advance the
   *        non-blocking IWDG reconfiguration state machine.
   * @note `Start()` 之后须从单一喂狗上下文调用（禁止与 `Watchdog::ThreadFun()` 并发手动
   *       调用）。有挂起重配且 `IWDG->SR` 更新标志（`PVU`/`RVU`/`WVU`）清零时，先写
   *       `KR=0xAAAA` 喂满旧窗口，再写 `KR=0x5555` 与 `PR`/`RLR`，并按降分频过渡窗口与
   *       新周期收紧 `auto_feed_interval_ms` 返回；后续 `Feed()` 均执行
   * `KR=0xAAAA`，待相关 `IWDG->SR` 更新标志清零后即加载新 `RLR` 并正式提交 `timeout_ms_`
   * 与 `auto_feed_interval_ms`。 After `Start()`, invoke from a single feed context. When
   * a pending config sees clear `IWDG->SR` update flags (`PVU`/`RVU`/`WVU`), step 1
   * refreshes (`KR=0xAAAA`), writes `PR`/`RLR` under `KR=0x5555`, clamps
   * `auto_feed_interval_ms` for the prescaler transition window, and returns immediately.
   * Subsequent `Feed()` calls keep refreshing and complete the commit once those
   * `IWDG->SR` update flags clear.
   * @return ErrorCode 操作结果 / Operation result.
   */
  ErrorCode Feed() override;

  ErrorCode Start() override;

  ErrorCode Stop() override;

  IWDG_HandleTypeDef* hiwdg_;  ///< STM32 HAL IWDG handle
  uint32_t clock_;             ///< LSI clock in Hz

 private:
  struct PendingConfig
  {
    uint32_t timeout_ms = 0;
    uint32_t feed_ms = 0;
    uint16_t reload = 0;
    uint8_t prescaler = 0;
  };

  PendingConfig pending_{};
  PendingConfig syncing_cfg_{};
  uint32_t pending_gen_ = 0;
  uint32_t syncing_gen_ = 0;
  uint32_t applied_gen_ = 0;
  bool started_ = false;         ///< IWDG 已启动标志 / Whether IWDG has started
  bool init_confirmed_ = false;  ///< 初始配置已在硬件确认 / Initial HW config confirmed
  bool syncing_ =
      false;  ///< PR/RLR 正在等待硬件 SR 更新标志同步 / PR/RLR awaiting SR sync
};

}  // namespace LibXR

#endif
