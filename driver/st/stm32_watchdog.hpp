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
   * @param clock 用于换算重载值的 LSI 频率（Hz；默认 `LSI_VALUE` 为标称值，若需严格保证
   *              实际硬件毫秒下限须传入覆盖芯片温漂上限的 LSI 频率） /
   *              LSI clock frequency in Hz used for reload calculation (default
   *              `LSI_VALUE` is nominal; supply an upper-bound LSI frequency if
   *              guaranteeing a strict hardware millisecond lower bound).
   */
  explicit STM32Watchdog(IWDG_HandleTypeDef* hiwdg, uint32_t timeout_ms = 1000,
                         uint32_t feed_ms = 250, uint32_t clock = LSI_VALUE);

  /**
   * @brief 配置看门狗参数 / Configure watchdog parameters.
   * @param config 目标超时与喂狗周期配置 / Target timeout and auto-feed configuration.
   * @note `Start()` 前直接更新 `hiwdg_->Init`；`Start()` 后记录挂起配置并由 `Feed()`
   *       非阻塞应用。降分频且重载增大时先写 `RLR` 并经一次独立 `Feed()` 刷新后再降
   *       `PR`；过渡期将 `auto_feed_interval_ms` 收紧至 `<= min(old_feed_ms,
   *       new_feed_ms)`，外部喂狗调用方的实际最大间隔也须低于过渡期较短超时。/
   *       Before `Start()`, updates `hiwdg_->Init` directly; after `Start()`, stages the
   *       config for non-blocking `Feed()` application. When lowering `PR` with a larger
   *       `RLR`, writes `RLR` first and runs a standalone refresh before lowering `PR`,
   *       clamping `auto_feed_interval_ms` to `<= min(old_feed_ms, new_feed_ms)`;
   *       external feed callers must also keep actual max intervals below the shorter
   *       transitional timeout.
   * @return ErrorCode 操作结果 / Operation result.
   */
  ErrorCode SetConfig(const Configuration& config) override;

  /**
   * @brief 喂狗并推进非阻塞 IWDG 重配状态机 / Refresh watchdog and advance IWDG
   *        reconfiguration state machine.
   * @note `Start()` 后须从单一喂狗上下文调用；等待 `IWDG->SR` 更新标志
   *       （`PVU`/`RVU`/`WVU`/`EWU`）清零后按安全顺序写入并提交。扩大 `RLR` 后、降低
   *       `PR` 前的独立刷新阶段，两次 `Feed()` 间隔须覆盖 LSI 重载延迟。/
   *       After `Start()`, call from a single feed context; writes and commits once
   *       `IWDG->SR` update flags clear (`HAL_IWDG_Refresh()` does not poll reload
   *       completion, so intervals in the standalone refresh phase after growing `RLR`
   *       and before lowering `PR` must cover the LSI reload delay).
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

  enum class SyncStage : uint8_t
  {
    IDLE = 0U,
    WAIT_RLR,
    WRITE_PR,
    WAIT_COMMIT
  };

  PendingConfig pending_{};
  PendingConfig syncing_cfg_{};
  uint32_t pending_gen_ = 0;
  uint32_t syncing_gen_ = 0;
  uint32_t applied_gen_ = 0;
  bool started_ = false;  ///< IWDG 已启动标志 / Whether IWDG has started
  SyncStage sync_stage_ = SyncStage::IDLE;  ///< 非阻塞 PR/RLR 过渡阶段 / Non-blocking
                                            ///< PR/RLR transition stage
};

}  // namespace LibXR

#endif
