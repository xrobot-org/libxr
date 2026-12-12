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
   * @note `Start()` 之前直接写入 `hiwdg_->Init` 与软件周期；`Start()` 之后仅在临界区记录
   *       挂起配置并递增代际号，由 `Feed()` 非阻塞写入硬件。降分频且重载值增大时先写
   *       `RLR` 并经一次独立刷新 `Feed()` 后再降 `PR`，使按 `clock_` 换算的目标超时
   *       下限为 `min(old_timeout_ms, new_timeout_ms)`（`HAL_IWDG_Refresh()` 仅写
   *       `KR=0xAAAA` 且硬件无重载完成状态位，降 `PR` 前连续两次 `Feed()` 间隔仍须覆盖
   *       硬件 LSI 重载延迟，严格毫秒下限亦取决于 `clock_` 覆盖实际 LSI 上界）；
   *       `Watchdog::ThreadFun()` 会在过渡开始时将 `auto_feed_interval_ms` 收紧至不大于
   *       `min(old_feed_ms, new_feed_ms)`，外部定时或易被抢占的喂狗上下文仍须保证实际
   *       喂狗间隔低于上述最短超时。
   *       Before `Start()`, updates `hiwdg_->Init` and software intervals directly. After
   *       `Start()`, stages the pending config and bumps `pending_gen_` under a brief
   *       critical section for non-blocking `Feed()` application. When lowering `PR`
   *       with a larger `RLR`, `Feed()` writes the widened `RLR` first and issues a
   *       separate refresh `Feed()` before lowering `PR`, targeting a configured floor
   *       of `min(old_timeout_ms, new_timeout_ms)` from `clock_` (`HAL_IWDG_Refresh()`
   *       writes `KR=0xAAAA` without polling a reload-complete flag, so consecutive
   *       `Feed()` intervals before reducing `PR` must cover the LSI reload delay, and
   *       strict ms guarantees assume `clock_` covers true LSI upper drift); callers
   *       driving `Feed()` externally or under preemption must also keep real feed
   *       intervals below that minimum.
   * @return ErrorCode 操作结果 / Operation result.
   */
  ErrorCode SetConfig(const Configuration& config) override;

  /**
   * @brief 喂狗并推进非阻塞 IWDG 重配状态机 / Refresh watchdog and advance the
   *        non-blocking IWDG reconfiguration state machine.
   * @note `Start()` 之后须从单一喂狗上下文调用（禁止与 `Watchdog::ThreadFun()` 并发手动
   *       调用）。有挂起重配且 `IWDG->SR` 更新标志（`PVU`/`RVU`/`WVU`/`EWU`）清零时，先
   *       刷新 `KR=0xAAAA` 再按安全顺序写 `RLR`/`PR`（降分频且重载增大时先写扩大的
   *       `RLR`，并在下一次 `Feed()` 执行刷新之后再写 `PR`；因 `HAL_IWDG_Refresh()` 不
   *       回读硬件计数加载完成标志，两次 `Feed()` 间隔需覆盖 LSI 重载延迟），同时立即将
   *       `auto_feed_interval_ms` 收紧至不大于 `min(old_feed_ms, new_feed_ms)`；后续
   *       `Feed()` 均刷新 `KR=0xAAAA`，待 `IWDG->SR` 更新标志清零后提交 `timeout_ms_` 与
   *       新喂狗周期。 After `Start()`, invoke from a single feed context. When a pending
   *       config sees clear `IWDG->SR` update flags (`PVU`/`RVU`/`WVU`/`EWU`), `Feed()`
   *       refreshes (`KR=0xAAAA`), updates `RLR`/`PR` in safe order (when lowering `PR`
   *       with a larger `RLR`, writes widened `RLR` first and issues a separate refresh
   *       `Feed()` before lowering `PR`; `HAL_IWDG_Refresh()` does not poll a hardware
   *       reload-complete bit, so consecutive `Feed()` intervals must cover the LSI
   * reload delay), clamps `auto_feed_interval_ms`, and commits once those `IWDG->SR`
   * flags clear.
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
    kIdle = 0U,
    kWaitRlr,
    kWritePr,
    kWaitCommit
  };

  PendingConfig pending_{};
  PendingConfig syncing_cfg_{};
  uint32_t pending_gen_ = 0;
  uint32_t syncing_gen_ = 0;
  uint32_t applied_gen_ = 0;
  bool started_ = false;  ///< IWDG 已启动标志 / Whether IWDG has started
  SyncStage sync_stage_ = SyncStage::kIdle;  ///< 非阻塞 PR/RLR 过渡阶段 / Non-blocking
                                             ///< PR/RLR transition stage
};

}  // namespace LibXR

#endif
