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
   *       挂起配置并递增代际号，延迟到下一次 `Feed()` 上下文原子提交到 `IWDG`
   * 硬件，既防止 休眠中的喂狗线程因提前缩窗复位，也消除 `KR=0x5555` 与 `0xAAAA`
   * 竞争。若未运行 自动喂狗线程（或已停止自动喂狗）需立即落到硬件，在 `SetConfig()`
   * 后紧跟调用 一次 `Feed()` 即可；当 `Watchdog::ThreadFun()`
   * 处于休眠期时，请勿从其他线程 并发手动调用 `Feed()` 提交更短超时，应由 `ThreadFun()`
   * 唤醒后自行提交。 Before `Start()`, updates `hiwdg_->Init` and software intervals
   * directly. After `Start()`, stages the pending config and bumps `pending_gen_` under a
   * brief critical section for atomic commit in the next `Feed()` context, preventing a
   *       sleeping feeder thread from resetting on an early window shrink and avoiding
   *       `KR=0x5555` vs `0xAAAA` races. When no auto-feed thread is running, call
   *       `Feed()` immediately after `SetConfig()`; while `Watchdog::ThreadFun()` is
   *       sleeping on an older interval, do not manually call `Feed()` from another
   *       thread to shrink `timeout_ms`—let `ThreadFun()` commit on its wakeup `Feed()`.
   * @return ErrorCode 操作结果 / Operation result.
   */
  ErrorCode SetConfig(const Configuration& config) override;

  /**
   * @brief 喂狗并在有挂起重配时安全提交到 IWDG 硬件 / Refresh watchdog and commit any
   *        pending reconfiguration to IWDG hardware.
   * @note `Start()` 之后本函数为 `IWDG` 硬件寄存器的唯一写者，内部通过 `feed_busy_`
   *       保证单飞访问（并发重入直接返回 `ErrorCode::BUSY`）。无挂起重配时直接执行
   *       `HAL_IWDG_Refresh`；存在挂起重配且 `IWDG->SR` 更新忙位未清零时仅刷新保活并保留
   *       挂起状态待下次重试；忙位空闲时写入新配置并调用 `HAL_IWDG_Init`，成功后同步提交
   *       `timeout_ms_`、`auto_feed_interval_ms` 与 `applied_gen_`。
   *       After `Start()`, this method is the sole writer to `IWDG` hardware registers,
   *       serialized by `feed_busy_` (concurrent re-entry returns `ErrorCode::BUSY`).
   *       On the fast path it calls `HAL_IWDG_Refresh`; if a pending reconfiguration sees
   *       busy update bits in `IWDG->SR`, it refreshes only and defers commit to the next
   *       `Feed()`. Once `SR` update bits are clear, it calls `HAL_IWDG_Init` and commits
   *       `timeout_ms_`, `auto_feed_interval_ms`, and `applied_gen_` on `HAL_OK`.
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
  uint32_t pending_gen_ = 0;
  uint32_t applied_gen_ = 0;
  bool started_ = false;    ///< IWDG 已启动标志 / Whether HAL_IWDG_Init has started IWDG
  bool feed_busy_ = false;  ///< Feed() 正在访问硬件 / Feed() currently owns IWDG HW
};

}  // namespace LibXR

#endif
