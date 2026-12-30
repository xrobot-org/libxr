#pragma once

#include <atomic>
#include <cstdint>

#include "driver_async_condition.hpp"
#include "libxr_def.hpp"
#include "usb_service.hpp"

namespace LibXR::USB
{

/**
 * @class DetachTimer
 * @brief 后端的最短断开时间：纯时间门控，不保存业务接通意图
 *        A backend's minimum detach duration: pure time gate with no attach intent
 *
 * 断开完成后由 owner（或构造）调用 Arm()，按 DriverAsyncCondition 的毫秒节拍计数，
 * 不依赖 Timebase 时间戳，避免时基选错或时间戳回退缩短断开时间。到期时发布
 * DeviceService::LIFECYCLE_EVENT 让 DeviceCore 按当前 running_requested_ 重新评估；
 * 该事件本身从不无条件接通总线。
 * Called by the owner (or constructor) after physical detach via Arm(), counting on
 * DriverAsyncCondition's millisecond tick instead of Timebase timestamps so a bad
 * timebase or rollback cannot shorten the detach. Expiry publishes
 * DeviceService::LIFECYCLE_EVENT so DeviceCore re-evaluates against running_requested_;
 * the event alone never attaches unconditionally.
 *
 * @note 对没有 PendInterrupt 的后端（如 ESP32），可传入 defer：到期时在节拍上下文调用
 *       defer，返回 false 则重启 `min_ms = max_ms = 1` 的等待以重试（按
 *       `DriverAsyncCondition` 规则需经过两个 1 ms 节拍），期间保持 Elapsed() == false；
 *       定时器任务接管并实际调度执行后调用 CompleteDeferred() 置 Elapsed() == true 并请求
 *       LIFECYCLE_EVENT，消除队满重试与后续 Arm() 的 ABA 重叠。
 *       Backends without PendInterrupt (e.g. ESP32) pass defer: Done invokes it in tick
 *       context, restarts a `min_ms = max_ms = 1` wait on false (taking two 1 ms ticks
 *       under `DriverAsyncCondition`) while keeping Elapsed() == false, and once
 *       scheduled the deferred task calls CompleteDeferred() to mark elapsed and request
 *       LIFECYCLE_EVENT, preventing retry/re-arm ABA overlap.
 */
class DetachTimer
{
 public:
  /// 到期时的延迟投递函数（节拍上下文）；返回 false 表示需重启等待重试 /
  /// Deferred expiry notifier (tick context); false restarts a retry wait
  using DeferFun = bool (*)(void* arg);

  /**
   * @brief 构造最短断开计时器 / Construct a minimum-detach timer
   * @param service 本控制器的设备服务 / This controller's device service
   * @param detach_ms 最短断开时间（毫秒）；实际不短于它。无 defer 时按
   *        `DriverAsyncCondition` 规则最多晚到 `ceil(detach_ms / T) * T + T`（1 kHz 节拍
   *        下多一个节拍）；带 defer 时还包含可能的重试节拍与延迟任务调度延迟 / Minimum
   *        detach duration in ms; never shorter. Without defer, completes by at most
   *        `ceil(detach_ms / T) * T + T` (one extra tick at 1 kHz); with defer, any
   *        retry ticks and deferred-task scheduling latency add on top.
   */
  DetachTimer(DeviceService& service, uint32_t detach_ms);

  /// 构造带 defer 的计时器 / Construct with a deferred expiry notifier
  DetachTimer(DeviceService& service, uint32_t detach_ms, DeferFun defer, void* arg);

  DetachTimer(const DetachTimer&) = delete;
  DetachTimer& operator=(const DetachTimer&) = delete;

  /**
   * @brief 在物理断开完成后启动计时 / Start counting after physical detach
   * @note 若当前已在计时（Elapsed() == false），保持原计时不延长、不重开。
   *       If already counting (Elapsed() == false), keeps the running count.
   * @note 调用者：owner 或后端构造函数 / Caller: owner or backend constructor.
   */
  void Arm();

  /**
   * @brief 最短断开时间是否已满足 / Whether the minimum detach time has elapsed
   * @note 首次 Arm() 之前返回 true / Returns true before the first Arm().
   */
  bool Elapsed() const;

  /**
   * @brief 由 defer 指定的任务上下文完成到期通知 / Finish deferred expiry in task context
   * @note 先置 elapsed_ = true，再请求 DeviceService::LIFECYCLE_EVENT（in_isr = false）。
   *       Marks elapsed_ = true, then requests DeviceService::LIFECYCLE_EVENT.
   */
  void CompleteDeferred();

 private:
  static bool Check(void* arg);
  static void Done(void* arg, ErrorCode result);

  DeviceService& service_;
  const uint32_t detach_ms_;
  std::atomic<uint32_t> elapsed_{1U};
  DeferFun defer_ = nullptr;
  void* defer_arg_ = nullptr;
#ifdef LIBXR_DEBUG_BUILD
  uint32_t tick_at_halt_ = 0U;
  uint32_t ms_at_halt_ = 0U;
#endif
  DriverAsyncCondition condition_;
};

}  // namespace LibXR::USB
