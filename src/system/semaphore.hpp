#pragma once

#include "libxr_assert.hpp"
#include "libxr_def.hpp"
#include "libxr_system.hpp"

namespace LibXR
{

/// @brief 线程/ISR 同步信号量 / Thread and ISR synchronization semaphore
class Semaphore
{
 public:
  /// @brief 构造信号量并设置初始计数 / Construct semaphore with initial count
  Semaphore(uint32_t init_count = 0);

  /// @brief 析构信号量 / Destroy semaphore
  ~Semaphore();

  /// @brief 释放（递增）信号量 / Release (increment) semaphore
  void Post();

  /// @brief 从回调/ISR 释放信号量（`in_isr` 指示中断上下文） / Release semaphore from
  /// callback or ISR (`in_isr` indicates ISR context)
  void PostFromCallback(bool in_isr);

  /**
   * @brief 等待并获取信号量 / Wait for and acquire semaphore
   * @param timeout 超时时间 (ms) / Timeout in milliseconds
   * @return `OK`、`TIMEOUT`，或 ThreadX 后端出错时返回 `FAILED` / `OK`, `TIMEOUT`, or
   *         `FAILED` on ThreadX backend error
   */
  ErrorCode Wait(uint32_t timeout = UINT32_MAX);

  /**
   * @brief 读取当前计数值（瞬时快照；建立同步仍须经 `Wait()`） / Snapshot current
   *        count (synchronization still requires `Wait()`)
   * @note 裸机/WebAsm 后端仅允许在静止无并发时读值 / On bare-metal/WebAsm, valid
   *       only while quiescent
   */
  size_t Value();

 private:
  libxr_semaphore_handle semaphore_handle_;  ///< 信号量句柄 / Semaphore handle
};

/// \cond
namespace Detail
{
inline void WaitClaimedNotification(Semaphore& sem)
{
  ErrorCode wait_ans = ErrorCode::OK;
  do
  {
    wait_ans = sem.Wait(UINT32_MAX);
  } while (wait_ans == ErrorCode::TIMEOUT);
  REQUIRE(wait_ans == ErrorCode::OK);
}
}  // namespace Detail
/// \endcond

}  // namespace LibXR
