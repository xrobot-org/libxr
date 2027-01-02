#pragma once

#include "libxr_def.hpp"
#include "libxr_system.hpp"

namespace LibXR
{

/**
 * @brief 线程互斥锁（`system/none` 后端仅限非 ISR 上下文） / Thread mutex
 *        (`system/none` backend is non-ISR only)
 */
class Mutex
{
 public:
  /// @brief 构造互斥锁 / Construct mutex
  Mutex();

  /// @brief 析构互斥锁 / Destroy mutex
  ~Mutex();

  /// @brief 阻塞加锁，成功返回 `ErrorCode::OK` / Lock mutex (blocking), returns
  /// `ErrorCode::OK`
  ErrorCode Lock();

  /// @brief 非阻塞尝试加锁，成功返回 `OK`，已占用返回 `BUSY` / Try lock, returns `OK`
  /// or `BUSY`
  [[nodiscard]] ErrorCode TryLock();

  /// @brief 解锁互斥锁 / Unlock mutex
  void Unlock();

  /// @brief RAII 自动加解锁守卫 / RAII lock guard
  class LockGuard
  {
   public:
    /// @brief 构造并加锁 / Construct and lock
    LockGuard(Mutex& mutex) : mutex_(mutex) { mutex_.Lock(); }

    /// @brief 析构并解锁 / Destroy and unlock
    ~LockGuard() { mutex_.Unlock(); }

   private:
    Mutex& mutex_;  ///< 被管理的互斥锁 / Managed mutex
  };

 private:
  libxr_mutex_handle mutex_handle_;  ///< 互斥锁句柄 / Mutex handle
};

}  // namespace LibXR
