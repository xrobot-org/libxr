// Portions of LibXR's RTT support are derived from SEGGER RTT.
// https://github.com/SEGGERMicro/RTT
//
// Copyright (c) 2026 SEGGER Microcontroller GmbH All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following condition is met:
//
// 1. Redistributions of source code must retain the above copyright notice, this
//    condition and the following disclaimer.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
// ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
// WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
// DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDERS AND CONTRIBUTORS BE LIABLE
// FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
// DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
// SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
// CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
// OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

#pragma once

#include <atomic>
#include <concepts>
#include <cstdint>
#include <type_traits>
#include <utility>

#include "segger_rtt.hpp"

namespace LibXR::Debug
{

/**
 * @brief 无状态配对锁接口 / Lock with parameterless acquire and release.
 * @note Lock 返回 void 表示必定成功；bool 仅 true 成功；ErrorCode 仅 OK 成功。
 *       Lock succeeds unconditionally for void, on true for bool, or on ErrorCode::OK.
 */
template <typename Lock>
concept RttBasicLock = requires(Lock& lock) {
  requires std::same_as<decltype(lock.Lock()), void> ||
               std::same_as<decltype(lock.Lock()), bool> ||
               std::same_as<decltype(lock.Lock()), ErrorCode>;
  { lock.Unlock() };
};

/** @brief 保存并恢复调用者状态的互斥策略 / Mutually exclusive saved-state lock policy. */
template <typename Policy>
concept RttScopedStateLock = !RttBasicLock<Policy> && requires(Policy& policy) {
  { policy.Unlock(policy.Lock()) };
};

/**
 * @brief 无操作锁，供需要锁类型的通用调用点使用 / No-op lock for generic lock call sites.
 * @note 仅用于单上下文或已按通道分离的访问，不提供互斥。
 * Use only with a single context or separated channels; this provides no mutual
 * exclusion.
 */
struct RttNoOpLock
{
  /** @brief 不执行加锁 / Acquire without any operation. */
  void Lock() noexcept {}

  /** @brief 不执行解锁 / Release without any operation. */
  void Unlock() noexcept {}
};

static_assert(RttBasicLock<RttNoOpLock>);

/**
 * @brief 单次尝试的 RTT 通道锁 / Single-attempt RTT channel lock.
 * @note 在启动阶段配置通道。所有写者共用同一实例，锁的寿命覆盖所有调用。
 *       Configure the channel at startup. All writers share one instance that outlives
 *       every call. A failed attempt may be spurious. Never retry in an ISR.
 *       仅在确认目标的 32 位原子操作有界且无需等待时用于中断，否则使用独占通道。
 *       Use in ISRs only after verifying bounded, non-waiting 32-bit atomics on the
 *       target. Otherwise dedicate a channel to the ISR.
 */
class RttTryLock
{
 public:
  RttTryLock() = default;
  RttTryLock(const RttTryLock&) = delete;
  RttTryLock& operator=(const RttTryLock&) = delete;
  RttTryLock(RttTryLock&&) = delete;
  RttTryLock& operator=(RttTryLock&&) = delete;

  /**
   * @brief 仅尝试一次，不重试 / Attempt acquisition once without retrying.
   * @return 成功时返回 true，竞争、重入或伪失败时返回 false。
   *         True on success, false on contention, reentry or spurious failure.
   */
  [[nodiscard]] bool Lock() noexcept
  {
    uint32_t expected = 0u;
    return held_.compare_exchange_weak(expected, 1u, std::memory_order_acquire,
                                       std::memory_order_relaxed);
  }

  /** @brief 仅由持有者释放 / Release once, only after successful acquisition. */
  void Unlock() noexcept { held_.store(0u, std::memory_order_release); }

 private:
  std::atomic<uint32_t> held_{0u};
};

static_assert(RttBasicLock<RttTryLock>);

/**
 * @brief RTT 外部串行化守卫 / RTT external serialization guard.
 * @tparam Lock 普通锁或保存状态策略 / Basic lock or saved-state policy.
 * @note 首选单上下文或按通道分离的无锁访问，例如 Ch0 用于单个任务，Ch1 用于单个 ISR。
 * Prefer zero-locking access from a single context or separated channels, for example
 * Ch0 for one task and Ch1 for one ISR.
 * 启用中断或多线程并发访问任意通道（含按通道分离无锁用法）前，须先在单线程启动阶段完成
 * SeggerRtt::Init()。
 * Complete SeggerRtt::Init() during single-threaded startup before enabling interrupts or
 * concurrent multi-threaded access to any channel (including separated channels).
 * 通用调用点若需要锁类型，可使用 RttNoOpLock。
 * Use RttNoOpLock when a generic call site requires a lock type.
 * 多线程且仅任务上下文时，LibXR::Mutex 直接满足 RttBasicLock，不屏蔽中断。
 * For task-only multi-thread concurrency, LibXR::Mutex directly satisfies RttBasicLock
 * with zero interrupt masking.
 * 任务与中断共享通道时可使用同一个 RttTryLock，失败返回零，不解锁。
 * Tasks and ISRs may share one RttTryLock on supported targets. A failed acquisition
 * returns zero without releasing the owner's lock.
 */
template <typename Lock>
  requires RttBasicLock<Lock> || RttScopedStateLock<Lock>
class SeggerRttLockedGuard;

/** @brief 从调用者锁推导守卫类型 / Deduce the guard type from the caller's lock. */
template <typename Lock>
SeggerRttLockedGuard(Lock&) -> SeggerRttLockedGuard<Lock>;

/** @brief 普通锁守卫，尊重加锁失败 / Basic guard honoring acquisition failure. */
template <RttBasicLock Lock>
class SeggerRttLockedGuard<Lock>
{
 public:
  /** @brief 尝试取得锁 / Acquire the supplied lock. */
  explicit SeggerRttLockedGuard(Lock& lock) noexcept(noexcept(lock.Lock())) : lock_(lock)
  {
    if constexpr (std::is_same_v<decltype(lock.Lock()), ErrorCode>)
    {
      locked_ = (lock.Lock() == ErrorCode::OK);
    }
    else if constexpr (std::is_same_v<decltype(lock.Lock()), bool>)
    {
      locked_ = lock.Lock();
    }
    else
    {
      lock.Lock();
      locked_ = true;
    }
  }

  /** @brief 仅在成功加锁后释放 / Release only after successful acquisition. */
  ~SeggerRttLockedGuard() noexcept(noexcept(std::declval<Lock&>().Unlock()))
  {
    if (locked_)
    {
      lock_.Unlock();
    }
  }

  SeggerRttLockedGuard(const SeggerRttLockedGuard&) = delete;
  SeggerRttLockedGuard& operator=(const SeggerRttLockedGuard&) = delete;
  SeggerRttLockedGuard(SeggerRttLockedGuard&&) = delete;
  SeggerRttLockedGuard& operator=(SeggerRttLockedGuard&&) = delete;

  /** @brief 是否成功加锁 / Whether acquisition succeeded. */
  [[nodiscard]] bool IsLocked() const noexcept { return locked_; }

 private:
  Lock& lock_;           ///< 调用者提供的锁 / Caller-owned lock.
  bool locked_ = false;  ///< 取得状态 / Acquisition status.
};

/** @brief 恢复原状态的策略守卫 / Policy guard restoring the exact previous state. */
template <RttScopedStateLock Lock>
class SeggerRttLockedGuard<Lock>
{
 public:
  /** @brief 策略保存的状态类型 / Saved policy state type. */
  using State = std::remove_cvref_t<decltype(std::declval<Lock&>().Lock())>;

  /** @brief 加锁并保存状态 / Acquire and save state. */
  explicit SeggerRttLockedGuard(Lock& lock) noexcept(noexcept(State(lock.Lock())))
      : lock_(lock), state_(lock.Lock())
  {
  }

  /** @brief 释放并恢复状态 / Release and restore state. */
  ~SeggerRttLockedGuard() noexcept(
      noexcept(std::declval<Lock&>().Unlock(std::declval<State&>())) &&
      std::is_nothrow_destructible_v<State>)
  {
    lock_.Unlock(state_);
  }

  SeggerRttLockedGuard(const SeggerRttLockedGuard&) = delete;
  SeggerRttLockedGuard& operator=(const SeggerRttLockedGuard&) = delete;
  SeggerRttLockedGuard(SeggerRttLockedGuard&&) = delete;
  SeggerRttLockedGuard& operator=(SeggerRttLockedGuard&&) = delete;

  /** @brief 是否成功加锁 / Whether acquisition succeeded. */
  [[nodiscard]] bool IsLocked() const noexcept { return true; }

 private:
  Lock& lock_;   ///< 调用者策略 / Caller-owned policy.
  State state_;  ///< 原状态 / Previous state.
};

namespace detail
{
template <auto Write, typename Lock>
size_t WriteWithGuard(
    uint32_t up_index, Lock& lock, const void* data,
    size_t size) noexcept(noexcept(SeggerRttLockedGuard<Lock>(lock)) &&
                          std::is_nothrow_destructible_v<SeggerRttLockedGuard<Lock>>)
{
  if (data == nullptr || size == 0u)
  {
    return 0u;
  }
  SeggerRttLockedGuard<Lock> guard(lock);
  if (!guard.IsLocked())
  {
    return 0u;
  }
  return Write(up_index, data, size);
}
}  // namespace detail

/**
 * @brief 使用通道模式加锁写入 / Write under a lock using channel mode.
 * @param up_index 上行通道索引 / Up-channel index.
 * @param lock 调用者提供的锁 / Caller-owned lock.
 * @param data 源字节，空指针不加锁 / Source bytes; null skips locking.
 * @param size 字节数，零长度不加锁 / Byte count; zero skips locking.
 * @return 实际写入字节数；加锁失败返回零 / Bytes written, or zero on lock failure.
 */
template <typename Lock>
  requires RttBasicLock<Lock> || RttScopedStateLock<Lock>
size_t WriteLocked(uint32_t up_index, Lock& lock, const void* data, size_t size) noexcept(
    noexcept(SeggerRttLockedGuard<Lock>(lock)) &&
    std::is_nothrow_destructible_v<SeggerRttLockedGuard<Lock>>)
{
  return detail::WriteWithGuard<SeggerRtt::WriteNoLock>(up_index, lock, data, size);
}

/** @brief 加锁后整块跳过式写入，空输入不加锁 / Locked SKIP write; empty input skips
 * locking. */
template <typename Lock>
  requires RttBasicLock<Lock> || RttScopedStateLock<Lock>
size_t WriteSkipLocked(
    uint32_t up_index, Lock& lock, const void* data,
    size_t size) noexcept(noexcept(SeggerRttLockedGuard<Lock>(lock)) &&
                          std::is_nothrow_destructible_v<SeggerRttLockedGuard<Lock>>)
{
  return detail::WriteWithGuard<SeggerRtt::WriteSkipNoLock>(up_index, lock, data, size);
}

/** @brief 加锁后前缀截断式写入，空输入不加锁 / Locked TRIM write; empty input skips
 * locking. */
template <typename Lock>
  requires RttBasicLock<Lock> || RttScopedStateLock<Lock>
size_t WriteTrimLocked(
    uint32_t up_index, Lock& lock, const void* data,
    size_t size) noexcept(noexcept(SeggerRttLockedGuard<Lock>(lock)) &&
                          std::is_nothrow_destructible_v<SeggerRttLockedGuard<Lock>>)
{
  return detail::WriteWithGuard<SeggerRtt::WriteTrimNoLock>(up_index, lock, data, size);
}

}  // namespace LibXR::Debug
