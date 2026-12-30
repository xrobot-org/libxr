/**
 * @file rw_mode_test_common.hpp
 * @brief 读写测试共用的异步回调与同步模式检查辅助。 /
 * Shared async callback and sync mode helpers for read/write tests.
 *
 * 为无通知、回调和 MakeSync 阻塞模式准备观察状态与超时参数。
 * Prepares observation state and timeout settings for none, callback, and MakeSync modes.
 */

#pragma once

#include <atomic>
#include <chrono>

#include "async_request.hpp"
#include "libxr.hpp"
#include "libxr_def.hpp"
#include "libxr_pipe.hpp"
#include "libxr_rw.hpp"
#include "make_sync.hpp"
#include "test.hpp"
#include "test_assert.hpp"

namespace LibXRTest
{

inline constexpr uint32_t ASYNC_TIMEOUT_MS = 200;
inline constexpr uint32_t SHORT_WAIT_MS = 100;

enum class TestMode : uint8_t
{
  NONE,
  CALLBACK,
  BLOCK
};

inline constexpr TestMode ALL_MODES[] = {TestMode::NONE, TestMode::CALLBACK,
                                         TestMode::BLOCK};
inline constexpr TestMode ASYNC_MODES[] = {TestMode::NONE, TestMode::CALLBACK};

struct CompletionProbe
{
  std::atomic<uint32_t> count{0};
  std::atomic<int> last{static_cast<int>(LibXR::ErrorCode::OK)};
  LibXR::Semaphore sem;

  CompletionProbe() : sem(0) {}

  void Reset()
  {
    count.store(0, std::memory_order_release);
    last.store(static_cast<int>(LibXR::ErrorCode::OK), std::memory_order_release);
  }
};

struct CallbackHarness
{
  explicit CallbackHarness(TestMode test_mode,
                           uint32_t test_timeout_ms = ASYNC_TIMEOUT_MS)
      : mode(test_mode),
        timeout_ms(test_timeout_ms),
        callback(test_mode == TestMode::CALLBACK
                     ? LibXR::Callback<LibXR::ErrorCode>::Create(OnCallback, this)
                     : LibXR::Callback<LibXR::ErrorCode>{})
  {
    Reset();
  }

  CallbackHarness(const CallbackHarness&) = delete;
  CallbackHarness& operator=(const CallbackHarness&) = delete;

  void Reset() { probe.Reset(); }

  void ExpectPendingSubmitted() const
  {
    if (mode == TestMode::CALLBACK)
    {
      TEST_ASSERT(probe.count.load(std::memory_order_acquire) == 0U);
    }
  }

  void ExpectFinal(LibXR::ErrorCode expected)
  {
    if (mode != TestMode::CALLBACK)
    {
      return;
    }
    TEST_ASSERT(probe.sem.Wait(ASYNC_TIMEOUT_MS) == LibXR::ErrorCode::OK);
    TEST_ASSERT(probe.count.load(std::memory_order_acquire) == 1U);
    TEST_ASSERT(static_cast<LibXR::ErrorCode>(
                    probe.last.load(std::memory_order_acquire)) == expected);
  }

  static void OnCallback(bool in_isr, CallbackHarness* self, LibXR::ErrorCode status)
  {
    self->probe.last.store(static_cast<int>(status), std::memory_order_release);
    self->probe.count.fetch_add(1U, std::memory_order_acq_rel);
    self->probe.sem.PostFromCallback(in_isr);
  }

  TestMode mode;
  uint32_t timeout_ms;
  CompletionProbe probe;
  LibXR::Callback<LibXR::ErrorCode> callback;
};

using ReadHarness = CallbackHarness;
using WriteHarness = CallbackHarness;

}  // namespace LibXRTest
