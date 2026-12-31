/**
 * @file rw_test_common.hpp
 * @brief 读写测试共用的异步回调、同步模式、工作线程与手动完成辅助。 /
 * Shared async callback, sync mode, worker thread, and manual-completion helpers for
 * read/write tests.
 */

#pragma once

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>

#include "async_request.hpp"
#include "libxr_cb.hpp"
#include "libxr_def.hpp"
#include "libxr_pipe.hpp"
#include "libxr_rw.hpp"
#include "make_sync.hpp"
#include "semaphore.hpp"
#include "test_assert.hpp"
#include "thread.hpp"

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
  TestMode mode;
  uint32_t timeout_ms;
  CompletionProbe probe;
  LibXR::Callback<LibXR::ErrorCode> callback;

  explicit CallbackHarness(TestMode m, uint32_t tmo = ASYNC_TIMEOUT_MS)
      : mode(m),
        timeout_ms(tmo),
        callback(m == TestMode::CALLBACK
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
    TEST_ASSERT(probe.sem.Wait(ASYNC_TIMEOUT_MS) == LibXR::ErrorCode::OK &&
                probe.count.load(std::memory_order_acquire) == 1U &&
                static_cast<LibXR::ErrorCode>(
                    probe.last.load(std::memory_order_acquire)) == expected);
  }
  static void OnCallback(bool in_isr, CallbackHarness* self, LibXR::ErrorCode status)
  {
    self->probe.last.store(static_cast<int>(status), std::memory_order_release);
    self->probe.count.fetch_add(1U, std::memory_order_acq_rel);
    self->probe.sem.PostFromCallback(in_isr);
  }
};

using ReadHarness = CallbackHarness;
using WriteHarness = CallbackHarness;

}  // namespace LibXRTest

namespace
{
using LibXRTest::ALL_MODES;
using LibXRTest::ASYNC_MODES;
using LibXRTest::ASYNC_TIMEOUT_MS;
using LibXRTest::ReadHarness;
using LibXRTest::SHORT_WAIT_MS;
using LibXRTest::TestMode;
using LibXRTest::WriteHarness;

inline void JoinThreadIfNeeded(LibXR::Thread& thread)
{
  TEST_ASSERT(thread.Join() == LibXR::ErrorCode::OK);
}
inline void ExpectWaitOk(LibXR::Semaphore& sem, uint32_t timeout = ASYNC_TIMEOUT_MS)
{
  TEST_ASSERT(sem.Wait(timeout) == LibXR::ErrorCode::OK);
}

struct ReadQueueCompletionContext
{
  LibXR::ReadPort* port;
  LibXR::Semaphore* done;
  const uint8_t* data;
  size_t size;
};

inline void CompletePendingReadFromQueue(ReadQueueCompletionContext ctx)
{
  auto queue = ctx.port->GetReadQueue(false);
  TEST_ASSERT(queue.PushBatch(ctx.data, ctx.size) == LibXR::ErrorCode::OK);
  queue.Publish();
  ctx.done->Post();
}

struct WriteFinishContext
{
  LibXR::WritePort* port;
  LibXR::Semaphore* done;
  LibXR::ErrorCode result;
};

inline void FinishPendingWrite(WriteFinishContext ctx)
{
  static uint8_t sink[4096];
  for (;;)
  {
    auto queue = ctx.port->GetWriteQueue(false);
    if (queue.Empty())
    {
      LibXR::Thread::Yield();
      continue;
    }
    if (ctx.result == LibXR::ErrorCode::OK)
    {
      TEST_ASSERT(queue.AvailableSize() <= sizeof(sink));
      queue.PopAll(sink);
    }
    else
    {
      queue.FailFront(ctx.result);
    }
    break;
  }
  ctx.done->Post();
}

inline void StartReadQueueCompleter(LibXR::Thread& thread, LibXR::ReadPort& port,
                                    LibXR::Semaphore& done, const uint8_t* data,
                                    size_t size, const char* name)
{
  thread.Create(ReadQueueCompletionContext{&port, &done, data, size},
                CompletePendingReadFromQueue, name, 1024,
                LibXR::Thread::Priority::MEDIUM);
}

inline void StartWriteFinisher(LibXR::Thread& thread, LibXR::WritePort& port,
                               LibXR::Semaphore& done, LibXR::ErrorCode result,
                               const char* name)
{
  thread.Create(WriteFinishContext{&port, &done, result}, FinishPendingWrite, name, 1024,
                LibXR::Thread::Priority::MEDIUM);
}

inline void PendingWriteFun(LibXR::WritePort&, bool) {}

}  // namespace
