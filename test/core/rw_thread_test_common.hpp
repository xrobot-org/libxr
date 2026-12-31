/**
 * @file rw_thread_test_common.hpp
 * @brief Shared worker and waiting helpers for read/write tests.
 */

#pragma once

#include "rw_mode_test_common.hpp"
#include "test_assert.hpp"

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

void CompletePendingReadFromQueue(ReadQueueCompletionContext ctx)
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

void FinishPendingWrite(WriteFinishContext ctx)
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
}  // namespace
