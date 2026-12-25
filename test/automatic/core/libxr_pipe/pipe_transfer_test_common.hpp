/**
 * @file pipe_transfer_test_common.hpp
 * @brief Pipe 测试共用的数据生成、延后写入和收发检查。 /
 * Shared payload, delayed-write and transfer checks for Pipe tests.
 *
 * 组合无回调、回调和 MakeSync 阻塞模式，分别执行先读后写和先写后读。
 * Combines default-empty, callback and MakeSync blocking modes in read-first and
 * write-first transfers.
 */

#pragma once

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

#include "libxr.hpp"
#include "test_assert.hpp"

namespace
{
constexpr size_t PIPE_CAPACITY = 64;
constexpr size_t MIXED_STRESS_ITERATIONS = 64;
constexpr size_t BLOCK_STRESS_ITERATIONS = 8;
constexpr uint32_t PIPE_ASYNC_TIMEOUT_MS = 200;

enum class PipeTestMode : uint8_t
{
  NONE,
  CALLBACK,
  BLOCK
};

constexpr PipeTestMode PIPE_ASYNC_MODES[] = {PipeTestMode::NONE, PipeTestMode::CALLBACK};

struct PipeCompletionProbe
{
  std::atomic<uint32_t> count{0};
  std::atomic<int> last{static_cast<int>(LibXR::ErrorCode::OK)};
  LibXR::Semaphore sem{0};

  void Reset()
  {
    count.store(0, std::memory_order_release);
    last.store(static_cast<int>(LibXR::ErrorCode::OK), std::memory_order_release);
  }

  void ExpectSingle(LibXR::ErrorCode expected)
  {
    TEST_ASSERT(sem.Wait(PIPE_ASYNC_TIMEOUT_MS) == LibXR::ErrorCode::OK);
    TEST_ASSERT(count.load(std::memory_order_acquire) == 1);
    TEST_ASSERT(static_cast<LibXR::ErrorCode>(last.load(std::memory_order_acquire)) ==
                expected);
  }

  static void OnCallback(bool in_isr, PipeCompletionProbe* self, LibXR::ErrorCode status)
  {
    self->last.store(static_cast<int>(status), std::memory_order_release);
    self->count.fetch_add(1, std::memory_order_acq_rel);
    self->sem.PostFromCallback(in_isr);
  }
};

struct PipeModeHarness
{
  explicit PipeModeHarness(PipeTestMode test_mode)
      : mode(test_mode),
        cb(test_mode == PipeTestMode::CALLBACK
               ? LibXR::Callback<LibXR::ErrorCode>::Create(
                     &PipeCompletionProbe::OnCallback, &probe)
               : LibXR::Callback<LibXR::ErrorCode>{})
  {
  }

  PipeModeHarness(const PipeModeHarness&) = delete;
  PipeModeHarness& operator=(const PipeModeHarness&) = delete;

  void Reset() { probe.Reset(); }

  void ExpectPendingSubmitted() const
  {
    if (mode == PipeTestMode::CALLBACK)
    {
      TEST_ASSERT(probe.count.load(std::memory_order_acquire) == 0);
    }
  }

  void ExpectFinal(LibXR::ErrorCode expected)
  {
    if (mode == PipeTestMode::CALLBACK)
    {
      probe.ExpectSingle(expected);
    }
  }

  PipeTestMode mode;
  PipeCompletionProbe probe;
  LibXR::Callback<LibXR::ErrorCode> cb;
};

inline void JoinPipeThread(LibXR::Thread& thread)
{
  TEST_ASSERT(thread.Join() == LibXR::ErrorCode::OK);
}

inline void ExpectPipeWaitOk(LibXR::Semaphore& sem,
                             uint32_t timeout = PIPE_ASYNC_TIMEOUT_MS)
{
  TEST_ASSERT(sem.Wait(timeout) == LibXR::ErrorCode::OK);
}

struct DelayedPipeWriteContext
{
  LibXR::WritePort* port;
  PipeModeHarness* harness;
  const uint8_t* data;
  size_t size;
  uint32_t delay_ms;
  LibXR::ErrorCode result;
  LibXR::Semaphore* done;
};

inline void DelayedPipeWrite(DelayedPipeWriteContext* ctx)
{
  LibXR::Thread::Sleep(ctx->delay_ms);
  if (ctx->harness->mode == PipeTestMode::BLOCK)
  {
    auto sync_write =
        LibXR::MakeSync(*ctx->port, std::chrono::milliseconds(PIPE_ASYNC_TIMEOUT_MS));
    ctx->result = sync_write(LibXR::ConstRawData{ctx->data, ctx->size});
  }
  else
  {
    ctx->result =
        (*ctx->port)(LibXR::ConstRawData{ctx->data, ctx->size}, ctx->harness->cb);
  }
  ctx->done->Post();
}

inline void StartDelayedPipeWriter(LibXR::Thread& thread, DelayedPipeWriteContext& ctx,
                                   const char* name)
{
  thread.Create<DelayedPipeWriteContext*>(&ctx, DelayedPipeWrite, name, 1024,
                                          LibXR::Thread::Priority::MEDIUM);
}

inline void FillPattern(std::vector<uint8_t>& buffer, uint8_t seed)
{
  for (size_t i = 0; i < buffer.size(); ++i)
  {
    buffer[i] = static_cast<uint8_t>(seed + i * 17u + (i % 5u));
  }
}

inline void ExpectPipeCallResult(PipeModeHarness& harness, LibXR::ErrorCode call_result,
                                 LibXR::ErrorCode final_result)
{
  if (harness.mode == PipeTestMode::BLOCK)
  {
    TEST_ASSERT(call_result == final_result);
  }
  else
  {
    TEST_ASSERT(call_result == LibXR::ErrorCode::OK);
    harness.ExpectFinal(final_result);
  }
}

inline void VerifyPendingReadThenWrite(PipeTestMode read_mode, PipeTestMode write_mode,
                                       size_t size, uint8_t seed)
{
  using namespace LibXR;

  Pipe pipe((size > 0) ? size : PIPE_CAPACITY);
  ReadPort& r = pipe.GetReadPort();
  WritePort& w = pipe.GetWritePort();

  std::vector<uint8_t> tx(size);
  std::vector<uint8_t> rx(size, 0xCD);
  FillPattern(tx, seed);

  PipeModeHarness read(read_mode);
  PipeModeHarness write(write_mode);

  if (read_mode == PipeTestMode::BLOCK)
  {
    Semaphore write_done;
    DelayedPipeWriteContext ctx{
        &w, &write, tx.data(), tx.size(), 5, ErrorCode::FAILED, &write_done};
    Thread writer;
    StartDelayedPipeWriter(writer, ctx, "pipe_write_async");

    auto sync_read = MakeSync(r, std::chrono::milliseconds(PIPE_ASYNC_TIMEOUT_MS));
    auto read_result = sync_read(RawData{rx.data(), rx.size()});
    TEST_ASSERT(read_result == ErrorCode::OK);
    ExpectPipeWaitOk(write_done);
    JoinPipeThread(writer);
    ExpectPipeCallResult(write, ctx.result, ErrorCode::OK);
  }
  else
  {
    AsyncRequest read_req = r(RawData{rx.data(), rx.size()}, read.cb);
    TEST_ASSERT(read_req.Ok());
    read.ExpectPendingSubmitted();

    ErrorCode write_result =
        (write_mode == PipeTestMode::BLOCK)
            ? MakeSync(w, std::chrono::milliseconds(PIPE_ASYNC_TIMEOUT_MS))(
                  ConstRawData{tx.data(), tx.size()})
            : w(ConstRawData{tx.data(), tx.size()}, write.cb);
    ExpectPipeCallResult(write, write_result, ErrorCode::OK);
    read.ExpectFinal(ErrorCode::OK);
  }

  TEST_ASSERT(std::memcmp(rx.data(), tx.data(), tx.size()) == 0);
}

inline void VerifyWriteThenRead(PipeTestMode write_mode, PipeTestMode read_mode,
                                size_t size, uint8_t seed)
{
  using namespace LibXR;

  Pipe pipe((size > 0) ? size : PIPE_CAPACITY);
  ReadPort& r = pipe.GetReadPort();
  WritePort& w = pipe.GetWritePort();

  std::vector<uint8_t> tx(size);
  std::vector<uint8_t> rx(size, 0xEF);
  FillPattern(tx, seed);

  PipeModeHarness read(read_mode);
  PipeModeHarness write(write_mode);

  ErrorCode write_result =
      (write_mode == PipeTestMode::BLOCK)
          ? MakeSync(w, std::chrono::milliseconds(PIPE_ASYNC_TIMEOUT_MS))(
                ConstRawData{tx.data(), tx.size()})
          : w(ConstRawData{tx.data(), tx.size()}, write.cb);
  ExpectPipeCallResult(write, write_result, ErrorCode::OK);

  ErrorCode read_result =
      (read_mode == PipeTestMode::BLOCK)
          ? MakeSync(r, std::chrono::milliseconds(PIPE_ASYNC_TIMEOUT_MS))(
                RawData{rx.data(), rx.size()})
          : r(RawData{rx.data(), rx.size()}, read.cb).SubmitResult();
  ExpectPipeCallResult(read, read_result, ErrorCode::OK);

  TEST_ASSERT(std::memcmp(rx.data(), tx.data(), tx.size()) == 0);
  TEST_ASSERT(r.Size() == 0);
}

}  // namespace
