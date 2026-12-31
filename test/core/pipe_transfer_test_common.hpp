/**
 * @file pipe_transfer_test_common.hpp
 * @brief Pipe 测试共用的数据生成、延后写入和收发检查。 /
 * Shared payload, delayed-write and transfer checks for Pipe tests.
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
    TEST_ASSERT(sem.Wait(PIPE_ASYNC_TIMEOUT_MS) == LibXR::ErrorCode::OK &&
                count.load(std::memory_order_acquire) == 1 &&
                static_cast<LibXR::ErrorCode>(last.load(std::memory_order_acquire)) ==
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
  explicit PipeModeHarness(PipeTestMode m)
      : mode(m),
        cb(m == PipeTestMode::CALLBACK ? LibXR::Callback<LibXR::ErrorCode>::Create(
                                             &PipeCompletionProbe::OnCallback, &probe)
                                       : LibXR::Callback<LibXR::ErrorCode>{})
  {
  }
  void Reset() { probe.Reset(); }
  void ExpectPending() const
  {
    TEST_ASSERT(mode != PipeTestMode::CALLBACK ||
                probe.count.load(std::memory_order_acquire) == 0);
  }
  void ExpectFinal(LibXR::ErrorCode exp)
  {
    if (mode == PipeTestMode::CALLBACK)
    {
      probe.ExpectSingle(exp);
    }
  }
  PipeTestMode mode;
  PipeCompletionProbe probe;
  LibXR::Callback<LibXR::ErrorCode> cb;
};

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

inline void StartDelayedPipeWriter(LibXR::Thread& thread, DelayedPipeWriteContext& ctx,
                                   const char* name)
{
  thread.Create<DelayedPipeWriteContext*>(
      &ctx,
      [](DelayedPipeWriteContext* c)
      {
        LibXR::Thread::Sleep(c->delay_ms);
        c->result =
            (c->harness->mode == PipeTestMode::BLOCK)
                ? LibXR::MakeSync(*c->port,
                                  std::chrono::milliseconds(PIPE_ASYNC_TIMEOUT_MS))(
                      LibXR::ConstRawData{c->data, c->size})
                : (*c->port)(LibXR::ConstRawData{c->data, c->size}, c->harness->cb);
        c->done->Post();
      },
      name, 1024, LibXR::Thread::Priority::MEDIUM);
}

inline void FillPattern(std::vector<uint8_t>& buf, uint8_t seed)
{
  for (size_t i = 0; i < buf.size(); ++i)
  {
    buf[i] = static_cast<uint8_t>(seed + i * 17u + (i % 5u));
  }
}

inline void ExpectPipeCall(PipeModeHarness& h, LibXR::ErrorCode res, LibXR::ErrorCode exp)
{
  if (h.mode == PipeTestMode::BLOCK)
  {
    TEST_ASSERT(res == exp);
  }
  else
  {
    TEST_ASSERT(res == LibXR::ErrorCode::OK);
    h.ExpectFinal(exp);
  }
}

inline void VerifyPipeTransfer(bool read_first, PipeTestMode rm, PipeTestMode wm,
                               size_t size, uint8_t seed)
{
  using namespace LibXR;
  Pipe pipe((size > 0) ? size : PIPE_CAPACITY);
  ReadPort& r = pipe.GetReadPort();
  WritePort& w = pipe.GetWritePort();
  std::vector<uint8_t> tx(size), rx(size, 0xCD);
  FillPattern(tx, seed);
  PipeModeHarness read(rm), write(wm);
  auto tmo = std::chrono::milliseconds(PIPE_ASYNC_TIMEOUT_MS);
  auto do_w = [&]()
  {
    return (wm == PipeTestMode::BLOCK) ? MakeSync(w, tmo)(ConstRawData{tx.data(), size})
                                       : w(ConstRawData{tx.data(), size}, write.cb);
  };
  auto do_r = [&]()
  {
    return (rm == PipeTestMode::BLOCK)
               ? MakeSync(r, tmo)(RawData{rx.data(), size})
               : r(RawData{rx.data(), size}, read.cb).SubmitResult();
  };

  if (read_first && rm == PipeTestMode::BLOCK)
  {
    Semaphore done;
    DelayedPipeWriteContext ctx{&w, &write, tx.data(), size, 5, ErrorCode::FAILED, &done};
    Thread writer;
    StartDelayedPipeWriter(writer, ctx, "pipe_write_async");
    TEST_ASSERT(MakeSync(r, tmo)(RawData{rx.data(), size}) == ErrorCode::OK);
    TEST_ASSERT(done.Wait(PIPE_ASYNC_TIMEOUT_MS) == ErrorCode::OK &&
                writer.Join() == ErrorCode::OK);
    ExpectPipeCall(write, ctx.result, ErrorCode::OK);
  }
  else if (read_first)
  {
    TEST_ASSERT(r(RawData{rx.data(), size}, read.cb).Ok());
    read.ExpectPending();
    ExpectPipeCall(write, do_w(), ErrorCode::OK);
    read.ExpectFinal(ErrorCode::OK);
  }
  else
  {
    ExpectPipeCall(write, do_w(), ErrorCode::OK);
    ExpectPipeCall(read, do_r(), ErrorCode::OK);
    TEST_ASSERT(r.Size() == 0);
  }
  TEST_ASSERT(std::memcmp(rx.data(), tx.data(), size) == 0);
}
}  // namespace
