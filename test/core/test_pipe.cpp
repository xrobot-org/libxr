/**
 * @file test_pipe.cpp
 * @brief 检查 Pipe 收发顺序、操作模式、零长度请求和重复使用。 /
 * Tests Pipe transfer order, operation modes, empty requests and reuse.
 */

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

#include "libxr_cb.hpp"
#include "libxr_def.hpp"
#include "libxr_pipe.hpp"
#include "libxr_rw.hpp"
#include "make_sync.hpp"
#include "semaphore.hpp"
#include "test_assert.hpp"
#include "thread.hpp"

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

void StartDelayedPipeWriter(LibXR::Thread& thread, DelayedPipeWriteContext& ctx,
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

void FillPattern(std::vector<uint8_t>& buf, uint8_t seed)
{
  for (size_t i = 0; i < buf.size(); ++i)
  {
    buf[i] = static_cast<uint8_t>(seed + i * 17u + (i % 5u));
  }
}

void ExpectPipeCall(PipeModeHarness& h, LibXR::ErrorCode res, LibXR::ErrorCode exp)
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

void VerifyPipeTransfer(bool read_first, PipeTestMode rm, PipeTestMode wm, size_t size,
                        uint8_t seed)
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

void VerifyZeroModes(PipeTestMode mode)
{
  using namespace LibXR;
  Pipe pipe(8);
  WritePort& w = pipe.GetWritePort();
  ReadPort& r = pipe.GetReadPort();
  PipeModeHarness h(mode);

  TEST_ASSERT(w(ConstRawData{nullptr, 0}, h.cb) == ErrorCode::OK);
  h.ExpectFinal(ErrorCode::OK);
  TEST_ASSERT(w.Size() == 0);

  uint8_t tx = 0x5A, rx = 0, dummy = 0x11;
  TEST_ASSERT(w(ConstRawData{&tx, 1}) == ErrorCode::OK);
  h.Reset();
  TEST_ASSERT(r(RawData{&dummy, 0}, h.cb).Ok());
  h.ExpectFinal(ErrorCode::OK);
  TEST_ASSERT(r(RawData{&rx, 1}).Ok() && rx == tx);
}

void TestPipeChunkedAndStream()
{
  using namespace LibXR;
  Pipe pipe(64);
  ReadPort& r = pipe.GetReadPort();
  WritePort& w = pipe.GetWritePort();

  const uint8_t c1[] = {'H', 'e', 'l'}, c2[] = {'l', 'o', ' ', 'X', 'R'};
  uint8_t rx[8] = {};
  TEST_ASSERT(r(RawData{rx, sizeof(rx)}).Ok() &&
              w(ConstRawData{c1, sizeof(c1)}) == ErrorCode::OK &&
              w(ConstRawData{c2, sizeof(c2)}) == ErrorCode::OK &&
              std::memcmp(rx, "Hello XR", 8) == 0);

  PipeCompletionProbe probe;
  auto cb = Callback<ErrorCode>::Create(&PipeCompletionProbe::OnCallback, &probe);
  std::memset(rx, 0, sizeof(rx));
  TEST_ASSERT(r(RawData{rx, sizeof(rx)}).Ok());
  WritePort::Stream ws(&w, cb);
  const uint8_t a[] = {0x21, 0x22, 0x23}, b[] = {0x31, 0x32, 0x33, 0x34, 0x35};
  ws << ConstRawData{a, sizeof(a)} << ConstRawData{b, sizeof(b)};
  TEST_ASSERT(ws.Commit() == ErrorCode::OK &&
              std::memcmp(rx, "\x21\x22\x23\x31\x32\x33\x34\x35", 8) == 0);
  probe.ExpectSingle(ErrorCode::OK);

  const uint8_t p1[] = {'T', '1'}, ext[] = {'E', 'X', 'T'}, p2[] = {'T', '2', '!'};
  std::memset(rx, 0, sizeof(rx));
  TEST_ASSERT(r(RawData{rx, sizeof(rx)}).Ok());
  WritePort::Stream owner(&w), external(&w);
  owner << ConstRawData{p1, sizeof(p1)};
  TEST_ASSERT(owner.Commit() == ErrorCode::OK);
  external << ConstRawData{ext, sizeof(ext)};
  TEST_ASSERT(external.Commit() == ErrorCode::OK);
  owner << ConstRawData{p2, sizeof(p2)};
  TEST_ASSERT(owner.Commit() == ErrorCode::OK && std::memcmp(rx, "T1EXTT2!", 8) == 0);
}

void TestPipeStress()
{
  using namespace LibXR;
  Pipe pipe(PIPE_CAPACITY);
  ReadPort& r = pipe.GetReadPort();
  WritePort& w = pipe.GetWritePort();
  PipeModeHarness read(PipeTestMode::CALLBACK), write(PipeTestMode::CALLBACK);

  for (size_t iter = 0; iter < MIXED_STRESS_ITERATIONS; ++iter)
  {
    const size_t size = 1 + (iter % 31);
    std::vector<uint8_t> tx(size), rx(size, 0x44);
    FillPattern(tx, static_cast<uint8_t>(0x40 + iter));
    read.Reset();
    write.Reset();
    if ((iter & 1u) == 0)
    {
      TEST_ASSERT(r(RawData{rx.data(), size}, read.cb).Ok());
      read.ExpectPending();
      ExpectPipeCall(write, w(ConstRawData{tx.data(), size}, write.cb), ErrorCode::OK);
      read.ExpectFinal(ErrorCode::OK);
    }
    else
    {
      ExpectPipeCall(write, w(ConstRawData{tx.data(), size}, write.cb), ErrorCode::OK);
      ExpectPipeCall(read, r(RawData{rx.data(), size}, read.cb).SubmitResult(),
                     ErrorCode::OK);
    }
    TEST_ASSERT(std::memcmp(rx.data(), tx.data(), size) == 0 && r.Size() == 0 &&
                w.Size() == 0);
  }

  PipeModeHarness bwrite(PipeTestMode::BLOCK);
  auto tmo = std::chrono::milliseconds(PIPE_ASYNC_TIMEOUT_MS);
  auto sync_read = MakeSync(r, tmo);
  auto sync_write = MakeSync(w, tmo);
  for (size_t iter = 0; iter < BLOCK_STRESS_ITERATIONS; ++iter)
  {
    const size_t size = 1 + (iter % 15);
    std::vector<uint8_t> tx(size), rx(size, 0x88);
    FillPattern(tx, static_cast<uint8_t>(0x90 + iter));
    bwrite.Reset();
    if ((iter & 1u) == 0)
    {
      Semaphore done;
      DelayedPipeWriteContext ctx{&w, &bwrite,           tx.data(), size,
                                  5,  ErrorCode::FAILED, &done};
      Thread writer;
      StartDelayedPipeWriter(writer, ctx, "pipe_block_async");
      TEST_ASSERT(sync_read(RawData{rx.data(), size}) == ErrorCode::OK &&
                  done.Wait(PIPE_ASYNC_TIMEOUT_MS) == ErrorCode::OK &&
                  writer.Join() == ErrorCode::OK);
      ExpectPipeCall(bwrite, ctx.result, ErrorCode::OK);
    }
    else
    {
      TEST_ASSERT(sync_write(ConstRawData{tx.data(), size}) == ErrorCode::OK &&
                  sync_read(RawData{rx.data(), size}) == ErrorCode::OK);
    }
    TEST_ASSERT(std::memcmp(rx.data(), tx.data(), size) == 0 && r.Size() == 0 &&
                w.Size() == 0);
  }
}
}  // namespace

void test_pipe()
{
  for (auto mode : PIPE_ASYNC_MODES)
  {
    VerifyZeroModes(mode);
  }
  TestPipeChunkedAndStream();
  uint8_t seed = 0x21;
  for (auto rm : PIPE_ASYNC_MODES)
  {
    for (auto wm : PIPE_ASYNC_MODES)
    {
      VerifyPipeTransfer(true, rm, wm, 7, seed++);
      VerifyPipeTransfer(false, wm, rm, 7, seed++);
      VerifyPipeTransfer(true, rm, wm, 1, 0x61);
      VerifyPipeTransfer(false, wm, rm, PIPE_CAPACITY, 0x91);
    }
  }
  TestPipeStress();
}
