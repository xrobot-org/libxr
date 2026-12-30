/**
 * @file test_write_port.cpp
 * @brief 检查 WritePort 的容量限制、异步回调和 MakeSync FIFO 超时脱离。 /
 * Tests WritePort capacity limits, async callbacks, and MakeSync FIFO detach-on-timeout.
 *
 * 区分入队与后端完成，并检查 FIFO 有序超时脱离、FULL 回滚、零长度旁路和并发退队。
 * Distinguishes admission from completion and checks ordered timeout detach, FULL
 * rollback, zero-length bypass, and concurrent retirement.
 */

#include <chrono>
#include <utility>

#include "core/rw/rw_port_test_common.hpp"
#include "test_assert.hpp"

namespace
{
void VerifyPendingWriteMode(TestMode mode, LibXR::ErrorCode result)
{
  // Admission is not completion; consume or fail the front request before checking
  // result.
  using namespace LibXR;

  WritePort w(2, 16);
  w = PendingWriteFun;

  std::vector<uint8_t> tx = {0x31, 0x41, 0x59, 0x26};
  WriteHarness write(mode);

  if (mode == TestMode::BLOCK)
  {
    Semaphore done;
    Thread finisher;
    StartWriteFinisher(finisher, w, done, result, "wr_finish");

    auto sync_write = MakeSync(w, std::chrono::milliseconds(write.timeout_ms));
    const ErrorCode block_result = sync_write(ConstRawData{tx.data(), tx.size()});
    TEST_ASSERT(block_result == result);

    ExpectWaitOk(done);
    JoinThreadIfNeeded(finisher);
    TEST_ASSERT(w.Size() == 0);
    return;
  }

  const ErrorCode call_result = w(ConstRawData{tx.data(), tx.size()}, write.callback);
  TEST_ASSERT(call_result == ErrorCode::OK);

  {
    auto queue = w.GetWriteQueue(false);
    TEST_ASSERT(!queue.Empty());
    if (result == ErrorCode::OK)
    {
      static uint8_t sink[16];
      TEST_ASSERT(queue.AvailableSize() <= sizeof(sink));
      queue.PopAll(sink);
    }
    else
    {
      queue.FailFront(result);
    }
  }
  if (mode != TestMode::NONE)
  {
    write.ExpectFinal(result);
  }
  TEST_ASSERT(w.Size() == 0);
}

void test_rw_block_write_timeout_detaches_waiter()
{
  // Consume each request after timeout; late completion must not affect the next write.
  using namespace LibXR;

  WritePort w(2, 64);
  w = PendingWriteFun;

  static const uint8_t tx1[] = {1, 2, 3};
  static const uint8_t tx2[] = {4, 5, 6};
  static const uint8_t tx3[] = {7, 8, 9};

  auto sync_write = MakeSync(w, std::chrono::milliseconds(0));
  TEST_ASSERT(sync_write(ConstRawData{tx1, sizeof(tx1)}) == ErrorCode::TIMEOUT);

  // Invalid timeouts must return ARG_ERR before enqueuing any bytes.
  TEST_ASSERT(sync_write.WithTimeout(std::chrono::milliseconds(-1),
                                     ConstRawData{tx3, sizeof(tx3)}) ==
              ErrorCode::ARG_ERR);
  TEST_ASSERT(sync_write.WithTimeout(std::chrono::milliseconds(UINT32_MAX),
                                     ConstRawData{tx3, sizeof(tx3)}) ==
              ErrorCode::ARG_ERR);
  TEST_ASSERT(w.Size() == sizeof(tx1));

  static uint8_t sink1[sizeof(tx1)] = {};
  {
    auto queue = w.GetWriteQueue(false);
    TEST_ASSERT(!queue.Empty());
    queue.PopAll(sink1);
  }

  TEST_ASSERT(sync_write(ConstRawData{tx2, sizeof(tx2)}) == ErrorCode::TIMEOUT);

  static uint8_t sink2[sizeof(tx2)] = {};
  {
    auto queue = w.GetWriteQueue(false);
    TEST_ASSERT(!queue.Empty());
    queue.PopAll(sink2);
  }

  // Subsequent normal write must observe its own completion result.
  Semaphore done;
  Thread finisher;
  StartWriteFinisher(finisher, w, done, ErrorCode::FAILED, "wr_after_to");
  TEST_ASSERT(sync_write.WithTimeout(std::chrono::milliseconds(ASYNC_TIMEOUT_MS),
                                     ConstRawData{tx3, sizeof(tx3)}) ==
              ErrorCode::FAILED);
  ExpectWaitOk(done, SHORT_WAIT_MS);
  JoinThreadIfNeeded(finisher);
  TEST_ASSERT(w.Size() == 0);
}

void test_rw_write_port_block_pending_result_propagates()
{
  // A blocking write must return the error supplied by the backend completion worker.
  using namespace LibXR;

  WritePort w(2, 16);
  w = PendingWriteFun;

  static const uint8_t tx[] = {0x5A};
  auto sync_write = MakeSync(w, std::chrono::milliseconds(100));
  Semaphore done;
  Thread finisher;
  StartWriteFinisher(finisher, w, done, ErrorCode::FAILED, "wr_finish");

  TEST_ASSERT(sync_write(ConstRawData{tx, sizeof(tx)}) == ErrorCode::FAILED);
  ExpectWaitOk(done, SHORT_WAIT_MS);
  JoinThreadIfNeeded(finisher);
}

void test_rw_write_port_block_reused_waiter_discards_stale_signal()
{
  // Reuse one MakeSync writer for failure then success; the second must return OK.
  using namespace LibXR;

  WritePort w(2, 16);
  w = PendingWriteFun;

  static const uint8_t tx1[] = {0x6B};
  static const uint8_t tx2[] = {0x7C};
  auto sync_write = MakeSync(w, std::chrono::milliseconds(100));

  Semaphore done1;
  Thread finisher1;
  StartWriteFinisher(finisher1, w, done1, ErrorCode::FAILED, "wr_stale1");
  TEST_ASSERT(sync_write(ConstRawData{tx1, sizeof(tx1)}) == ErrorCode::FAILED);
  ExpectWaitOk(done1, SHORT_WAIT_MS);
  JoinThreadIfNeeded(finisher1);

  Semaphore done2;
  Thread finisher2;
  StartWriteFinisher(finisher2, w, done2, ErrorCode::OK, "wr_stale2");
  TEST_ASSERT(sync_write(ConstRawData{tx2, sizeof(tx2)}) == ErrorCode::OK);
  ExpectWaitOk(done2, SHORT_WAIT_MS);
  JoinThreadIfNeeded(finisher2);
}

struct OrderedWaitCtx
{
  decltype(LibXR::MakeSync(std::declval<LibXR::WritePort&>(),
                           std::chrono::milliseconds(0)))* sync_write;
  const uint8_t* data;
  size_t size;
  LibXR::ErrorCode result;
  LibXR::Semaphore* done;
};

void RunOrderedWait(OrderedWaitCtx* ctx)
{
  ctx->result = (*ctx->sync_write)
                    .WithTimeout(std::chrono::milliseconds(ASYNC_TIMEOUT_MS),
                                 LibXR::ConstRawData{ctx->data, ctx->size});
  ctx->done->Post();
}

void test_rw_write_port_sync_ordered_fifo_detach_retirement()
{
  // Verify SyncOrderedCore across detached A -> B -> C, zero-length bypass, and FULL
  // rollback.
  using namespace LibXR;

  WritePort w(4, 32);
  w = PendingWriteFun;
  auto sync_write = MakeSync(w, std::chrono::milliseconds(0));

  static const uint8_t req_a[] = {0x11};
  static const uint8_t req_b[] = {0x22};
  static const uint8_t req_c[] = {0x33};
  static const uint8_t req_d[] = {0x44};
  static const uint8_t oversized[33] = {0x55};
  static const uint8_t req_f[] = {0x66};

  // 1) Detach A and B, retire A (FAILED), zero-byte bypass must succeed without touching
  // count.
  TEST_ASSERT(sync_write(ConstRawData{req_a, sizeof(req_a)}) == ErrorCode::TIMEOUT);
  TEST_ASSERT(sync_write(ConstRawData{req_b, sizeof(req_b)}) == ErrorCode::TIMEOUT);

  {
    auto queue = w.GetWriteQueue(false);
    TEST_ASSERT(!queue.Empty());
    queue.FailFront(ErrorCode::FAILED);
  }

  TEST_ASSERT(sync_write(ConstRawData{nullptr, 0}) == ErrorCode::OK);

  // 2) Wait for C while B is still queued; retiring B (ABORTED) must not wake C.
  Semaphore c_done;
  OrderedWaitCtx c_ctx{&sync_write, req_c, sizeof(req_c), ErrorCode::TIMEOUT, &c_done};
  Thread c_thread;
  c_thread.Create<OrderedWaitCtx*>(&c_ctx, RunOrderedWait, "wr_fifo_c", 1024,
                                   Thread::Priority::MEDIUM);

  Thread::Sleep(10);
  {
    auto queue = w.GetWriteQueue(false);
    TEST_ASSERT(!queue.Empty());
    queue.FailFront(ErrorCode::ABORTED);
  }

  Thread::Sleep(10);
  TEST_ASSERT(c_done.Value() == 0);

  uint8_t sink[32] = {};
  {
    auto queue = w.GetWriteQueue(false);
    TEST_ASSERT(!queue.Empty());
    queue.PopAll(sink);
  }

  ExpectWaitOk(c_done, ASYNC_TIMEOUT_MS);
  JoinThreadIfNeeded(c_thread);
  TEST_ASSERT(c_ctx.result == ErrorCode::OK);
  TEST_ASSERT(w.Size() == 0);

  // 3) FULL rollback while D is detached must leave pending count accurate.
  TEST_ASSERT(sync_write(ConstRawData{req_d, sizeof(req_d)}) == ErrorCode::TIMEOUT);
  TEST_ASSERT(sync_write.WithTimeout(std::chrono::milliseconds(ASYNC_TIMEOUT_MS),
                                     ConstRawData{oversized, sizeof(oversized)}) ==
              ErrorCode::FULL);

  {
    auto queue = w.GetWriteQueue(false);
    TEST_ASSERT(!queue.Empty());
    queue.FailFront(ErrorCode::FAILED);
  }

  Semaphore f_done;
  Thread f_worker;
  StartWriteFinisher(f_worker, w, f_done, ErrorCode::OK, "wr_fifo_f");
  TEST_ASSERT(sync_write.WithTimeout(std::chrono::milliseconds(ASYNC_TIMEOUT_MS),
                                     ConstRawData{req_f, sizeof(req_f)}) ==
              ErrorCode::OK);
  ExpectWaitOk(f_done, SHORT_WAIT_MS);
  JoinThreadIfNeeded(f_worker);
  TEST_ASSERT(w.Size() == 0);
}

struct RetirementRaceContext
{
  LibXR::WritePort* port;
  std::atomic<uint32_t>* stage;
  LibXR::Semaphore* round_done;
  uint32_t iterations;
};

void RunRetirementRaceConsumer(RetirementRaceContext ctx)
{
  using namespace LibXR;

  uint8_t sink[16];
  for (uint32_t iter = 0; iter < ctx.iterations; ++iter)
  {
    const uint32_t target = iter + 1U;
    while (ctx.stage->load(std::memory_order_acquire) != target)
    {
      Thread::Yield();
    }

    if ((iter & 1U) != 0U)
    {
      Thread::Yield();
    }

    for (uint8_t step = 0; step < 2U; ++step)
    {
      for (;;)
      {
        auto queue = ctx.port->GetWriteQueue(false);
        if (queue.Empty())
        {
          Thread::Yield();
          continue;
        }
        TEST_ASSERT(queue.AvailableSize() <= sizeof(sink));
        queue.PopAll(sink);
        break;
      }
    }

    ctx.round_done->Post();
  }
}

void test_rw_write_port_detached_retirement_race()
{
  // Racing backend retirement of a timed-out write against a follow-up MakeSync write
  // must never return BUSY and must always report the follow-up write's completion.
  using namespace LibXR;

  WritePort w(2, 16);
  w = PendingWriteFun;

  static const uint8_t detached_tx[] = {0x11};
  static const uint8_t follow_up_tx[15] = {
      0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08,
      0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F,
  };

  constexpr uint32_t ITERATIONS = 128U;
  std::atomic<uint32_t> stage{0U};
  Semaphore round_done;
  Thread consumer;
  consumer.Create(RetirementRaceContext{&w, &stage, &round_done, ITERATIONS},
                  RunRetirementRaceConsumer, "wr_retire_race", 1024,
                  Thread::Priority::MEDIUM);

  auto sync_write = MakeSync(w, std::chrono::milliseconds(0));
  for (uint32_t iter = 0; iter < ITERATIONS; ++iter)
  {
    TEST_ASSERT(sync_write(ConstRawData{detached_tx, sizeof(detached_tx)}) ==
                ErrorCode::TIMEOUT);

    stage.store(iter + 1U, std::memory_order_release);
    if ((iter % 3U) == 1U)
    {
      Thread::Yield();
    }

    const size_t follow_up_size = (iter % 4U == 0U) ? sizeof(follow_up_tx) : 4U;
    const ErrorCode ec =
        sync_write.WithTimeout(std::chrono::milliseconds(ASYNC_TIMEOUT_MS),
                               ConstRawData{follow_up_tx, follow_up_size});
    TEST_ASSERT(ec != ErrorCode::BUSY);
    TEST_ASSERT(ec == ErrorCode::OK);

    ExpectWaitOk(round_done, ASYNC_TIMEOUT_MS);
    TEST_ASSERT(w.Size() == 0);
  }

  JoinThreadIfNeeded(consumer);
}

void test_rw_write_port_inline_callback_submits_followup()
{
  // Inline completion callbacks must run after releasing producer access so a follow-up
  // write submitted inside the callback succeeds without returning BUSY.
  using namespace LibXR;

  WritePort admission(0, 16);
  admission = [](WritePort&, bool) {};

  struct FollowupCtx
  {
    WritePort* port;
    uint32_t first_calls = 0U;
    uint32_t second_calls = 0U;
    Callback<ErrorCode> second_cb{};
  };

  FollowupCtx ctx{&admission};
  ctx.second_cb = Callback<ErrorCode>::Create(
      [](bool, FollowupCtx* c, ErrorCode ec)
      {
        TEST_ASSERT(ec == ErrorCode::OK);
        c->second_calls++;
      },
      &ctx);

  auto first_cb = Callback<ErrorCode>::Create(
      [](bool, FollowupCtx* c, ErrorCode ec)
      {
        TEST_ASSERT(ec == ErrorCode::OK);
        c->first_calls++;
        static const uint8_t next[] = {0xDD};
        TEST_ASSERT((*c->port)(ConstRawData{next, sizeof(next)}, c->second_cb) ==
                    ErrorCode::OK);
      },
      &ctx);

  static const uint8_t tx[] = {0xAA, 0xBB, 0xCC};
  TEST_ASSERT(admission(ConstRawData{tx, sizeof(tx)}, first_cb) == ErrorCode::OK);
  TEST_ASSERT(ctx.first_calls == 1U);
  TEST_ASSERT(ctx.second_calls == 1U);
  TEST_ASSERT(admission.Size() == sizeof(tx) + 1U);
}
}  // namespace

void test_write_port()
{
  using namespace LibXR;

  for (auto mode : ALL_MODES)
  {
    VerifyPendingWriteMode(mode, ErrorCode::FAILED);
  }

  WritePort pending(1, 4);
  pending = PendingWriteFun;
  const uint8_t second[] = {5};
  std::vector<uint8_t> first(pending.EmptySize(), 0x3C);
  TEST_ASSERT(!first.empty());
  TEST_ASSERT(pending(ConstRawData{first.data(), first.size()}) == ErrorCode::OK);
  TEST_ASSERT(pending(ConstRawData{second, sizeof(second)}) == ErrorCode::FULL);
  {
    auto queue = pending.GetWriteQueue(false);
    TEST_ASSERT(!queue.Empty());
    static uint8_t sink[4];
    queue.PopAll(sink);
  }

  uint8_t byte = 0;
  WritePort unconfigured(2, 1);
  TEST_ASSERT(unconfigured(ConstRawData{&byte, 1}) == ErrorCode::NOT_SUPPORT);
  WritePort disabled_queued(5, 0);
  WritePort disabled_zero(0, 0);
  for (WritePort* disabled : {&disabled_queued, &disabled_zero})
  {
    TEST_ASSERT(!disabled->Writable());
    TEST_ASSERT(disabled->Capacity() == 0U);
    TEST_ASSERT(disabled->EmptySize() == 0U);
    TEST_ASSERT(disabled->Size() == 0U);
    *disabled = PendingWriteFun;
    TEST_ASSERT(!disabled->Writable());
    TEST_ASSERT((*disabled)(ConstRawData{&byte, 1}) == ErrorCode::NOT_SUPPORT);
    uint32_t zero_cb_calls = 0U;
    auto zero_cb = Callback<ErrorCode>::Create(
        [](bool, uint32_t* count, ErrorCode) { ++(*count); }, &zero_cb_calls);
    TEST_ASSERT((*disabled)(ConstRawData{nullptr, 0}, zero_cb) == ErrorCode::NOT_SUPPORT);
    TEST_ASSERT(zero_cb_calls == 0U);
    {
      auto queue = disabled->GetWriteQueue(false);
      TEST_ASSERT(queue.Empty());
      TEST_ASSERT(queue.AvailableSize() == 0U);
    }
    WritePort::Stream disabled_stream(*disabled);
    TEST_ASSERT(disabled_stream.Acquire() == ErrorCode::NOT_SUPPORT);
  }
  WritePort full(2, 1);
  full = PendingWriteFun;
  const uint8_t pair[2] = {0x55, 0x66};
  TEST_ASSERT(full(ConstRawData{pair, sizeof(pair)}) == ErrorCode::FULL);
  TEST_ASSERT(full.Size() == 0);

  test_rw_block_write_timeout_detaches_waiter();
  test_rw_write_port_block_pending_result_propagates();
  test_rw_write_port_block_reused_waiter_discards_stale_signal();
  test_rw_write_port_sync_ordered_fifo_detach_retirement();
  test_rw_write_port_detached_retirement_race();
  test_rw_write_port_inline_callback_submits_followup();
}
