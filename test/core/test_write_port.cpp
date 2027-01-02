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
#include <tuple>
#include <utility>
#include <vector>

#include "libxr_rw.hpp"
#include "rw_test_common.hpp"
#include "test_assert.hpp"

namespace
{
void PopWriteFront(LibXR::WritePort& w, uint8_t* sink)
{
  auto queue = w.GetWriteQueue(false);
  TEST_ASSERT(!queue.Empty());
  queue.PopAll(sink);
}

void FailWriteFront(LibXR::WritePort& w, LibXR::ErrorCode ec)
{
  auto queue = w.GetWriteQueue(false);
  TEST_ASSERT(!queue.Empty());
  queue.FailFront(ec);
}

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
    TEST_ASSERT(MakeSync(w, std::chrono::milliseconds(write.timeout_ms))(
                    ConstRawData{tx.data(), tx.size()}) == result);
    ExpectWaitOk(done);
    JoinThreadIfNeeded(finisher);
    TEST_ASSERT(w.Size() == 0);
    return;
  }

  TEST_ASSERT(w(ConstRawData{tx.data(), tx.size()}, write.callback) == ErrorCode::OK);
  if (result == ErrorCode::OK)
  {
    static uint8_t sink[16];
    PopWriteFront(w, sink);
  }
  else
  {
    FailWriteFront(w, result);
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

  static const uint8_t tx1[] = {1, 2, 3}, tx2[] = {4, 5, 6}, tx3[] = {7, 8, 9};
  auto sync_write = MakeSync(w, std::chrono::milliseconds(0));
  TEST_ASSERT(
      sync_write(ConstRawData{tx1, sizeof(tx1)}) == ErrorCode::TIMEOUT &&
      sync_write.WithTimeout(std::chrono::milliseconds(-1),
                             ConstRawData{tx3, sizeof(tx3)}) == ErrorCode::ARG_ERR &&
      sync_write.WithTimeout(std::chrono::milliseconds(UINT32_MAX),
                             ConstRawData{tx3, sizeof(tx3)}) == ErrorCode::ARG_ERR &&
      w.Size() == sizeof(tx1));

  uint8_t sink[8] = {};
  PopWriteFront(w, sink);
  TEST_ASSERT(sync_write(ConstRawData{tx2, sizeof(tx2)}) == ErrorCode::TIMEOUT);
  PopWriteFront(w, sink);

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
  using namespace LibXR;
  WritePort w(2, 16);
  w = PendingWriteFun;
  static const uint8_t tx1[] = {0x5A}, tx2[] = {0x7C};
  auto sync_write = MakeSync(w, std::chrono::milliseconds(100));

  for (auto [ec, tx, name] : {std::tuple{ErrorCode::FAILED, tx1, "wr_finish"},
                              std::tuple{ErrorCode::OK, tx2, "wr_stale2"}})
  {
    Semaphore done;
    Thread finisher;
    StartWriteFinisher(finisher, w, done, ec, name);
    TEST_ASSERT(sync_write(ConstRawData{tx, 1}) == ec);
    ExpectWaitOk(done, SHORT_WAIT_MS);
    JoinThreadIfNeeded(finisher);
  }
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
  using namespace LibXR;
  // Verify SyncOrderedCore across detached A -> B -> C, zero-length bypass, and FULL
  WritePort w(4, 32);
  w = PendingWriteFun;
  auto sync_write = MakeSync(w, std::chrono::milliseconds(0));

  static const uint8_t req_a[] = {0x11}, req_b[] = {0x22}, req_c[] = {0x33},
                       req_d[] = {0x44}, oversized[33] = {0x55}, req_f[] = {0x66};
  TEST_ASSERT(sync_write(ConstRawData{req_a, 1}) == ErrorCode::TIMEOUT &&
              sync_write(ConstRawData{req_b, 1}) == ErrorCode::TIMEOUT);
  FailWriteFront(w, ErrorCode::FAILED);
  TEST_ASSERT(sync_write(ConstRawData{nullptr, 0}) == ErrorCode::OK);

  Semaphore c_done;
  OrderedWaitCtx c_ctx{&sync_write, req_c, sizeof(req_c), ErrorCode::TIMEOUT, &c_done};
  Thread c_thread;
  c_thread.Create<OrderedWaitCtx*>(&c_ctx, RunOrderedWait, "wr_fifo_c", 1024,
                                   Thread::Priority::MEDIUM);
  Thread::Sleep(10);
  FailWriteFront(w, ErrorCode::ABORTED);
  Thread::Sleep(10);
  TEST_ASSERT(c_done.Value() == 0);

  uint8_t sink[32] = {};
  PopWriteFront(w, sink);
  ExpectWaitOk(c_done, ASYNC_TIMEOUT_MS);
  JoinThreadIfNeeded(c_thread);
  TEST_ASSERT(c_ctx.result == ErrorCode::OK && w.Size() == 0);

  TEST_ASSERT(sync_write(ConstRawData{req_d, 1}) == ErrorCode::TIMEOUT &&
              sync_write.WithTimeout(std::chrono::milliseconds(ASYNC_TIMEOUT_MS),
                                     ConstRawData{oversized, sizeof(oversized)}) ==
                  ErrorCode::FULL);
  FailWriteFront(w, ErrorCode::FAILED);

  Semaphore f_done;
  Thread f_worker;
  StartWriteFinisher(f_worker, w, f_done, ErrorCode::OK, "wr_fifo_f");
  TEST_ASSERT(sync_write.WithTimeout(std::chrono::milliseconds(ASYNC_TIMEOUT_MS),
                                     ConstRawData{req_f, 1}) == ErrorCode::OK);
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
    while (ctx.stage->load(std::memory_order_acquire) != iter + 1U)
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
        if (!queue.Empty())
        {
          queue.PopAll(sink);
          break;
        }
        Thread::Yield();
      }
    }
    ctx.round_done->Post();
  }
}

void test_rw_write_port_detached_retirement_race()
{
  using namespace LibXR;
  WritePort w(2, 16);
  w = PendingWriteFun;
  static const uint8_t detached_tx[] = {0x11},
                       follow_up_tx[15] = {1, 2,  3,  4,  5,  6,  7, 8,
                                           9, 10, 11, 12, 13, 14, 15};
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
    TEST_ASSERT(ec == ErrorCode::OK);
    ExpectWaitOk(round_done, ASYNC_TIMEOUT_MS);
    TEST_ASSERT(w.Size() == 0);
  }
  JoinThreadIfNeeded(consumer);
}

void test_rw_write_port_inline_callback_submits_followup()
{
  using namespace LibXR;
  WritePort admission(0, 16);
  admission = [](WritePort&, bool) {};
  struct FollowupCtx
  {
    WritePort* port;
    uint32_t first_calls = 0U, second_calls = 0U;
    Callback<ErrorCode> second_cb{};
  } ctx{&admission};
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
  TEST_ASSERT(admission(ConstRawData{tx, sizeof(tx)}, first_cb) == ErrorCode::OK &&
              ctx.first_calls == 1U && ctx.second_calls == 1U &&
              admission.Size() == sizeof(tx) + 1U);
}

void test_rw_write_port_is_partially_consumed()
{
  using namespace LibXR;

  WritePort w(2, 16);
  w = PendingWriteFun;

  {
    auto queue = w.GetWriteQueue(false);
    TEST_ASSERT(queue.Empty());
    TEST_ASSERT(!queue.IsPartiallyConsumed());
  }

  const uint8_t first[6] = {1, 2, 3, 4, 5, 6};
  const uint8_t second[4] = {7, 8, 9, 10};
  TEST_ASSERT(w(ConstRawData{first, sizeof(first)}) == ErrorCode::OK);
  TEST_ASSERT(w(ConstRawData{second, sizeof(second)}) == ErrorCode::OK);

  {
    auto queue = w.GetWriteQueue(false);
    TEST_ASSERT(!queue.Empty());
    TEST_ASSERT(!queue.IsPartiallyConsumed());
    const size_t taken = queue.PopWithWriter(
        4U, [](const uint8_t*, size_t a, const uint8_t*, size_t b) { return a + b; });
    TEST_ASSERT(taken == 4U);
    TEST_ASSERT(queue.IsPartiallyConsumed());
  }

  {
    auto queue = w.GetWriteQueue(false);
    TEST_ASSERT(!queue.Empty());
    TEST_ASSERT(queue.IsPartiallyConsumed());
    queue.FailFront(ErrorCode::FAILED);
  }

  {
    auto queue = w.GetWriteQueue(false);
    TEST_ASSERT(!queue.Empty());
    TEST_ASSERT(!queue.IsPartiallyConsumed());
    uint8_t sink[4] = {};
    queue.PopAll(sink);
    TEST_ASSERT(!queue.IsPartiallyConsumed());
  }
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
  TEST_ASSERT(!first.empty() &&
              pending(ConstRawData{first.data(), first.size()}) == ErrorCode::OK &&
              pending(ConstRawData{second, sizeof(second)}) == ErrorCode::FULL);
  uint8_t sink[4];
  PopWriteFront(pending, sink);

  uint8_t byte = 0;
  WritePort unconfigured(2, 1);
  TEST_ASSERT(unconfigured(ConstRawData{&byte, 1}) == ErrorCode::NOT_SUPPORT);
  WritePort disabled_queued(5, 0), disabled_zero(0, 0);
  for (WritePort* disabled : {&disabled_queued, &disabled_zero})
  {
    TEST_ASSERT(!disabled->Writable() && disabled->Capacity() == 0U &&
                disabled->EmptySize() == 0U && disabled->Size() == 0U);
    *disabled = PendingWriteFun;
    uint32_t zero_cb_calls = 0U;
    auto zero_cb = Callback<ErrorCode>::Create(
        [](bool, uint32_t* count, ErrorCode) { ++(*count); }, &zero_cb_calls);
    TEST_ASSERT(!disabled->Writable() &&
                (*disabled)(ConstRawData{&byte, 1}) == ErrorCode::NOT_SUPPORT &&
                (*disabled)(ConstRawData{nullptr, 0}, zero_cb) ==
                    ErrorCode::NOT_SUPPORT &&
                zero_cb_calls == 0U && disabled->GetWriteQueue(false).Empty() &&
                disabled->GetWriteQueue(false).AvailableSize() == 0U &&
                WritePort::Stream(*disabled).Acquire() == ErrorCode::NOT_SUPPORT);
  }
  WritePort full(2, 1);
  full = PendingWriteFun;
  const uint8_t pair[2] = {0x55, 0x66};
  TEST_ASSERT(full(ConstRawData{pair, sizeof(pair)}) == ErrorCode::FULL &&
              full.Size() == 0);

  test_rw_block_write_timeout_detaches_waiter();
  test_rw_write_port_block_pending_result_propagates();
  test_rw_write_port_sync_ordered_fifo_detach_retirement();
  test_rw_write_port_detached_retirement_race();
  test_rw_write_port_inline_callback_submits_followup();
  test_rw_write_port_is_partially_consumed();
}
