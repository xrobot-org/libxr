/**
 * @file test_read_port.cpp
 * @brief 检查 ReadPort 的异步提交、PENDING 代次取消、清空和 MakeSync 超时。 /
 * Tests ReadPort async admission, PENDING-only ticket cancel, clearing, and MakeSync
 * timeouts.
 *
 * 检查零长度读取不消费数据、取消原因区分、代次票据防误取消以及超时后的缓冲区保护。
 * Checks non-consuming zero-length reads, cancel reasons, generation tickets, and timeout
 * safety.
 */

#include <chrono>
#include <cstring>
#include <vector>

#include "core/rw/rw_thread_test_common.hpp"
#include "test_assert.hpp"

namespace
{
// Count space-available notifications, not bytes consumed.
struct TrackingReadPort : LibXR::ReadPort
{
  using LibXR::ReadPort::ReadPort;
  void OnReadQueueSpaceAvailable(bool) override { dequeue_count++; }

  uint32_t dequeue_count = 0;
};

void VerifyPendingReadMode(TestMode mode)
{
  // Submit the read before supplying data; async OK only admits the request.
  using namespace LibXR;

  ReadPort r(16);

  std::vector<uint8_t> tx = {0x42, 0x73, 0x8A, 0xC1};
  std::vector<uint8_t> rx(4, 0x7A);
  ReadHarness read(mode);

  if (mode == TestMode::BLOCK)
  {
    Semaphore done;
    Thread finisher;
    StartReadQueueCompleter(finisher, r, done, tx.data(), tx.size(), "rd_queue");

    auto sync_read = MakeSync(r, std::chrono::milliseconds(read.timeout_ms));
    const ErrorCode block_result = sync_read(RawData{rx.data(), rx.size()});
    TEST_ASSERT(block_result == ErrorCode::OK);

    ExpectWaitOk(done);
    JoinThreadIfNeeded(finisher);
    TEST_ASSERT(std::memcmp(rx.data(), tx.data(), tx.size()) == 0);
    return;
  }

  const AsyncRequest req = r(RawData{rx.data(), rx.size()}, read.callback);
  TEST_ASSERT(req.Ok());
  TEST_ASSERT(req.SubmitResult() == ErrorCode::OK);
  read.ExpectPendingSubmitted();

  {
    auto queue = r.GetReadQueue(false);
    TEST_ASSERT(queue.PushBatch(tx.data(), tx.size()) == ErrorCode::OK);
    queue.Publish();
  }
  if (mode != TestMode::NONE)
  {
    read.ExpectFinal(ErrorCode::OK);
  }
  TEST_ASSERT(std::memcmp(rx.data(), tx.data(), tx.size()) == 0);
}

void test_rw_read_port_clear_queued_data_clears_idle_queue()
{
  // With no pending read, ClearQueuedData discards queued data and notifies space.
  using namespace LibXR;

  TrackingReadPort r(16);

  static const uint8_t tx[] = {0x21, 0x43, 0x65, 0x87};
  {
    auto queue = r.GetReadQueue(false);
    TEST_ASSERT(queue.PushBatch(tx, sizeof(tx)) == ErrorCode::OK);
    queue.Publish();
  }
  TEST_ASSERT(r.Size() == sizeof(tx));

  TEST_ASSERT(r.ClearQueuedData() == ErrorCode::OK);
  TEST_ASSERT(r.Size() == 0);
  TEST_ASSERT(r.dequeue_count == 1);
}

void test_rw_read_port_clear_queued_data_busy_pending_read()
{
  // Queue one byte for a two-byte read; ClearQueuedData must return BUSY and preserve
  // both.
  using namespace LibXR;

  TrackingReadPort r(16);
  uint8_t queued = 0x5A;
  {
    auto queue = r.GetReadQueue(false);
    TEST_ASSERT(queue.PushBatch(&queued, 1) == ErrorCode::OK);
    queue.Publish();
  }

  uint8_t rx[2] = {0xA1, 0xA2};
  ReadHarness read(TestMode::CALLBACK);
  const AsyncRequest req = r(RawData{rx, sizeof(rx)}, read.callback);
  TEST_ASSERT(req.Ok());
  read.ExpectPendingSubmitted();

  TEST_ASSERT(r.ClearQueuedData() == ErrorCode::BUSY);
  TEST_ASSERT(r.Size() == 1);
  TEST_ASSERT(r.dequeue_count == 0);

  const uint8_t completed = 0x6B;
  {
    auto queue = r.GetReadQueue(false);
    TEST_ASSERT(queue.PushBatch(&completed, 1) == ErrorCode::OK);
    queue.Publish();
  }
  read.ExpectFinal(ErrorCode::OK);
  TEST_ASSERT(r.Size() == 0);
}

void test_rw_block_read_timeout_detaches_pending()
{
  // Supply data after MakeSync read times out; its buffer must remain untouched.
  using namespace LibXR;

  Pipe pipe(64);
  ReadPort& r = pipe.GetReadPort();
  WritePort& w = pipe.GetWritePort();

  uint8_t timed_out_rx[4] = {0xA1, 0xA2, 0xA3, 0xA4};
  auto sync_read = MakeSync(r, std::chrono::milliseconds(0));

  ErrorCode ec = sync_read(RawData{timed_out_rx, sizeof(timed_out_rx)});
  TEST_ASSERT(ec == ErrorCode::TIMEOUT);

  static const uint8_t stale_expect[] = {0xA1, 0xA2, 0xA3, 0xA4};
  TEST_ASSERT(std::memcmp(timed_out_rx, stale_expect, sizeof(stale_expect)) == 0);

  // Invalid timeouts must return ARG_ERR before touching the port.
  TEST_ASSERT(sync_read.WithTimeout(std::chrono::milliseconds(-1),
                                    RawData{timed_out_rx, sizeof(timed_out_rx)}) ==
              ErrorCode::ARG_ERR);
  TEST_ASSERT(sync_read.WithTimeout(std::chrono::milliseconds(UINT32_MAX),
                                    RawData{timed_out_rx, sizeof(timed_out_rx)}) ==
              ErrorCode::ARG_ERR);

  static const uint8_t tx[] = {0x10, 0x20, 0x30, 0x40};
  ec = w(ConstRawData{tx, sizeof(tx)});
  TEST_ASSERT(ec == ErrorCode::OK);

  TEST_ASSERT(std::memcmp(timed_out_rx, stale_expect, sizeof(stale_expect)) == 0);

  uint8_t fresh_rx[sizeof(tx)] = {0};
  const AsyncRequest fresh_req = r(RawData{fresh_rx, sizeof(fresh_rx)});
  TEST_ASSERT(fresh_req.Ok());
  TEST_ASSERT(std::memcmp(fresh_rx, tx, sizeof(tx)) == 0);
}

void test_rw_zero_read_notifies_without_dequeue()
{
  // A zero-length read waits for data without consuming it; production may happen first.
  using namespace LibXR;

  for (auto mode : ALL_MODES)
  {
    TrackingReadPort r(16);

    uint8_t dummy = 0xA0;
    ReadHarness read(mode);
    Semaphore done;
    Thread finisher;

    static const uint8_t tx[] = {0x31, 0x32};
    StartReadQueueCompleter(finisher, r, done, tx, sizeof(tx), "rd_zero_ready");

    if (mode == TestMode::BLOCK)
    {
      auto sync_read = MakeSync(r, std::chrono::milliseconds(ASYNC_TIMEOUT_MS));
      TEST_ASSERT(sync_read(RawData{&dummy, 0}) == ErrorCode::OK);
    }
    else
    {
      const AsyncRequest req = r(RawData{&dummy, 0}, read.callback);
      TEST_ASSERT(req.Ok());
    }

    ExpectWaitOk(done, SHORT_WAIT_MS);
    JoinThreadIfNeeded(finisher);

    if (mode == TestMode::CALLBACK)
    {
      read.ExpectFinal(ErrorCode::OK);
    }

    TEST_ASSERT(dummy == 0xA0);
    TEST_ASSERT(r.dequeue_count == 0);
    TEST_ASSERT(r.Size() == sizeof(tx));

    uint8_t follow_up[sizeof(tx)] = {};
    const AsyncRequest follow_req = r(RawData{follow_up, sizeof(follow_up)});
    TEST_ASSERT(follow_req.Ok());
    TEST_ASSERT(std::memcmp(follow_up, tx, sizeof(tx)) == 0);
    TEST_ASSERT(r.dequeue_count == 1);
  }
}

void test_rw_read_port_block_queue_completion_copies_data()
{
  // On success the bytes are copied, with no stale notification left for the next read.
  using namespace LibXR;

  ReadPort r(16);

  static const uint8_t tx[] = {0x5A};
  uint8_t rx[sizeof(tx)] = {0};
  auto sync_read = MakeSync(r, std::chrono::milliseconds(100));
  Semaphore done;
  Thread finisher;
  StartReadQueueCompleter(finisher, r, done, tx, sizeof(tx), "rd_queue_block");

  TEST_ASSERT(sync_read(RawData{rx, sizeof(rx)}) == ErrorCode::OK);
  ExpectWaitOk(done, SHORT_WAIT_MS);
  JoinThreadIfNeeded(finisher);
  TEST_ASSERT(std::memcmp(rx, tx, sizeof(tx)) == 0);
  TEST_ASSERT(r.Size() == 0);

  // Follow-up 0ms read must time out rather than consume a leftover completion.
  TEST_ASSERT(sync_read.WithTimeout(std::chrono::milliseconds(0),
                                    RawData{rx, sizeof(rx)}) == ErrorCode::TIMEOUT);
}

void test_rw_read_port_cancel_reasons()
{
  // Verify ABORTED, TIMEOUT, bool-overload Cancel, and idempotent double Cancel.
  using namespace LibXR;

  ReadPort r(16);
  uint8_t rx[4] = {};

  {
    ReadHarness read(TestMode::CALLBACK);
    const AsyncRequest req = r(RawData{rx, sizeof(rx)}, read.callback);
    TEST_ASSERT(req.Ok());
    read.ExpectPendingSubmitted();

    req.Cancel(CancelReason::ABORTED);
    read.ExpectFinal(ErrorCode::ABORTED);

    // Double cancel must be a no-op.
    req.Cancel(CancelReason::TIMEOUT);
    TEST_ASSERT(read.probe.count.load(std::memory_order_acquire) == 1U);
    TEST_ASSERT(r.ClearQueuedData() == ErrorCode::OK);
  }

  {
    ReadHarness read(TestMode::CALLBACK);
    const AsyncRequest req = r(RawData{rx, sizeof(rx)}, read.callback);
    TEST_ASSERT(req.Ok());
    read.ExpectPendingSubmitted();

    req.Cancel(CancelReason::TIMEOUT);
    read.ExpectFinal(ErrorCode::TIMEOUT);

    req.Cancel(CancelReason::ABORTED);
    TEST_ASSERT(read.probe.count.load(std::memory_order_acquire) == 1U);
    TEST_ASSERT(r.ClearQueuedData() == ErrorCode::OK);
  }

  {
    ReadHarness read(TestMode::CALLBACK);
    const AsyncRequest req = r(RawData{rx, sizeof(rx)}, read.callback);
    TEST_ASSERT(req.Ok());
    req.Cancel(false);
    read.ExpectFinal(ErrorCode::ABORTED);
    TEST_ASSERT(r.ClearQueuedData() == ErrorCode::OK);
  }
}

void test_rw_read_port_pending_only_ticket_behavior()
{
  // Only PENDING reads receive a live generation ticket; inert, rejected,
  // inline-complete, and stale receipts must never cancel a subsequent live PENDING
  // request.
  using namespace LibXR;

  ReadPort r(16);
  uint8_t rx[4] = {};
  const AsyncRequest default_req;
  TEST_ASSERT(!default_req.Ok());
  TEST_ASSERT(default_req.SubmitResult() == ErrorCode::EMPTY);

  // 1) Inline completion returns an inert receipt (Cancel is a no-op on later PENDING).
  static const uint8_t byte_val = 0x7E;
  {
    auto queue = r.GetReadQueue(false);
    TEST_ASSERT(queue.PushBatch(&byte_val, 1) == ErrorCode::OK);
    queue.Publish();
  }
  ReadHarness inline_harness(TestMode::CALLBACK);
  const AsyncRequest inline_req = r(RawData{rx, 1}, inline_harness.callback);
  TEST_ASSERT(inline_req.Ok());
  TEST_ASSERT(inline_req.SubmitResult() == ErrorCode::OK);
  inline_harness.ExpectFinal(ErrorCode::OK);
  TEST_ASSERT(rx[0] == byte_val);

  // 2) SIZE_ERR and ClearQueuedData do not disrupt ticket tracking.
  const AsyncRequest size_err_req = r(RawData{rx, 17});
  TEST_ASSERT(!size_err_req.Ok());
  TEST_ASSERT(size_err_req.SubmitResult() == ErrorCode::SIZE_ERR);
  TEST_ASSERT(r.ClearQueuedData() == ErrorCode::OK);

  // 3) Pending read A cancelled -> stale receipt kept for later comparison.
  ReadHarness harness_a(TestMode::CALLBACK);
  const AsyncRequest req_a = r(RawData{rx, 2}, harness_a.callback);
  TEST_ASSERT(req_a.Ok());
  req_a.Cancel(CancelReason::ABORTED);
  harness_a.ExpectFinal(ErrorCode::ABORTED);

  // 4) Pending read B must ignore default, inline, SIZE_ERR, BUSY, and stale A cancels.
  ReadHarness harness_b(TestMode::CALLBACK);
  const AsyncRequest req_b = r(RawData{rx, 2}, harness_b.callback);
  TEST_ASSERT(req_b.Ok());

  const AsyncRequest busy_req = r(RawData{rx, 2});
  TEST_ASSERT(!busy_req.Ok());
  TEST_ASSERT(busy_req.SubmitResult() == ErrorCode::BUSY);

  default_req.Cancel(CancelReason::ABORTED);
  inline_req.Cancel(CancelReason::ABORTED);
  inline_req.Cancel(CancelReason::TIMEOUT);
  size_err_req.Cancel(CancelReason::ABORTED);
  busy_req.Cancel(CancelReason::ABORTED);
  req_a.Cancel(CancelReason::ABORTED);
  req_a.Cancel(CancelReason::TIMEOUT);

  TEST_ASSERT(harness_b.probe.count.load(std::memory_order_acquire) == 0U);
  TEST_ASSERT(r.ClearQueuedData() == ErrorCode::BUSY);

  static const uint8_t tx_b[2] = {0x12, 0x34};
  {
    auto queue = r.GetReadQueue(false);
    TEST_ASSERT(queue.PushBatch(tx_b, sizeof(tx_b)) == ErrorCode::OK);
    queue.Publish();
  }
  harness_b.ExpectFinal(ErrorCode::OK);
  TEST_ASSERT(std::memcmp(rx, tx_b, sizeof(tx_b)) == 0);
}

void test_rw_read_port_cancel_resubmit_in_callback()
{
  // Resubmitting inside a cancel callback yields a distinct live ticket in a separate
  // slot.
  using namespace LibXR;

  struct ResubmitCtx
  {
    ReadPort* port;
    uint8_t* rx;
    AsyncRequest* req_b;
    Callback<ErrorCode> cb_b;
    uint32_t cancel_calls = 0U;
  };

  ReadPort r(16);
  uint8_t rx[2] = {};
  ReadHarness harness_b(TestMode::CALLBACK);
  AsyncRequest req_b;
  ResubmitCtx ctx{&r, rx, &req_b, harness_b.callback};

  auto cb_a = Callback<ErrorCode>::Create(
      [](bool, ResubmitCtx* c, ErrorCode ec)
      {
        TEST_ASSERT(ec == ErrorCode::ABORTED);
        c->cancel_calls++;
        *c->req_b = (*c->port)(RawData{c->rx, 2}, c->cb_b);
        TEST_ASSERT(c->req_b->Ok());
      },
      &ctx);

  const AsyncRequest req_a = r(RawData{rx, 2}, cb_a);
  TEST_ASSERT(req_a.Ok());
  req_a.Cancel(CancelReason::ABORTED);

  TEST_ASSERT(ctx.cancel_calls == 1U);
  TEST_ASSERT(req_b.Ok());

  // Stale handle from A must not cancel B; B's own handle cancels with TIMEOUT.
  req_a.Cancel(CancelReason::TIMEOUT);
  TEST_ASSERT(harness_b.probe.count.load(std::memory_order_acquire) == 0U);
  TEST_ASSERT(r.ClearQueuedData() == ErrorCode::BUSY);

  req_b.Cancel(CancelReason::TIMEOUT);
  harness_b.ExpectFinal(ErrorCode::TIMEOUT);
  TEST_ASSERT(r.ClearQueuedData() == ErrorCode::OK);
}
}  // namespace

void test_read_port()
{
  using namespace LibXR;

  for (auto mode : ALL_MODES)
  {
    VerifyPendingReadMode(mode);
  }

  ReadPort unbound(0);
  uint8_t byte = 0;
  const AsyncRequest unbound_req = unbound(RawData{&byte, 1});
  TEST_ASSERT(!unbound_req.Ok());
  TEST_ASSERT(unbound_req.SubmitResult() == ErrorCode::NOT_SUPPORT);
  const AsyncRequest unbound_zero = unbound(RawData{nullptr, 0});
  TEST_ASSERT(!unbound_zero.Ok());
  TEST_ASSERT(unbound_zero.SubmitResult() == ErrorCode::NOT_SUPPORT);
  unbound_req.Cancel();

  ReadPort read(1);
  const AsyncRequest oversized = read(RawData{&byte, 2});
  TEST_ASSERT(!oversized.Ok());
  TEST_ASSERT(oversized.SubmitResult() == ErrorCode::SIZE_ERR);
  TEST_ASSERT(read.Size() == 0);
  oversized.Cancel(CancelReason::TIMEOUT);

  test_rw_read_port_clear_queued_data_clears_idle_queue();
  test_rw_read_port_clear_queued_data_busy_pending_read();
  test_rw_block_read_timeout_detaches_pending();
  test_rw_zero_read_notifies_without_dequeue();
  test_rw_read_port_block_queue_completion_copies_data();
  test_rw_read_port_cancel_reasons();
  test_rw_read_port_pending_only_ticket_behavior();
  test_rw_read_port_cancel_resubmit_in_callback();
}
