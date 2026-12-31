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

#include <atomic>
#include <chrono>
#include <cstring>
#include <thread>
#include <vector>

#include "libxr_rw.hpp"
#include "rw_test_common.hpp"
#include "test_assert.hpp"

namespace
{
void PushReadBytes(LibXR::ReadPort& port, const uint8_t* data, size_t size)
{
  auto queue = port.GetReadQueue(false);
  TEST_ASSERT(queue.PushBatch(data, size) == LibXR::ErrorCode::OK);
  queue.Publish();
}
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
  std::vector<uint8_t> tx = {0x42, 0x73, 0x8A, 0xC1}, rx(4, 0x7A);
  ReadHarness read(mode);

  if (mode == TestMode::BLOCK)
  {
    Semaphore done;
    Thread finisher;
    StartReadQueueCompleter(finisher, r, done, tx.data(), tx.size(), "rd_queue");
    TEST_ASSERT(MakeSync(r, std::chrono::milliseconds(read.timeout_ms))(
                    RawData{rx.data(), rx.size()}) == ErrorCode::OK);
    ExpectWaitOk(done);
    JoinThreadIfNeeded(finisher);
  }
  else
  {
    const AsyncRequest req = r(RawData{rx.data(), rx.size()}, read.callback);
    TEST_ASSERT(req.Ok() && req.SubmitResult() == ErrorCode::OK);
    read.ExpectPendingSubmitted();
    PushReadBytes(r, tx.data(), tx.size());
    if (mode != TestMode::NONE)
    {
      read.ExpectFinal(ErrorCode::OK);
    }
  }
  TEST_ASSERT(std::memcmp(rx.data(), tx.data(), tx.size()) == 0);
}

void test_rw_read_port_clear_queued_data_clears_idle_queue()
{
  using namespace LibXR;
  TrackingReadPort r(16);
  static const uint8_t tx[] = {0x21, 0x43, 0x65, 0x87};
  PushReadBytes(r, tx, sizeof(tx));
  TEST_ASSERT(r.Size() == sizeof(tx) && r.ClearQueuedData() == ErrorCode::OK &&
              r.Size() == 0 && r.dequeue_count == 1);
}

void test_rw_read_port_clear_queued_data_busy_pending_read()
{
  using namespace LibXR;
  TrackingReadPort r(16);
  uint8_t queued = 0x5A, rx[2] = {0xA1, 0xA2}, completed = 0x6B;
  PushReadBytes(r, &queued, 1);

  ReadHarness read(TestMode::CALLBACK);
  const AsyncRequest req = r(RawData{rx, sizeof(rx)}, read.callback);
  TEST_ASSERT(req.Ok());
  read.ExpectPendingSubmitted();
  TEST_ASSERT(r.ClearQueuedData() == ErrorCode::BUSY && r.Size() == 1 &&
              r.dequeue_count == 0);

  PushReadBytes(r, &completed, 1);
  read.ExpectFinal(ErrorCode::OK);
  TEST_ASSERT(r.Size() == 0);
}

void test_rw_block_read_timeout_detaches_pending()
{
  using namespace LibXR;
  Pipe pipe(64);
  ReadPort& r = pipe.GetReadPort();
  WritePort& w = pipe.GetWritePort();
  uint8_t timed_out_rx[4] = {0xA1, 0xA2, 0xA3, 0xA4};
  static const uint8_t stale_expect[] = {0xA1, 0xA2, 0xA3, 0xA4}, tx[] = {1, 2, 3, 4};
  auto sync_read = MakeSync(r, std::chrono::milliseconds(0));
  TEST_ASSERT(sync_read(RawData{timed_out_rx, sizeof(timed_out_rx)}) ==
                  ErrorCode::TIMEOUT &&
              std::memcmp(timed_out_rx, stale_expect, sizeof(stale_expect)) == 0 &&
              sync_read.WithTimeout(std::chrono::milliseconds(-1),
                                    RawData{timed_out_rx, sizeof(timed_out_rx)}) ==
                  ErrorCode::ARG_ERR &&
              sync_read.WithTimeout(std::chrono::milliseconds(UINT32_MAX),
                                    RawData{timed_out_rx, sizeof(timed_out_rx)}) ==
                  ErrorCode::ARG_ERR &&
              w(ConstRawData{tx, sizeof(tx)}) == ErrorCode::OK &&
              std::memcmp(timed_out_rx, stale_expect, sizeof(stale_expect)) == 0);
  uint8_t fresh_rx[sizeof(tx)] = {0};
  TEST_ASSERT(r(RawData{fresh_rx, sizeof(fresh_rx)}).Ok() &&
              std::memcmp(fresh_rx, tx, sizeof(tx)) == 0);
}

void test_rw_zero_read_notifies_without_dequeue()
{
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
      TEST_ASSERT(MakeSync(r, std::chrono::milliseconds(ASYNC_TIMEOUT_MS))(
                      RawData{&dummy, 0}) == ErrorCode::OK);
    }
    else
    {
      TEST_ASSERT(r(RawData{&dummy, 0}, read.callback).Ok());
    }
    ExpectWaitOk(done, SHORT_WAIT_MS);
    JoinThreadIfNeeded(finisher);
    if (mode == TestMode::CALLBACK)
    {
      read.ExpectFinal(ErrorCode::OK);
    }
    uint8_t follow_up[sizeof(tx)] = {};
    TEST_ASSERT(dummy == 0xA0 && r.dequeue_count == 0 && r.Size() == sizeof(tx) &&
                r(RawData{follow_up, sizeof(follow_up)}).Ok() &&
                std::memcmp(follow_up, tx, sizeof(tx)) == 0 && r.dequeue_count == 1);
  }
}

void test_rw_read_port_block_queue_completion_copies_data()
{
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
  TEST_ASSERT(std::memcmp(rx, tx, sizeof(tx)) == 0 && r.Size() == 0 &&
              sync_read.WithTimeout(std::chrono::milliseconds(0),
                                    RawData{rx, sizeof(rx)}) == ErrorCode::TIMEOUT);
}

void test_rw_read_port_cancel_reasons()
{
  using namespace LibXR;

  ReadPort r(16);
  uint8_t rx[4] = {};

  auto check_cancel = [&](auto cancel_fn, ErrorCode expected_ec)
  {
    ReadHarness read(TestMode::CALLBACK);
    const AsyncRequest req = r(RawData{rx, sizeof(rx)}, read.callback);
    TEST_ASSERT(req.Ok());
    read.ExpectPendingSubmitted();
    cancel_fn(req);
    read.ExpectFinal(expected_ec);
    req.Cancel(CancelReason::TIMEOUT);
    req.Cancel(CancelReason::ABORTED);
    TEST_ASSERT(read.probe.count.load(std::memory_order_acquire) == 1U);
    TEST_ASSERT(r.ClearQueuedData() == ErrorCode::OK);
  };
  check_cancel([](AsyncRequest q) { q.Cancel(CancelReason::ABORTED); },
               ErrorCode::ABORTED);
  check_cancel([](AsyncRequest q) { q.Cancel(CancelReason::TIMEOUT); },
               ErrorCode::TIMEOUT);
  check_cancel([](AsyncRequest q) { q.Cancel(false); }, ErrorCode::ABORTED);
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
  TEST_ASSERT(!default_req.Ok() && default_req.SubmitResult() == ErrorCode::EMPTY);

  static const uint8_t byte_val = 0x7E, tx_b[2] = {0x12, 0x34};
  PushReadBytes(r, &byte_val, 1);
  ReadHarness inline_h(TestMode::CALLBACK), h_a(TestMode::CALLBACK),
      h_b(TestMode::CALLBACK);
  const AsyncRequest inline_req = r(RawData{rx, 1}, inline_h.callback);
  TEST_ASSERT(inline_req.Ok() && inline_req.SubmitResult() == ErrorCode::OK);
  inline_h.ExpectFinal(ErrorCode::OK);
  TEST_ASSERT(rx[0] == byte_val);

  const AsyncRequest size_err_req = r(RawData{rx, 17});
  TEST_ASSERT(!size_err_req.Ok() && size_err_req.SubmitResult() == ErrorCode::SIZE_ERR &&
              r.ClearQueuedData() == ErrorCode::OK);

  const AsyncRequest req_a = r(RawData{rx, 2}, h_a.callback);
  TEST_ASSERT(req_a.Ok());
  req_a.Cancel(CancelReason::ABORTED);
  h_a.ExpectFinal(ErrorCode::ABORTED);

  const AsyncRequest req_b = r(RawData{rx, 2}, h_b.callback);
  const AsyncRequest busy_req = r(RawData{rx, 2});
  TEST_ASSERT(req_b.Ok() && !busy_req.Ok() && busy_req.SubmitResult() == ErrorCode::BUSY);

  for (const auto& stale : {default_req, inline_req, size_err_req, busy_req, req_a})
  {
    stale.Cancel(CancelReason::ABORTED);
    stale.Cancel(CancelReason::TIMEOUT);
  }
  TEST_ASSERT(h_b.probe.count.load(std::memory_order_acquire) == 0U &&
              r.ClearQueuedData() == ErrorCode::BUSY);

  PushReadBytes(r, tx_b, sizeof(tx_b));
  h_b.ExpectFinal(ErrorCode::OK);
  TEST_ASSERT(std::memcmp(rx, tx_b, sizeof(tx_b)) == 0);
}

void test_rw_read_port_cancel_resubmit_in_callback()
{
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
  TEST_ASSERT(ctx.cancel_calls == 1U && req_b.Ok());

  req_a.Cancel(CancelReason::TIMEOUT);
  TEST_ASSERT(harness_b.probe.count.load(std::memory_order_acquire) == 0U &&
              r.ClearQueuedData() == ErrorCode::BUSY);
  req_b.Cancel(CancelReason::TIMEOUT);
  harness_b.ExpectFinal(ErrorCode::TIMEOUT);
  TEST_ASSERT(r.ClearQueuedData() == ErrorCode::OK);
}

void test_rw_read_port_last_byte_cancel_resubmit_race()
{
  // 3-way race: last-byte RX publish vs Cancel() while cb_a immediately re-submits cb_b.
  using namespace LibXR;
  constexpr uint32_t RACE_ROUNDS = 4000U;
  ReadPort race_rp(16U);
  struct RaceCtx
  {
    ReadPort* port = nullptr;
    uint8_t byte_buf = 0U;
    std::atomic<uint32_t> a_calls{0U};
    std::atomic<uint32_t> b_calls{0U};
    std::atomic<uint32_t> a_ok{0U};
    std::atomic<uint32_t> a_abort{0U};
    std::atomic<uint32_t> a_tmo{0U};
    std::atomic<uint32_t> a_other{0U};
    std::atomic<uint32_t> b_ok{0U};
    std::atomic<uint32_t> b_false_cancel{0U};
    std::atomic<uint64_t> bytes_produced{0U};
    std::atomic<uint64_t> bytes_consumed{0U};
    AsyncRequest req_b{};
    Callback<ErrorCode> cb_a{};
    Callback<ErrorCode> cb_b{};
  };
  RaceCtx rctx;
  rctx.port = &race_rp;
  rctx.cb_b = Callback<ErrorCode>::Create(
      [](bool, RaceCtx* ctx, ErrorCode ec)
      {
        ctx->b_calls.fetch_add(1U, std::memory_order_relaxed);
        if (ec == ErrorCode::OK)
        {
          ctx->b_ok.fetch_add(1U, std::memory_order_relaxed);
          ctx->bytes_consumed.fetch_add(1U, std::memory_order_relaxed);
        }
        else
        {
          ctx->b_false_cancel.fetch_add(1U, std::memory_order_relaxed);
        }
      },
      &rctx);
  rctx.cb_a = Callback<ErrorCode>::Create(
      [](bool in_isr, RaceCtx* ctx, ErrorCode ec)
      {
        ctx->a_calls.fetch_add(1U, std::memory_order_relaxed);
        if (ec == ErrorCode::OK)
        {
          ctx->a_ok.fetch_add(1U, std::memory_order_relaxed);
          ctx->bytes_consumed.fetch_add(1U, std::memory_order_relaxed);
        }
        else if (ec == ErrorCode::ABORTED)
        {
          ctx->a_abort.fetch_add(1U, std::memory_order_relaxed);
        }
        else if (ec == ErrorCode::TIMEOUT)
        {
          ctx->a_tmo.fetch_add(1U, std::memory_order_relaxed);
        }
        else
        {
          ctx->a_other.fetch_add(1U, std::memory_order_relaxed);
        }
        const AsyncRequest nb =
            (*ctx->port)(RawData{&ctx->byte_buf, 1U}, ctx->cb_b, in_isr);
        TEST_ASSERT(nb.Ok());
        ctx->req_b = nb;
      },
      &rctx);

  std::atomic<uint32_t> go_seq{0U};
  std::atomic<uint32_t> done_prod{0U};
  std::atomic<uint32_t> done_cancel{0U};
  std::atomic<uint32_t> stop_workers{0U};
  std::atomic<uint32_t> cur_mode{0U};
  AsyncRequest cur_req_a{};
  std::atomic<uint32_t> req_ready_seq{0U};

  std::thread prod_th(
      [&]()
      {
        uint32_t seen = 0U;
        for (;;)
        {
          while (go_seq.load(std::memory_order_acquire) == seen)
          {
            if (stop_workers.load(std::memory_order_acquire) != 0U)
            {
              return;
            }
          }
          ++seen;
          const uint8_t b = static_cast<uint8_t>(seen & 0xFFU);
          auto q = rctx.port->GetReadQueue(true);
          TEST_ASSERT(q.PushBatch(&b, 1U) == ErrorCode::OK);
          rctx.bytes_produced.fetch_add(1U, std::memory_order_relaxed);
          q.Publish();
          done_prod.store(seen, std::memory_order_release);
        }
      });

  std::thread cancel_th(
      [&]()
      {
        uint32_t seen = 0U;
        for (;;)
        {
          while (go_seq.load(std::memory_order_acquire) == seen)
          {
            if (stop_workers.load(std::memory_order_acquire) != 0U)
            {
              return;
            }
          }
          ++seen;
          while (req_ready_seq.load(std::memory_order_acquire) != seen)
          {
          }
          const AsyncRequest snap_a = cur_req_a;
          const uint32_t mode = cur_mode.load(std::memory_order_acquire);
          if (mode == 0U)
          {
            snap_a.Cancel(CancelReason::TIMEOUT, false);
          }
          else if (mode == 1U)
          {
            snap_a.Cancel(CancelReason::ABORTED, false);
          }
          else
          {
            snap_a.Cancel(CancelReason::TIMEOUT, false);
            snap_a.Cancel(CancelReason::ABORTED, false);
          }
          done_cancel.store(seen, std::memory_order_release);
        }
      });

  uint32_t seq = 0U;
  for (uint32_t r = 0U; r < RACE_ROUNDS; ++r)
  {
    const uint32_t prev_a_calls = rctx.a_calls.load(std::memory_order_relaxed);
    const uint32_t prev_b_calls = rctx.b_calls.load(std::memory_order_relaxed);
    const uint32_t prev_a_ok = rctx.a_ok.load(std::memory_order_relaxed);

    cur_req_a = (*rctx.port)(RawData{&rctx.byte_buf, 1U}, rctx.cb_a, false);
    TEST_ASSERT(cur_req_a.Ok());

    ++seq;
    cur_mode.store(r % 3U, std::memory_order_release);
    req_ready_seq.store(seq, std::memory_order_release);
    go_seq.store(seq, std::memory_order_release);

    while (done_prod.load(std::memory_order_acquire) != seq ||
           done_cancel.load(std::memory_order_acquire) != seq)
    {
    }

    TEST_ASSERT(rctx.a_calls.load(std::memory_order_relaxed) == prev_a_calls + 1U);

    if (rctx.a_ok.load(std::memory_order_relaxed) == prev_a_ok + 1U)
    {
      TEST_ASSERT(rctx.b_calls.load(std::memory_order_relaxed) == prev_b_calls);
      const uint8_t extra = static_cast<uint8_t>((r + 7U) & 0xFFU);
      auto q = rctx.port->GetReadQueue(true);
      TEST_ASSERT(q.PushBatch(&extra, 1U) == ErrorCode::OK);
      rctx.bytes_produced.fetch_add(1U, std::memory_order_relaxed);
      q.Publish();
    }

    TEST_ASSERT(rctx.b_calls.load(std::memory_order_relaxed) == prev_b_calls + 1U);
    TEST_ASSERT(rctx.b_false_cancel.load(std::memory_order_relaxed) == 0U);
    TEST_ASSERT(rctx.port->Size() == 0U);
    TEST_ASSERT(rctx.bytes_consumed.load(std::memory_order_relaxed) ==
                rctx.bytes_produced.load(std::memory_order_relaxed));
  }

  stop_workers.store(1U, std::memory_order_release);
  prod_th.join();
  cancel_th.join();

  TEST_ASSERT(rctx.a_calls.load() == RACE_ROUNDS);
  TEST_ASSERT(rctx.a_other.load() == 0U);
  TEST_ASSERT(rctx.b_calls.load() == RACE_ROUNDS);
  TEST_ASSERT(rctx.b_ok.load() == RACE_ROUNDS);
  TEST_ASSERT(rctx.b_false_cancel.load() == 0U);
  TEST_ASSERT(rctx.bytes_consumed.load() == rctx.bytes_produced.load());
}
}  // namespace

void test_read_port()
{
  using namespace LibXR;

  for (auto mode : ALL_MODES)
  {
    VerifyPendingReadMode(mode);
  }

  ReadPort unbound(0), read(1);
  uint8_t byte = 0;
  const AsyncRequest unbound_req = unbound(RawData{&byte, 1}),
                     unbound_zero = unbound(RawData{nullptr, 0}),
                     oversized = read(RawData{&byte, 2});
  TEST_ASSERT(!unbound_req.Ok() && unbound_req.SubmitResult() == ErrorCode::NOT_SUPPORT &&
              !unbound_zero.Ok() &&
              unbound_zero.SubmitResult() == ErrorCode::NOT_SUPPORT && !oversized.Ok() &&
              oversized.SubmitResult() == ErrorCode::SIZE_ERR && read.Size() == 0);
  unbound_req.Cancel();
  oversized.Cancel(CancelReason::TIMEOUT);

  test_rw_read_port_clear_queued_data_clears_idle_queue();
  test_rw_read_port_clear_queued_data_busy_pending_read();
  test_rw_block_read_timeout_detaches_pending();
  test_rw_zero_read_notifies_without_dequeue();
  test_rw_read_port_block_queue_completion_copies_data();
  test_rw_read_port_cancel_reasons();
  test_rw_read_port_pending_only_ticket_behavior();
  test_rw_read_port_cancel_resubmit_in_callback();
  test_rw_read_port_last_byte_cancel_resubmit_race();
}
