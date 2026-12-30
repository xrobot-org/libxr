/**
 * @file test_write_stream.cpp
 * @brief 检查 Stream 的异步提交、析构提交、无写入权保护和请求队列满回退。 /
 * Tests Stream async commit, destructor submission, unowned zero-shift safety, and
 * full-queue rollback.
 *
 * 检查完成回调、空批次释放以及请求队列已满时不留下孤儿字节。
 * Checks completion callbacks, empty-batch release, and zero orphaned bytes when request
 * queue is full.
 */

#include <string_view>

#include "core/rw/rw_port_test_common.hpp"
#include "test_assert.hpp"

namespace
{
enum class StreamSubmitMode : uint8_t
{
  COMMIT,
  DESTRUCT
};

void VerifyStreamDeferredAcquire(bool use_ref_ctor)
{
  // auto_acquire=false 时构造与未持权 Commit
  // 不占用写端口、不触发回调；首次非空写入才取锁。 With auto_acquire=false, init and
  // unowned Commit leave the port idle; first Write acquires.
  using namespace LibXR;

  WritePort w(2, 16);
  w = PendingWriteFun;
  static const uint8_t DIRECT_TX[] = {0x31, 0x32};
  static const uint8_t STREAM_TX[] = {0x41, 0x42, 0x43};
  uint8_t sink[16] = {};

  WriteHarness harness(TestMode::CALLBACK);
  WritePort::Stream ptr_ws(&w, harness.callback, false);
  WritePort::Stream ref_ws(w, harness.callback, false);
  WritePort::Stream& ws = use_ref_ctor ? ref_ws : ptr_ws;

  TEST_ASSERT(ws.EmptySize() == 0U);
  TEST_ASSERT(w.Size() == 0U);
  TEST_ASSERT(w(ConstRawData{DIRECT_TX, sizeof(DIRECT_TX)}) == ErrorCode::OK);
  {
    auto queue = w.GetWriteQueue(false);
    TEST_ASSERT(queue.AvailableSize() == sizeof(DIRECT_TX));
    queue.PopAll(sink);
    TEST_ASSERT(std::memcmp(sink, DIRECT_TX, sizeof(DIRECT_TX)) == 0);
  }
  TEST_ASSERT(w.Size() == 0U);
  TEST_ASSERT(ws.Commit() == ErrorCode::OK);
  TEST_ASSERT(ws.EmptySize() == 0U);
  TEST_ASSERT(harness.probe.count.load(std::memory_order_acquire) == 0U);

  TEST_ASSERT(ws.Write(ConstRawData{STREAM_TX, sizeof(STREAM_TX)}) == ErrorCode::OK);
  TEST_ASSERT(w.Size() == sizeof(STREAM_TX));
  TEST_ASSERT(ws.EmptySize() == w.Capacity() - sizeof(STREAM_TX));
  TEST_ASSERT(w(ConstRawData{DIRECT_TX, sizeof(DIRECT_TX)}) == ErrorCode::BUSY);
  TEST_ASSERT(ws.Commit() == ErrorCode::OK);
  TEST_ASSERT(ws.EmptySize() == 0U);
  TEST_ASSERT(harness.probe.count.load(std::memory_order_acquire) == 0U);
  {
    auto queue = w.GetWriteQueue(false);
    TEST_ASSERT(queue.AvailableSize() == sizeof(STREAM_TX));
    queue.PopAll(sink);
    TEST_ASSERT(std::memcmp(sink, STREAM_TX, sizeof(STREAM_TX)) == 0);
  }
  harness.ExpectFinal(ErrorCode::OK);

  TEST_ASSERT(w(ConstRawData{DIRECT_TX, sizeof(DIRECT_TX)}) == ErrorCode::OK);
  {
    auto queue = w.GetWriteQueue(false);
    TEST_ASSERT(queue.AvailableSize() == sizeof(DIRECT_TX));
    queue.PopAll(sink);
    TEST_ASSERT(std::memcmp(sink, DIRECT_TX, sizeof(DIRECT_TX)) == 0);
  }
  TEST_ASSERT(w.Size() == 0U);
}

void VerifyStreamAsyncPendingCompletion(LibXR::ErrorCode finish_result,
                                        LibXR::ErrorCode expected_result,
                                        StreamSubmitMode submit_mode, bool use_ref_ctor)
{
  // A worker consumes the request; check Commit return and async callback completion.
  using namespace LibXR;

  WritePort w(2, 16);
  w = PendingWriteFun;

  static const uint8_t tx[] = {0x41, 0x42, 0x43, 0x44};
  WriteHarness harness(TestMode::CALLBACK);
  Semaphore done;
  Thread finisher;
  StartWriteFinisher(
      finisher, w, done, finish_result,
      (submit_mode == StreamSubmitMode::COMMIT) ? "wr_stream_commit" : "wr_stream_dtor");

  {
    if (use_ref_ctor)
    {
      WritePort::Stream ws(w, harness.callback);
      ws << ConstRawData{tx, sizeof(tx)};
      if (submit_mode == StreamSubmitMode::COMMIT)
      {
        TEST_ASSERT(ws.Commit() == ErrorCode::OK);
      }
    }
    else
    {
      WritePort::Stream ws(&w, harness.callback);
      ws << ConstRawData{tx, sizeof(tx)};
      if (submit_mode == StreamSubmitMode::COMMIT)
      {
        TEST_ASSERT(ws.Commit() == ErrorCode::OK);
      }
    }
  }

  ExpectWaitOk(done, SHORT_WAIT_MS);
  JoinThreadIfNeeded(finisher);
  harness.ExpectFinal(expected_result);
  TEST_ASSERT(w.Size() == 0);
}

void VerifyStreamEmptyCommitAndRelease()
{
  // Empty Commit and empty destruction both release ownership before firing done(OK).
  using namespace LibXR;

  WritePort w(2, 16);
  w = PendingWriteFun;

  struct ReleaseCtx
  {
    WritePort* port;
    uint32_t calls = 0U;
  };

  ReleaseCtx ctx{&w};
  auto cb = Callback<ErrorCode>::Create(
      [](bool, ReleaseCtx* c, ErrorCode ec)
      {
        TEST_ASSERT(ec == ErrorCode::OK);
        c->calls++;
        static const uint8_t follow[] = {0x99};
        TEST_ASSERT((*c->port)(ConstRawData{follow, sizeof(follow)}) == ErrorCode::OK);
      },
      &ctx);

  {
    WritePort::Stream ws(&w, cb);
    TEST_ASSERT(ws.EmptySize() == w.Capacity());
    TEST_ASSERT(ws.Commit() == ErrorCode::OK);
  }
  TEST_ASSERT(ctx.calls == 1U);
  TEST_ASSERT(w.Size() == 1U);
  {
    auto queue = w.GetWriteQueue(false);
    uint8_t sink[16];
    queue.PopAll(sink);
  }

  WriteHarness dtor_harness(TestMode::CALLBACK);
  {
    WritePort::Stream ws(&w, dtor_harness.callback);
    TEST_ASSERT(ws.EmptySize() == w.Capacity());
  }
  dtor_harness.ExpectFinal(ErrorCode::OK);
  static const uint8_t probe_tx[] = {0x22};
  TEST_ASSERT(w(ConstRawData{probe_tx, sizeof(probe_tx)}) == ErrorCode::OK);
  {
    auto queue = w.GetWriteQueue(false);
    uint8_t sink[16];
    queue.PopAll(sink);
  }
}

void VerifyStreamZeroShiftWithoutOwnership()
{
  // Zero-length operator<< without ownership must not claim LOCKED or trigger callbacks
  // on later Commit or destruction.
  using namespace LibXR;

  WritePort w(2, 16);
  w = PendingWriteFun;
  static const uint8_t tx[] = {0x61, 0x62};
  static const uint8_t other[] = {0x73};

  // 1) After Commit(), stream no longer owns the port.
  {
    WriteHarness harness(TestMode::CALLBACK);
    WritePort::Stream ws(&w, harness.callback);
    TEST_ASSERT(ws.Write(ConstRawData{tx, sizeof(tx)}) == ErrorCode::OK);
    TEST_ASSERT(ws.Commit() == ErrorCode::OK);
    {
      auto queue = w.GetWriteQueue(false);
      TEST_ASSERT(!queue.Empty());
      uint8_t sink[16];
      queue.PopAll(sink);
    }
    harness.ExpectFinal(ErrorCode::OK);
    harness.Reset();

    ws << ConstRawData{nullptr, 0} << ConstRawData{tx, 0};
    TEST_ASSERT(ws.EmptySize() == 0U);

    TEST_ASSERT(w(ConstRawData{other, sizeof(other)}) == ErrorCode::OK);
    {
      auto queue = w.GetWriteQueue(false);
      TEST_ASSERT(!queue.Empty());
      uint8_t sink[16];
      queue.PopAll(sink);
    }

    TEST_ASSERT(ws.Commit() == ErrorCode::OK);
    TEST_ASSERT(harness.probe.count.load(std::memory_order_acquire) == 0U);
  }

  // 2) Construction fails Acquire() while the port is busy; after holder releases,
  //    zero-length operator<< still must not claim LOCKED or notify on Commit/dtor.
  WriteHarness check_harness(TestMode::CALLBACK);
  {
    WritePort::Stream holder(&w);
    WritePort::Stream ws(&w, check_harness.callback);
    TEST_ASSERT(ws.EmptySize() == 0U);
    TEST_ASSERT(holder.Commit() == ErrorCode::OK);

    ws << ConstRawData{nullptr, 0} << ConstRawData{tx, 0};
    TEST_ASSERT(ws.EmptySize() == 0U);

    TEST_ASSERT(w(ConstRawData{other, sizeof(other)}) == ErrorCode::OK);
    {
      auto queue = w.GetWriteQueue(false);
      TEST_ASSERT(!queue.Empty());
      uint8_t sink[16];
      queue.PopAll(sink);
    }

    TEST_ASSERT(ws.Commit() == ErrorCode::OK);
  }

  TEST_ASSERT(check_harness.probe.count.load(std::memory_order_acquire) == 0U);
}

void VerifyStreamRequestQueueFullNoOrphans()
{
  // When queue_requests_ is full but queue_data_ still has free bytes, Stream::Acquire()
  // and Write() must return FULL, release producer access, and leave zero orphaned bytes.
  using namespace LibXR;

  WritePort w(1, 16);
  w = PendingWriteFun;

  static const uint8_t first[] = {0x01, 0x02, 0x03, 0x04};
  static const uint8_t second[] = {0xA1, 0xA2, 0xA3, 0xA4};
  TEST_ASSERT(w(ConstRawData{first, sizeof(first)}) == ErrorCode::OK);
  TEST_ASSERT(w.Size() == sizeof(first));
  TEST_ASSERT(w.EmptySize() == 12U);

  WriteHarness harness(TestMode::CALLBACK);
  {
    WritePort::Stream ws(&w, harness.callback);
    TEST_ASSERT(ws.EmptySize() == 0U);
    TEST_ASSERT(ws.Acquire() == ErrorCode::FULL);
    TEST_ASSERT(ws.Write(ConstRawData{second, sizeof(second)}) == ErrorCode::FULL);
    TEST_ASSERT(ws.Write(std::string_view("abcd")) == ErrorCode::FULL);
    ws << ConstRawData{second, sizeof(second)};

    TEST_ASSERT(w.Size() == sizeof(first));
    TEST_ASSERT(w.EmptySize() == 12U);
    TEST_ASSERT(ws.Commit() == ErrorCode::OK);
  }

  TEST_ASSERT(w.Size() == sizeof(first));
  TEST_ASSERT(w.EmptySize() == 12U);
  TEST_ASSERT(harness.probe.count.load(std::memory_order_acquire) == 0U);

  uint8_t drained[16] = {};
  {
    auto queue = w.GetWriteQueue(false);
    TEST_ASSERT(!queue.Empty());
    TEST_ASSERT(queue.AvailableSize() == sizeof(first));
    queue.PopAll(drained);
  }
  TEST_ASSERT(std::memcmp(drained, first, sizeof(first)) == 0);
  TEST_ASSERT(w.Size() == 0U);

  // Port must be back in IDLE and accept a new Stream write normally.
  WriteHarness next_harness(TestMode::CALLBACK);
  {
    WritePort::Stream ws(w, next_harness.callback);
    TEST_ASSERT(ws.Write(std::string_view("ok")) == ErrorCode::OK);
    static const uint8_t too_big[16] = {};
    TEST_ASSERT(ws.Write(ConstRawData{too_big, sizeof(too_big)}) == ErrorCode::FULL);
    TEST_ASSERT(ws.Commit() == ErrorCode::OK);
  }
  {
    auto queue = w.GetWriteQueue(false);
    TEST_ASSERT(!queue.Empty());
    TEST_ASSERT(queue.AvailableSize() == 2U);
    queue.PopAll(drained);
  }
  next_harness.ExpectFinal(ErrorCode::OK);
  TEST_ASSERT(drained[0] == 'o' && drained[1] == 'k');

  // Null and unwritable port error paths.
  WritePort::Stream null_stream(nullptr);
  TEST_ASSERT(null_stream.Acquire() == ErrorCode::PTR_NULL);
  TEST_ASSERT(null_stream.Write(ConstRawData{first, sizeof(first)}) ==
              ErrorCode::NOT_SUPPORT);

  WritePort unwritable(1, 8);
  WritePort::Stream unwritable_stream(unwritable);
  TEST_ASSERT(unwritable_stream.Acquire() == ErrorCode::NOT_SUPPORT);
}
}  // namespace

void test_write_stream()
{
  VerifyStreamDeferredAcquire(false);
  VerifyStreamDeferredAcquire(true);
  VerifyStreamAsyncPendingCompletion(LibXR::ErrorCode::FAILED, LibXR::ErrorCode::FAILED,
                                     StreamSubmitMode::COMMIT, false);
  VerifyStreamAsyncPendingCompletion(LibXR::ErrorCode::OK, LibXR::ErrorCode::OK,
                                     StreamSubmitMode::DESTRUCT, true);
  VerifyStreamEmptyCommitAndRelease();
  VerifyStreamZeroShiftWithoutOwnership();
  VerifyStreamRequestQueueFullNoOrphans();
}
