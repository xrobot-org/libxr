/**
 * @file test_runtime.cpp
 * @brief Topic 订阅等待测试 / Topic subscriber waiting tests.
 *
 * 检查异步结果的取走与重新等待，以及阻塞订阅的超时、唤醒和第二个等待者被拒绝。
 * Check consuming and renewing async waits, plus blocking timeouts, wakeups and rejection
 * of a second waiter.
 */

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "libxr.hpp"
#include "libxr_def.hpp"
#include "test.hpp"
#include "test_assert.hpp"

namespace
{
struct alignas(64) OverAlignedASyncPayload
{
  uint32_t words[4]{};
};

#if defined(__cpp_exceptions)
struct ThrowingASyncPayload
{
  static inline bool throw_on_construct = false;

  ThrowingASyncPayload()
  {
    if (throw_on_construct)
    {
      throw 1;
    }
  }

  ~ThrowingASyncPayload() = default;
  uint32_t value = 0;
};
#endif

struct WaitContext
{
  LibXR::Topic::SyncSubscriber<int>* subscriber;
  LibXR::ErrorCode result;
};

template <typename T>
struct ASyncStorageLayoutProbe : LibXR::Topic::ASyncSubscriber<T>
{
  using Base = LibXR::Topic::ASyncSubscriber<T>;
  using Base::COMBINED_STORAGE_SIZE;
  using Base::PlaceCombinedStorage;
};

template <typename T>
void TestASyncCombinedStorageLayoutFor()
{
  alignas(16) unsigned char
      backing[ASyncStorageLayoutProbe<T>::COMBINED_STORAGE_SIZE + 16U]{};
  constexpr size_t OFFSETS[] = {0U, 1U, 4U, 8U, 12U};
  for (size_t offset : OFFSETS)
  {
    unsigned char* const raw_ptr = backing + offset;
    const auto layout = ASyncStorageLayoutProbe<T>::PlaceCombinedStorage(
        raw_ptr, ASyncStorageLayoutProbe<T>::COMBINED_STORAGE_SIZE);
    TEST_ASSERT(layout.block_addr != nullptr);
    TEST_ASSERT(layout.payload_addr != nullptr);
    TEST_ASSERT(reinterpret_cast<uintptr_t>(layout.block_addr) %
                    alignof(LibXR::Topic::ASyncBlock) ==
                0U);
    TEST_ASSERT(reinterpret_cast<uintptr_t>(layout.payload_addr) % alignof(T) == 0U);
    auto* const block_ptr = static_cast<unsigned char*>(layout.block_addr);
    auto* const payload_ptr = static_cast<unsigned char*>(layout.payload_addr);
    TEST_ASSERT(block_ptr >= raw_ptr);
    TEST_ASSERT(payload_ptr >= block_ptr + sizeof(LibXR::Topic::ASyncBlock));
    TEST_ASSERT(payload_ptr + sizeof(T) <=
                raw_ptr + ASyncStorageLayoutProbe<T>::COMBINED_STORAGE_SIZE);
  }
}

void WaitForSyncSubscriber(WaitContext* ctx) { ctx->result = ctx->subscriber->Wait(200); }

void TestASyncSubscriberFreshWait()
{
  // 开始等待前的发布不会成为新结果；取走结果后，可重新等待下一次发布。
  // Publications before waiting are not new results; consuming a result allows another
  // wait.
  auto domain = LibXR::Topic::Domain("message_async_wait_domain");
  auto topic = LibXR::Topic::CreateTopic<int>("message_async_wait_tp", &domain);
  auto suber = LibXR::Topic::ASyncSubscriber<int>(topic);

  int value = 41;
  topic.Publish(value, LibXR::MicrosecondTimestamp(7041));
  TEST_ASSERT(!suber.Available());

  suber.StartWaiting();
  value = 42;
  topic.Publish(value, LibXR::MicrosecondTimestamp(7042));
  TEST_ASSERT(suber.Available());
  suber.StartWaiting();
  TEST_ASSERT(suber.Available());
  TEST_ASSERT(suber.GetData() == value);
  TEST_ASSERT(static_cast<uint64_t>(suber.GetTimestamp()) == 7042);
  TEST_ASSERT(!suber.Available());

  suber.StartWaiting();
  TEST_ASSERT(suber.GetData() == 42);
  value = 43;
  topic.PublishFromCallback(value, LibXR::MicrosecondTimestamp(7043), false);
  TEST_ASSERT(suber.Available());
  TEST_ASSERT(suber.GetData() == value);
  TEST_ASSERT(static_cast<uint64_t>(suber.GetTimestamp()) == 7043);
  TEST_ASSERT(!suber.Available());

  // 合并分配必须在 4 字节对齐内存池及超对齐 Data 下保持双对象对齐与边界安全。
  // Combined allocation must keep both objects aligned and in-bounds on 4-byte aligned
  // pools and over-aligned payloads.
  TestASyncCombinedStorageLayoutFor<int>();
  TestASyncCombinedStorageLayoutFor<uint64_t>();
  TestASyncCombinedStorageLayoutFor<OverAlignedASyncPayload>();

  // 合并分配必须满足超对齐 Data，且默认构造抛异常时应回滚原始内存并保持未订阅状态。
  // Combined allocation must honor over-aligned Data and roll back raw storage if
  // default construction throws.
  auto aligned_topic =
      LibXR::Topic::CreateTopic<OverAlignedASyncPayload>("async_overaligned_tp", &domain);
  auto aligned_suber =
      LibXR::Topic::ASyncSubscriber<OverAlignedASyncPayload>(aligned_topic);
  TEST_ASSERT(reinterpret_cast<uintptr_t>(&aligned_suber.GetData()) %
                  alignof(OverAlignedASyncPayload) ==
              0U);
  aligned_suber.StartWaiting();
  OverAlignedASyncPayload aligned_tx{{0x11U, 0x22U, 0x33U, 0x44U}};
  aligned_topic.Publish(aligned_tx, LibXR::MicrosecondTimestamp(7050));
  TEST_ASSERT(aligned_suber.Available());
  TEST_ASSERT(aligned_suber.GetData().words[3] == 0x44U);

#if defined(__cpp_exceptions)
  auto throwing_topic =
      LibXR::Topic::CreateTopic<ThrowingASyncPayload>("async_throwing_tp", &domain);
  ThrowingASyncPayload::throw_on_construct = true;
  bool caught = false;
  try
  {
    LibXR::Topic::ASyncSubscriber<ThrowingASyncPayload> failed_suber(throwing_topic);
    UNUSED(failed_suber);
  }
  catch (int code)
  {
    caught = (code == 1);
  }
  ThrowingASyncPayload::throw_on_construct = false;
  TEST_ASSERT(caught);

  auto ok_suber = LibXR::Topic::ASyncSubscriber<ThrowingASyncPayload>(throwing_topic);
  ok_suber.StartWaiting();
  ThrowingASyncPayload ok_tx{};
  ok_tx.value = 99U;
  throwing_topic.Publish(ok_tx, LibXR::MicrosecondTimestamp(7051));
  TEST_ASSERT(ok_suber.Available());
  TEST_ASSERT(ok_suber.GetData().value == 99U);
#endif
}

void TestSyncSubscriberFreshWait()
{
  // 等待之前和超时之后的消息都不应留作下一次结果；同时只允许一个阻塞等待者。
  // Messages before waiting or after timeout must not become the next result; allow only
  // one blocking waiter.
  auto domain = LibXR::Topic::Domain("message_sync_wait_domain");
  auto topic = LibXR::Topic::CreateTopic<int>("message_sync_wait_tp", &domain);
  int rx = -1;
  auto suber = LibXR::Topic::SyncSubscriber<int>(topic, rx);

  for (int i = 0; i < 5; i++)
  {
    auto value = i + 1;
    topic.Publish(value, LibXR::MicrosecondTimestamp(7100 + i));
  }
  TEST_ASSERT(rx == -1);
  TEST_ASSERT(suber.Wait(0) == LibXR::ErrorCode::TIMEOUT);
  TEST_ASSERT(suber.Wait(1) == LibXR::ErrorCode::TIMEOUT);

  auto wait_and_publish = [&](auto publish)
  {
    WaitContext ctx{&suber, LibXR::ErrorCode::FAILED};
    LibXR::Thread wait_thread;
    wait_thread.Create<WaitContext*>(&ctx, WaitForSyncSubscriber, "msg_sync_wait", 1024,
                                     LibXR::Thread::Priority::MEDIUM);

    for (uint32_t i = 0;
         i < 1000000 && suber.block_->wait_state.load(std::memory_order_acquire) !=
                            LibXR::Topic::SyncBlock::WAITING;
         i++)
    {
      LibXR::Thread::Yield();
    }

    // 确认等待线程已经登记，再检查第二个等待者被拒绝，然后才发布消息。
    // Confirm waiter registration, reject a second waiter, then publish.
    TEST_ASSERT(suber.block_->wait_state.load(std::memory_order_acquire) ==
                LibXR::Topic::SyncBlock::WAITING);
    TEST_ASSERT(suber.Wait(0) == LibXR::ErrorCode::BUSY);
    publish();
    TEST_ASSERT(wait_thread.Join() == LibXR::ErrorCode::OK);
    TEST_ASSERT(ctx.result == LibXR::ErrorCode::OK);
  };

  int value = 6;
  wait_and_publish(
      [&]()
      { topic.PublishFromCallback(value, LibXR::MicrosecondTimestamp(7106), false); });
  TEST_ASSERT(rx == value);
  TEST_ASSERT(static_cast<uint64_t>(suber.GetTimestamp()) == 7106);
  TEST_ASSERT(suber.Wait(0) == LibXR::ErrorCode::TIMEOUT);

  TEST_ASSERT(suber.Wait(1) == LibXR::ErrorCode::TIMEOUT);
  value = 7;
  topic.Publish(value, LibXR::MicrosecondTimestamp(7107));
  TEST_ASSERT(rx == 6);
  TEST_ASSERT(static_cast<uint64_t>(suber.GetTimestamp()) == 7106);
  TEST_ASSERT(suber.Wait(0) == LibXR::ErrorCode::TIMEOUT);

  value = 8;
  wait_and_publish([&]() { topic.Publish(value, LibXR::MicrosecondTimestamp(7108)); });
  TEST_ASSERT(rx == value);
  TEST_ASSERT(static_cast<uint64_t>(suber.GetTimestamp()) == 7108);
  TEST_ASSERT(suber.Wait(0) == LibXR::ErrorCode::TIMEOUT);
}

}  // namespace

void test_message_runtime()
{
  TestASyncSubscriberFreshWait();
  TestSyncSubscriberFreshWait();
}
