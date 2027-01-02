/**
 * @file test_runtime.cpp
 * @brief Topic 订阅等待测试 / Topic subscriber waiting tests.
 */

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "libxr_def.hpp"
#include "message.hpp"
#include "semaphore.hpp"
#include "test_assert.hpp"
#include "thread.hpp"

namespace
{
struct alignas(64) OverAlignedASyncPayload
{
  uint32_t words[4]{};
};

template <typename T>
struct ASyncLayoutProbe : LibXR::Topic::ASyncSubscriber<T>
{
  using Base = LibXR::Topic::ASyncSubscriber<T>;
  using Base::COMBINED_STORAGE_SIZE;
  using Base::PlaceCombinedStorage;
};

template <typename T>
void TestASyncCombinedStorageLayoutFor()
{
  alignas(16) unsigned char backing[ASyncLayoutProbe<T>::COMBINED_STORAGE_SIZE + 16U]{};
  for (size_t off : {size_t{0}, size_t{1}, size_t{4}, size_t{8}, size_t{12}})
  {
    unsigned char* raw = backing + off;
    const auto l = ASyncLayoutProbe<T>::PlaceCombinedStorage(
        raw, ASyncLayoutProbe<T>::COMBINED_STORAGE_SIZE);
    auto* blk = static_cast<unsigned char*>(l.block_addr);
    auto* pay = static_cast<unsigned char*>(l.payload_addr);
    TEST_ASSERT(blk != nullptr && pay != nullptr &&
                reinterpret_cast<uintptr_t>(blk) % alignof(LibXR::Topic::ASyncBlock) ==
                    0U &&
                reinterpret_cast<uintptr_t>(pay) % alignof(T) == 0U && blk >= raw &&
                pay >= blk + sizeof(LibXR::Topic::ASyncBlock) &&
                pay + sizeof(T) <= raw + ASyncLayoutProbe<T>::COMBINED_STORAGE_SIZE);
  }
}

void TestASyncSubscriberFreshWait()
{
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
  TEST_ASSERT(suber.Available() && suber.GetData() == 42 &&
              static_cast<uint64_t>(suber.GetTimestamp()) == 7042 && !suber.Available());

  suber.StartWaiting();
  TEST_ASSERT(suber.GetData() == 42);
  value = 43;
  topic.PublishFromCallback(value, LibXR::MicrosecondTimestamp(7043), false);
  TEST_ASSERT(suber.Available() && suber.GetData() == 43 &&
              static_cast<uint64_t>(suber.GetTimestamp()) == 7043 && !suber.Available());

  TestASyncCombinedStorageLayoutFor<int>();
  TestASyncCombinedStorageLayoutFor<uint64_t>();
  TestASyncCombinedStorageLayoutFor<OverAlignedASyncPayload>();

  auto aligned_tp =
      LibXR::Topic::CreateTopic<OverAlignedASyncPayload>("async_overaligned_tp", &domain);
  auto aligned_sub = LibXR::Topic::ASyncSubscriber<OverAlignedASyncPayload>(aligned_tp);
  TEST_ASSERT(reinterpret_cast<uintptr_t>(&aligned_sub.GetData()) %
                  alignof(OverAlignedASyncPayload) ==
              0U);
  aligned_sub.StartWaiting();
  OverAlignedASyncPayload tx{{0x11U, 0x22U, 0x33U, 0x44U}};
  aligned_tp.Publish(tx, LibXR::MicrosecondTimestamp(7050));
  TEST_ASSERT(aligned_sub.Available() && aligned_sub.GetData().words[3] == 0x44U);
}

void TestSyncSubscriberFreshWait()
{
  auto domain = LibXR::Topic::Domain("message_sync_wait_domain");
  auto topic = LibXR::Topic::CreateTopic<int>("message_sync_wait_tp", &domain);
  int rx = -1;
  auto suber = LibXR::Topic::SyncSubscriber<int>(topic, rx);

  for (int i = 0; i < 5; i++)
  {
    int v = i + 1;
    topic.Publish(v, LibXR::MicrosecondTimestamp(7100 + i));
  }
  TEST_ASSERT(rx == -1 && suber.Wait(0) == LibXR::ErrorCode::TIMEOUT &&
              suber.Wait(1) == LibXR::ErrorCode::TIMEOUT);

  auto wait_and_publish = [&](auto publish)
  {
    struct Ctx
    {
      LibXR::Topic::SyncSubscriber<int>* s;
      LibXR::ErrorCode r;
    } ctx{&suber, LibXR::ErrorCode::FAILED};
    LibXR::Thread wt;
    wt.Create<Ctx*>(
        &ctx, [](Ctx* c) { c->r = c->s->Wait(200); }, "msg_sync_wait", 1024,
        LibXR::Thread::Priority::MEDIUM);
    for (uint32_t i = 0;
         i < 1000000 && suber.block_->wait_state.load(std::memory_order_acquire) !=
                            LibXR::Topic::SyncBlock::WAITING;
         i++)
      LibXR::Thread::Yield();
    TEST_ASSERT(suber.block_->wait_state.load(std::memory_order_acquire) ==
                    LibXR::Topic::SyncBlock::WAITING &&
                suber.Wait(0) == LibXR::ErrorCode::BUSY);
    publish();
    TEST_ASSERT(wt.Join() == LibXR::ErrorCode::OK && ctx.r == LibXR::ErrorCode::OK);
  };

  int value = 6;
  wait_and_publish(
      [&]()
      { topic.PublishFromCallback(value, LibXR::MicrosecondTimestamp(7106), false); });
  TEST_ASSERT(rx == 6 && static_cast<uint64_t>(suber.GetTimestamp()) == 7106 &&
              suber.Wait(0) == LibXR::ErrorCode::TIMEOUT &&
              suber.Wait(1) == LibXR::ErrorCode::TIMEOUT);
  value = 7;
  topic.Publish(value, LibXR::MicrosecondTimestamp(7107));
  TEST_ASSERT(rx == 6 && static_cast<uint64_t>(suber.GetTimestamp()) == 7106 &&
              suber.Wait(0) == LibXR::ErrorCode::TIMEOUT);
  value = 8;
  wait_and_publish([&]() { topic.Publish(value, LibXR::MicrosecondTimestamp(7108)); });
  TEST_ASSERT(rx == 8 && static_cast<uint64_t>(suber.GetTimestamp()) == 7108 &&
              suber.Wait(0) == LibXR::ErrorCode::TIMEOUT);
}

}  // namespace

void test_message_runtime()
{
  TestASyncSubscriberFreshWait();
  TestSyncSubscriberFreshWait();
}
