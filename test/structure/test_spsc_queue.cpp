/**
 * @file test_spsc_queue.cpp
 * @brief 检查 SPSC 队列操作、批量拷贝、构造契约和生产消费顺序。 /
 * Tests SPSC queue operations, batch copies, construction contracts and
 * producer-consumer order.
 */

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <type_traits>

#include "contract_test_common.hpp"
#include "libxr_def.hpp"
#include "spsc_queue.hpp"
#include "test_assert.hpp"
#include "thread.hpp"

namespace
{
using Queue = LibXR::SPSCQueue<uint32_t>;

struct NoDefaultPayload
{
  explicit NoDefaultPayload(uint32_t v) : value(v) {}
  uint32_t value;
};
struct WordAlignedPair
{
  uintptr_t a, b;
};
struct alignas(std::max_align_t) MaxAlignedPayload
{
  uint8_t value;
};

void CheckWrappedBatch(size_t element_size, size_t element_align)
{
  constexpr size_t CAP = 5;
  uint8_t input[CAP * 4] = {};
  for (size_t i = 0; i < sizeof(input); ++i) input[i] = static_cast<uint8_t>(i + 1U);
  const size_t bytes = CAP * element_size;
  for (size_t start = 0; start <= CAP; ++start)
  {
    LibXR::SPSCQueueBase queue(element_size, element_align, CAP);
    uint8_t output[sizeof(input)] = {};
    for (size_t i = 0; i < start; ++i)
      TEST_ASSERT(queue.PushBytes(input) == LibXR::ErrorCode::OK &&
                  queue.PopBytes(output) == LibXR::ErrorCode::OK);
    TEST_ASSERT(queue.PushBatchBytes(input, CAP) == LibXR::ErrorCode::OK &&
                queue.PushBatchBytes(input, 1) == LibXR::ErrorCode::FULL);
    std::memset(output, 0, sizeof(output));
    TEST_ASSERT(queue.PeekBatchBytes(output, CAP) == LibXR::ErrorCode::OK &&
                std::memcmp(output, input, bytes) == 0);
    std::memset(output, 0, sizeof(output));
    for (size_t i = 0; i < CAP; ++i)
      TEST_ASSERT(queue.PopBytes(output + i * element_size) == LibXR::ErrorCode::OK);
    TEST_ASSERT(std::memcmp(output, input, bytes) == 0);
    for (size_t i = 0; i < CAP; ++i)
      TEST_ASSERT(queue.PushBytes(input + i * element_size) == LibXR::ErrorCode::OK);
    std::memset(output, 0, sizeof(output));
    TEST_ASSERT(queue.PopBatchBytes(output, CAP) == LibXR::ErrorCode::OK &&
                queue.PopBatchBytes(output, 1) == LibXR::ErrorCode::EMPTY &&
                std::memcmp(output, input, bytes) == 0);
  }
}

void CheckPayloadAlignment(size_t element_size, size_t element_align)
{
  constexpr size_t CAP = 4U;
  LibXR::SPSCQueueBase queue(element_size, element_align, CAP);
  uint8_t dummy[64] = {};
  TEST_ASSERT(element_size <= sizeof(dummy));
  for (size_t i = 0U; i < 2U; ++i)
    TEST_ASSERT(queue.PushBytes(dummy) == LibXR::ErrorCode::OK &&
                queue.PopBytes(dummy) == LibXR::ErrorCode::OK);
  const size_t stride = (element_size + element_align - 1U) & ~(element_align - 1U);
  auto check_span = [&](const void* p, size_t n)
  {
    TEST_ASSERT(p != nullptr && n > 0U);
    for (size_t i = 0U; i < n; ++i)
      TEST_ASSERT(
          (reinterpret_cast<uintptr_t>(static_cast<const uint8_t*>(p) + i * stride) %
           element_align) == 0U);
  };
  TEST_ASSERT(
      queue.ProduceWithWriter(CAP,
                              [&](void* f, size_t fn, void* s, size_t sn) -> size_t
                              {
                                check_span(f, fn);
                                check_span(s, sn);
                                return fn + sn;
                              }) == CAP);
  TEST_ASSERT(queue.ConsumeWithReader(
                  CAP,
                  [&](const void* f, size_t fn, const void* s, size_t sn) -> size_t
                  {
                    TEST_ASSERT(f != nullptr && fn > 0U && s != nullptr && sn > 0U &&
                                (reinterpret_cast<uintptr_t>(f) % element_align) == 0U &&
                                (reinterpret_cast<uintptr_t>(s) % element_align) == 0U);
                    return fn + sn;
                  }) == CAP);
}

template <typename Data>
void CheckTypedQueueAlignmentAndDestroy()
{
  LibXR::SPSCQueue<Data> queue(4U);
  const Data value{};
  for (size_t i = 0U; i < 2U; ++i)
    TEST_ASSERT(queue.Push(value) == LibXR::ErrorCode::OK &&
                queue.Pop() == LibXR::ErrorCode::OK);
  TEST_ASSERT(queue.ProduceWithWriter(
                  4U,
                  [](Data* f, size_t fn, Data* s, size_t sn) -> size_t
                  {
                    TEST_ASSERT(f != nullptr && fn > 0U && s != nullptr && sn > 0U &&
                                (reinterpret_cast<uintptr_t>(f) % alignof(Data)) == 0U &&
                                (reinterpret_cast<uintptr_t>(s) % alignof(Data)) == 0U);
                    return fn + sn;
                  }) == 4U);
  TEST_ASSERT(queue.ConsumeWithReader(
                  4U,
                  [](const Data* f, size_t fn, const Data* s, size_t sn) -> size_t
                  {
                    TEST_ASSERT(f != nullptr && fn > 0U && s != nullptr && sn > 0U &&
                                (reinterpret_cast<uintptr_t>(f) % alignof(Data)) == 0U &&
                                (reinterpret_cast<uintptr_t>(s) % alignof(Data)) == 0U);
                    return fn + sn;
                  }) == 4U);
}
}  // namespace

static_assert(!std::is_default_constructible_v<NoDefaultPayload> &&
              std::is_trivially_copyable_v<NoDefaultPayload>);

void test_spsc_queue()
{
  CheckWrappedBatch(1, 1);
  CheckWrappedBatch(4, 4);
  CheckWrappedBatch(3, 4);
  CheckPayloadAlignment(1U, 1U);
  CheckPayloadAlignment(3U, 1U);
  CheckPayloadAlignment(sizeof(void*), sizeof(void*));
  CheckPayloadAlignment(1U, alignof(std::max_align_t));
  CheckPayloadAlignment(sizeof(void*) + 1U, 1U);
  CheckPayloadAlignment(alignof(std::max_align_t), alignof(std::max_align_t));
  CheckTypedQueueAlignmentAndDestroy<uint8_t>();
  CheckTypedQueueAlignmentAndDestroy<uint32_t>();
  CheckTypedQueueAlignmentAndDestroy<uint64_t>();
  CheckTypedQueueAlignmentAndDestroy<WordAlignedPair>();
  CheckTypedQueueAlignmentAndDestroy<MaxAlignedPayload>();

  {
    LibXR::SPSCQueue<uint8_t> queue(4);
    const uint8_t data[3] = {1, 2, 3};
    TEST_ASSERT(queue.PushBatch(data, 3) == LibXR::ErrorCode::OK &&
                queue.PopBatch(nullptr, 3) == LibXR::ErrorCode::OK && queue.Size() == 0);
  }
  {
    constexpr uint32_t TOTAL = 100000;
    LibXR::SPSCQueue<uint8_t> queue(13);
    LibXR::Thread producer;
    producer.Create<LibXR::SPSCQueue<uint8_t>*>(
        &queue,
        [](LibXR::SPSCQueue<uint8_t>* q)
        {
          uint8_t batch[7] = {};
          for (uint32_t sent = 0, sz = 1; sent < TOTAL; sent += sz, sz = sz % 7U + 1U)
          {
            sz = LibXR::min(sz, TOTAL - sent);
            for (uint32_t i = 0; i < sz; ++i) batch[i] = static_cast<uint8_t>(sent + i);
            while (q->PushBatch(batch, sz) != LibXR::ErrorCode::OK)
              LibXR::Thread::Yield();
          }
        },
        "spsc_batch_prod", 1024, LibXR::Thread::Priority::REALTIME);
    uint8_t batch[5] = {};
    for (uint32_t rx = 0, sz = 1; rx < TOTAL;)
    {
      sz = LibXR::min(sz, TOTAL - rx);
      if (queue.PopBatch(batch, sz) != LibXR::ErrorCode::OK)
      {
        LibXR::Thread::Yield();
        continue;
      }
      for (uint32_t i = 0; i < sz; ++i)
        TEST_ASSERT(batch[i] == static_cast<uint8_t>(rx + i));
      rx += sz;
      sz = sz % 5U + 1U;
    }
    TEST_ASSERT(producer.Join() == LibXR::ErrorCode::OK);
  }
  {
    Queue queue(1);
    uint32_t v = 0, batch[1] = {33};
    TEST_ASSERT(queue.MaxSize() == 1 && queue.Size() == 0 && queue.EmptySize() == 1 &&
                queue.PushBatch(nullptr, 0) == LibXR::ErrorCode::OK &&
                queue.PopBatch(nullptr, 0) == LibXR::ErrorCode::OK &&
                queue.PeekBatch(nullptr, 0) == LibXR::ErrorCode::OK &&
                queue.Push(11) == LibXR::ErrorCode::OK &&
                queue.Push(22) == LibXR::ErrorCode::FULL &&
                queue.Peek(v) == LibXR::ErrorCode::OK && v == 11 &&
                queue.Pop(v) == LibXR::ErrorCode::OK && v == 11 &&
                queue.Pop(v) == LibXR::ErrorCode::EMPTY &&
                queue.PushBatch(batch, 1) == LibXR::ErrorCode::OK &&
                queue.PopBatch(&v, 1) == LibXR::ErrorCode::OK && v == 33);
  }
  {
    Queue queue(5);
    uint32_t initial[5] = {1, 2, 3, 4, 5}, readback[5] = {}, wrap[2] = {6, 7},
             expected[5] = {3, 4, 5, 6, 7}, v = 0;
    TEST_ASSERT(queue.PushBatch(initial, 5) == LibXR::ErrorCode::OK &&
                queue.PushBatch(initial, 1) == LibXR::ErrorCode::FULL &&
                queue.PeekBatch(readback, 5) == LibXR::ErrorCode::OK &&
                std::memcmp(readback, initial, sizeof(initial)) == 0 &&
                queue.PopBatch(readback, 2) == LibXR::ErrorCode::OK && readback[0] == 1 &&
                readback[1] == 2 && queue.PushBatch(wrap, 2) == LibXR::ErrorCode::OK &&
                queue.PeekBatch(readback, 5) == LibXR::ErrorCode::OK &&
                std::memcmp(readback, expected, sizeof(expected)) == 0);
    queue.Reset();
    TEST_ASSERT(queue.Size() == 0 && queue.Push(100) == LibXR::ErrorCode::OK &&
                queue.Pop(v) == LibXR::ErrorCode::OK && v == 100 &&
                queue.Pop(v) == LibXR::ErrorCode::EMPTY);
  }
  {
    LibXR::SPSCQueue<NoDefaultPayload> queue(2);
    NoDefaultPayload pushed(88), popped(0);
    TEST_ASSERT(queue.Push(pushed) == LibXR::ErrorCode::OK &&
                queue.Pop(popped) == LibXR::ErrorCode::OK && popped.value == 88);
  }
  {
    Queue queue(4);
    uint32_t v = 0U;
    TEST_ASSERT(queue.Push(10U) == LibXR::ErrorCode::OK &&
                queue.Push(11U) == LibXR::ErrorCode::OK &&
                queue.Pop(v) == LibXR::ErrorCode::OK && v == 10U);
    std::atomic<bool> ready = false, resume = false;
    struct RArg
    {
      Queue* q;
      std::atomic<bool>*ready, *resume;
    };
    LibXR::Thread producer;
    producer.Create<RArg>(
        RArg{&queue, &ready, &resume},
        [](RArg a)
        {
          TEST_ASSERT(
              a.q->ProduceWithWriter(1U,
                                     [&](uint32_t* f, size_t fn, uint32_t*, size_t sn)
                                     {
                                       TEST_ASSERT(fn == 1U && sn == 0U);
                                       f[0] = 99U;
                                       a.ready->store(true, std::memory_order_release);
                                       while (!a.resume->load(std::memory_order_acquire))
                                         LibXR::Thread::Yield();
                                       return 1U;
                                     }) == 1U);
        },
        "spsc_reset", 1024, LibXR::Thread::Priority::REALTIME);
    while (!ready.load(std::memory_order_acquire)) LibXR::Thread::Yield();
    queue.Reset();
    resume.store(true, std::memory_order_release);
    TEST_ASSERT(producer.Join() == LibXR::ErrorCode::OK && queue.Size() == 1U &&
                queue.Pop(v) == LibXR::ErrorCode::OK && v == 99U &&
                queue.Pop(v) == LibXR::ErrorCode::EMPTY);
  }
  {
    constexpr uint32_t TOTAL = 50000;
    Queue queue(8);
    std::atomic<bool> done = false;
    struct PArg
    {
      Queue* q;
      std::atomic<bool>* done;
    };
    LibXR::Thread producer;
    producer.Create<PArg>(
        PArg{&queue, &done},
        [](PArg a)
        {
          for (uint32_t v = 0; v < TOTAL; ++v)
            while (a.q->Push(v) != LibXR::ErrorCode::OK) LibXR::Thread::Yield();
          a.done->store(true, std::memory_order_release);
        },
        "spsc_prod", 1024, LibXR::Thread::Priority::REALTIME);
    for (uint32_t exp = 0; exp < TOTAL; ++exp)
    {
      uint32_t v = UINT32_MAX;
      while (queue.Pop(v) != LibXR::ErrorCode::OK) LibXR::Thread::Yield();
      TEST_ASSERT(v == exp);
    }
    while (!done.load(std::memory_order_acquire)) LibXR::Thread::Yield();
    uint32_t v = 0;
    TEST_ASSERT(producer.Join() == LibXR::ErrorCode::OK &&
                queue.Pop(v) == LibXR::ErrorCode::EMPTY && queue.Size() == 0);
  }
}

void test_spsc_queue_contract()
{
#if defined(LIBXR_SYSTEM_POSIX_HOST)
  constexpr size_t MAX_SZ = std::numeric_limits<size_t>::max();
  struct BadCase
  {
    size_t sz, al, cap;
  };
  for (const auto& c :
       std::array<BadCase, 8>{{{0U, 1U, 4U},
                               {4U, 1U, 0U},
                               {4U, 0U, 2U},
                               {4U, 3U, 2U},
                               {32U, alignof(std::max_align_t) * 2U, 2U},
                               {MAX_SZ, 2U, 1U},
                               {1U, 1U, MAX_SZ},
                               {1U, 1U, MAX_SZ - alignof(std::max_align_t)}}})
    LibXRTest::ExpectRequireFailure(
        [&]
        {
          LibXR::SPSCQueueBase queue(c.sz, c.al, c.cap);
          UNUSED(queue);
        });
#endif
}
