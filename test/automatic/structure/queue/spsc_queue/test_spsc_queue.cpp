/**
 * @file test_spsc_queue.cpp
 * @brief 检查 SPSC 队列操作、批量拷贝、构造契约和生产消费顺序。 /
 * Tests SPSC queue operations, batch copies, construction contracts and
 * producer-consumer order.
 *
 * 暂停尚未发布的写入后执行 Reset，检查旧数据被丢弃且新数据仍可读。
 * Pauses an unpublished write across Reset; old data is discarded and new data survives.
 */

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <type_traits>

#include "contract_test_common.hpp"
#include "libxr.hpp"
#include "libxr_def.hpp"
#include "test.hpp"
#include "test_assert.hpp"

namespace
{
using Queue = LibXR::SPSCQueue<uint32_t>;

struct NoDefaultPayload
{
  explicit NoDefaultPayload(uint32_t value_in) : value(value_in) {}

  uint32_t value;
};

struct ProducerArg
{
  Queue* queue;
  uint32_t total_items;
  std::atomic<bool>* producer_done;
};

struct ResetProducerArg
{
  Queue* queue;
  std::atomic<bool>* ready;
  std::atomic<bool>* resume;
};

void ProducerTask(ProducerArg arg)
{
  for (uint32_t value = 0; value < arg.total_items; ++value)
  {
    while (arg.queue->Push(value) != LibXR::ErrorCode::OK)
    {
      LibXR::Thread::Yield();
    }
  }
  arg.producer_done->store(true, std::memory_order_release);
}

void ResetProducerTask(ResetProducerArg arg)
{
  const size_t produced = arg.queue->ProduceWithWriter(
      1U,
      [&](uint32_t* first, size_t first_size, uint32_t*, size_t second_size)
      {
        TEST_ASSERT(first_size == 1U);
        TEST_ASSERT(second_size == 0U);
        first[0] = 99U;
        arg.ready->store(true, std::memory_order_release);
        while (!arg.resume->load(std::memory_order_acquire))
        {
          LibXR::Thread::Yield();
        }
        return 1U;
      });
  TEST_ASSERT(produced == 1U);
}

// Moves a full queue through the ring from every start index, so the batch copy splits
// at every possible point. Each half pairs a batch call with single-payload calls, which
// do not use the batch copy path.
void CheckWrappedBatch(size_t element_size, size_t element_align)
{
  constexpr size_t CAPACITY = 5;
  uint8_t input[CAPACITY * 4] = {};
  for (size_t index = 0; index < sizeof(input); ++index)
  {
    input[index] = static_cast<uint8_t>(index + 1U);
  }
  const size_t bytes = CAPACITY * element_size;

  for (size_t start = 0; start <= CAPACITY; ++start)
  {
    LibXR::SPSCQueueBase queue(element_size, element_align, CAPACITY);
    uint8_t output[sizeof(input)] = {};
    for (size_t index = 0; index < start; ++index)
    {
      TEST_ASSERT(queue.PushBytes(input) == LibXR::ErrorCode::OK);
      TEST_ASSERT(queue.PopBytes(output) == LibXR::ErrorCode::OK);
    }

    // Batch in, single out.
    TEST_ASSERT(queue.PushBatchBytes(input, CAPACITY) == LibXR::ErrorCode::OK);
    TEST_ASSERT(queue.PushBatchBytes(input, 1) == LibXR::ErrorCode::FULL);
    std::memset(output, 0, sizeof(output));
    TEST_ASSERT(queue.PeekBatchBytes(output, CAPACITY) == LibXR::ErrorCode::OK);
    TEST_ASSERT(std::memcmp(output, input, bytes) == 0);
    std::memset(output, 0, sizeof(output));
    for (size_t index = 0; index < CAPACITY; ++index)
    {
      TEST_ASSERT(queue.PopBytes(output + index * element_size) == LibXR::ErrorCode::OK);
    }
    TEST_ASSERT(std::memcmp(output, input, bytes) == 0);

    // Single in, batch out.
    for (size_t index = 0; index < CAPACITY; ++index)
    {
      TEST_ASSERT(queue.PushBytes(input + index * element_size) == LibXR::ErrorCode::OK);
    }
    std::memset(output, 0, sizeof(output));
    TEST_ASSERT(queue.PopBatchBytes(output, CAPACITY) == LibXR::ErrorCode::OK);
    TEST_ASSERT(queue.PopBatchBytes(output, 1) == LibXR::ErrorCode::EMPTY);
    TEST_ASSERT(std::memcmp(output, input, bytes) == 0);
  }
}

struct BatchProducerArg
{
  LibXR::SPSCQueue<uint8_t>* queue;
  uint32_t total;
};

// Pushes 0, 1, 2, ... (mod 256) in batches of 1 to 7 bytes.
void BatchProducerTask(BatchProducerArg arg)
{
  uint8_t batch[7] = {};
  for (uint32_t sent = 0, size = 1; sent < arg.total; sent += size, size = size % 7U + 1U)
  {
    size = LibXR::min(size, arg.total - sent);
    for (uint32_t index = 0; index < size; ++index)
    {
      batch[index] = static_cast<uint8_t>(sent + index);
    }
    while (arg.queue->PushBatch(batch, size) != LibXR::ErrorCode::OK)
    {
      LibXR::Thread::Yield();
    }
  }
}

void CheckPayloadAlignment(size_t element_size, size_t element_align)
{
  constexpr size_t CAPACITY = 4U;
  LibXR::SPSCQueueBase queue(element_size, element_align, CAPACITY);
  uint8_t dummy[64] = {};
  TEST_ASSERT(element_size <= sizeof(dummy));

  // Advance head and tail so the following full-capacity write wraps across slot 0.
  for (size_t i = 0U; i < 2U; ++i)
  {
    TEST_ASSERT(queue.PushBytes(dummy) == LibXR::ErrorCode::OK);
    TEST_ASSERT(queue.PopBytes(dummy) == LibXR::ErrorCode::OK);
  }

  const size_t stride = (element_size + element_align - 1U) & ~(element_align - 1U);
  const size_t produced = queue.ProduceWithWriter(
      CAPACITY,
      [&](void* first, size_t first_count, void* second, size_t second_count) -> size_t
      {
        TEST_ASSERT(first != nullptr && first_count > 0U);
        TEST_ASSERT(second != nullptr && second_count > 0U);
        for (size_t i = 0U; i < first_count; ++i)
        {
          const auto addr = reinterpret_cast<uintptr_t>(
              static_cast<const uint8_t*>(first) + i * stride);
          TEST_ASSERT((addr % element_align) == 0U);
        }
        for (size_t i = 0U; i < second_count; ++i)
        {
          const auto addr = reinterpret_cast<uintptr_t>(
              static_cast<const uint8_t*>(second) + i * stride);
          TEST_ASSERT((addr % element_align) == 0U);
        }
        return first_count + second_count;
      });
  TEST_ASSERT(produced == CAPACITY);

  const size_t consumed = queue.ConsumeWithReader(
      CAPACITY,
      [&](const void* first, size_t first_count, const void* second,
          size_t second_count) -> size_t
      {
        TEST_ASSERT(first != nullptr && first_count > 0U);
        TEST_ASSERT(second != nullptr && second_count > 0U);
        TEST_ASSERT((reinterpret_cast<uintptr_t>(first) % element_align) == 0U);
        TEST_ASSERT((reinterpret_cast<uintptr_t>(second) % element_align) == 0U);
        return first_count + second_count;
      });
  TEST_ASSERT(consumed == CAPACITY);
}

struct WordAlignedPair
{
  uintptr_t a;
  uintptr_t b;
};

struct alignas(std::max_align_t) MaxAlignedPayload
{
  uint8_t value;
};

template <typename Data>
void CheckTypedQueueAlignmentAndDestroy()
{
  LibXR::SPSCQueue<Data> queue(4U);
  const Data value{};
  for (size_t i = 0U; i < 2U; ++i)
  {
    TEST_ASSERT(queue.Push(value) == LibXR::ErrorCode::OK);
    TEST_ASSERT(queue.Pop() == LibXR::ErrorCode::OK);
  }

  const size_t produced = queue.ProduceWithWriter(
      4U,
      [](Data* first, size_t first_count, Data* second, size_t second_count) -> size_t
      {
        TEST_ASSERT(first != nullptr && first_count > 0U);
        TEST_ASSERT(second != nullptr && second_count > 0U);
        TEST_ASSERT((reinterpret_cast<uintptr_t>(first) % alignof(Data)) == 0U);
        TEST_ASSERT((reinterpret_cast<uintptr_t>(second) % alignof(Data)) == 0U);
        return first_count + second_count;
      });
  TEST_ASSERT(produced == 4U);

  const size_t consumed = queue.ConsumeWithReader(
      4U,
      [](const Data* first, size_t first_count, const Data* second,
         size_t second_count) -> size_t
      {
        TEST_ASSERT(first != nullptr && first_count > 0U);
        TEST_ASSERT(second != nullptr && second_count > 0U);
        TEST_ASSERT((reinterpret_cast<uintptr_t>(first) % alignof(Data)) == 0U);
        TEST_ASSERT((reinterpret_cast<uintptr_t>(second) % alignof(Data)) == 0U);
        return first_count + second_count;
      });
  TEST_ASSERT(consumed == 4U);
}
}  // namespace

static_assert(!std::is_default_constructible_v<NoDefaultPayload>);
static_assert(std::is_trivially_copyable_v<NoDefaultPayload>);

void test_spsc_queue()
{
  // Batch copies that wrap at every split point: bytes, 4-byte payloads, and padded
  // slots (payload size not a multiple of its alignment).
  CheckWrappedBatch(1, 1);
  CheckWrappedBatch(4, 4);
  CheckWrappedBatch(3, 4);

  // Check plain-alloc (element_align <= sizeof(void*)) and aligned-alloc paths.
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

  // A batch popped into a null buffer is discarded.
  {
    LibXR::SPSCQueue<uint8_t> queue(4);
    const uint8_t data[3] = {1, 2, 3};
    TEST_ASSERT(queue.PushBatch(data, 3) == LibXR::ErrorCode::OK);
    TEST_ASSERT(queue.PopBatch(nullptr, 3) == LibXR::ErrorCode::OK);
    TEST_ASSERT(queue.Size() == 0);
  }

  // Batches pushed and popped by two threads keep their order across the ring end.
  {
    constexpr uint32_t TOTAL = 100000;
    LibXR::SPSCQueue<uint8_t> queue(13);
    LibXR::Thread producer;
    producer.Create<BatchProducerArg>(BatchProducerArg{&queue, TOTAL}, BatchProducerTask,
                                      "spsc_batch_prod", 1024,
                                      LibXR::Thread::Priority::REALTIME);

    uint8_t batch[5] = {};
    for (uint32_t received = 0, size = 1; received < TOTAL;)
    {
      size = LibXR::min(size, TOTAL - received);
      if (queue.PopBatch(batch, size) != LibXR::ErrorCode::OK)
      {
        LibXR::Thread::Yield();
        continue;
      }
      for (uint32_t index = 0; index < size; ++index)
      {
        TEST_ASSERT(batch[index] == static_cast<uint8_t>(received + index));
      }
      received += size;
      size = size % 5U + 1U;
    }
    TEST_ASSERT(producer.Join() == LibXR::ErrorCode::OK);
  }

  // Basic push/pop/peek behavior on a tiny queue.
  {
    Queue queue(4);
    uint32_t value = 0;

    TEST_ASSERT(queue.MaxSize() == 4);
    TEST_ASSERT(queue.Size() == 0);
    TEST_ASSERT(queue.EmptySize() == 4);
    TEST_ASSERT(queue.Pop(value) == LibXR::ErrorCode::EMPTY);

    TEST_ASSERT(queue.Push(11) == LibXR::ErrorCode::OK);
    TEST_ASSERT(queue.Push(22) == LibXR::ErrorCode::OK);
    TEST_ASSERT(queue.Peek(value) == LibXR::ErrorCode::OK);
    TEST_ASSERT(value == 11);
    TEST_ASSERT(queue.Pop(value) == LibXR::ErrorCode::OK);
    TEST_ASSERT(value == 11);
    TEST_ASSERT(queue.Pop(value) == LibXR::ErrorCode::OK);
    TEST_ASSERT(value == 22);
    TEST_ASSERT(queue.Pop(value) == LibXR::ErrorCode::EMPTY);
  }

  // Capacity 1 is valid and zero-length batches are no-ops.
  {
    Queue queue(1);
    uint32_t value = 0;
    uint32_t batch[1] = {33};

    TEST_ASSERT(queue.PushBatch(nullptr, 0) == LibXR::ErrorCode::OK);
    TEST_ASSERT(queue.PopBatch(nullptr, 0) == LibXR::ErrorCode::OK);
    TEST_ASSERT(queue.PeekBatch(nullptr, 0) == LibXR::ErrorCode::OK);

    TEST_ASSERT(queue.Push(11) == LibXR::ErrorCode::OK);
    TEST_ASSERT(queue.Push(22) == LibXR::ErrorCode::FULL);
    TEST_ASSERT(queue.Peek(value) == LibXR::ErrorCode::OK);
    TEST_ASSERT(value == 11);
    TEST_ASSERT(queue.Pop(value) == LibXR::ErrorCode::OK);
    TEST_ASSERT(value == 11);
    TEST_ASSERT(queue.Pop(value) == LibXR::ErrorCode::EMPTY);

    TEST_ASSERT(queue.PushBatch(batch, 1) == LibXR::ErrorCode::OK);
    TEST_ASSERT(queue.PopBatch(&value, 1) == LibXR::ErrorCode::OK);
    TEST_ASSERT(value == 33);
  }

  // Batch APIs, wraparound, writer callback, and reset behavior.
  {
    Queue queue(5);
    uint32_t initial[5] = {1, 2, 3, 4, 5};
    uint32_t readback[5] = {};

    TEST_ASSERT(queue.PushBatch(initial, 5) == LibXR::ErrorCode::OK);
    TEST_ASSERT(queue.PushBatch(initial, 1) == LibXR::ErrorCode::FULL);

    TEST_ASSERT(queue.PeekBatch(readback, 5) == LibXR::ErrorCode::OK);
    for (size_t index = 0; index < 5; ++index)
    {
      TEST_ASSERT(readback[index] == initial[index]);
    }

    TEST_ASSERT(queue.PopBatch(readback, 2) == LibXR::ErrorCode::OK);
    TEST_ASSERT(readback[0] == 1);
    TEST_ASSERT(readback[1] == 2);

    uint32_t wrap[2] = {6, 7};
    TEST_ASSERT(queue.PushBatch(wrap, 2) == LibXR::ErrorCode::OK);

    uint32_t expected[5] = {3, 4, 5, 6, 7};
    TEST_ASSERT(queue.PeekBatch(readback, 5) == LibXR::ErrorCode::OK);
    for (size_t index = 0; index < 5; ++index)
    {
      TEST_ASSERT(readback[index] == expected[index]);
    }

    queue.Reset();
    TEST_ASSERT(queue.Size() == 0);
    TEST_ASSERT(queue.Push(100) == LibXR::ErrorCode::OK);
    uint32_t value = 0;
    TEST_ASSERT(queue.Pop(value) == LibXR::ErrorCode::OK);
    TEST_ASSERT(value == 100);
    TEST_ASSERT(queue.Pop(value) == LibXR::ErrorCode::EMPTY);
  }

  // Normal Push/Pop remain byte-payload operations and do not require Data{}.
  {
    LibXR::SPSCQueue<NoDefaultPayload> queue(2);
    NoDefaultPayload pushed(88);
    NoDefaultPayload popped(0);

    TEST_ASSERT(queue.Push(pushed) == LibXR::ErrorCode::OK);
    TEST_ASSERT(queue.Pop(popped) == LibXR::ErrorCode::OK);
    TEST_ASSERT(popped.value == 88);
  }

  // Hold a producer after it writes an uncommitted slot, then reset from the consumer.
  {
    Queue queue(4);
    TEST_ASSERT(queue.Push(10U) == LibXR::ErrorCode::OK);
    TEST_ASSERT(queue.Push(11U) == LibXR::ErrorCode::OK);

    uint32_t value = 0U;
    TEST_ASSERT(queue.Pop(value) == LibXR::ErrorCode::OK);
    TEST_ASSERT(value == 10U);

    std::atomic<bool> producer_ready = false;
    std::atomic<bool> resume_producer = false;
    LibXR::Thread producer;
    producer.Create<ResetProducerArg>(
        ResetProducerArg{&queue, &producer_ready, &resume_producer}, ResetProducerTask,
        "spsc_reset", 1024, LibXR::Thread::Priority::REALTIME);

    while (!producer_ready.load(std::memory_order_acquire))
    {
      LibXR::Thread::Yield();
    }
    queue.Reset();
    resume_producer.store(true, std::memory_order_release);

    TEST_ASSERT(producer.Join() == LibXR::ErrorCode::OK);
    TEST_ASSERT(queue.Size() == 1U);
    TEST_ASSERT(queue.Pop(value) == LibXR::ErrorCode::OK);
    TEST_ASSERT(value == 99U);
    TEST_ASSERT(queue.Pop(value) == LibXR::ErrorCode::EMPTY);
  }

  // End-to-end producer/consumer handoff under sustained contention.
  {
    constexpr uint32_t TOTAL_ITEMS = 50000;
    Queue queue(8);
    std::atomic<bool> producer_done = false;
    LibXR::Thread producer;

    producer.Create<ProducerArg>(ProducerArg{&queue, TOTAL_ITEMS, &producer_done},
                                 ProducerTask, "spsc_prod", 1024,
                                 LibXR::Thread::Priority::REALTIME);

    for (uint32_t expected = 0; expected < TOTAL_ITEMS; ++expected)
    {
      uint32_t value = UINT32_MAX;
      while (queue.Pop(value) != LibXR::ErrorCode::OK)
      {
        LibXR::Thread::Yield();
      }
      TEST_ASSERT(value == expected);
    }

    while (!producer_done.load(std::memory_order_acquire))
    {
      LibXR::Thread::Yield();
    }
    TEST_ASSERT(producer.Join() == LibXR::ErrorCode::OK);
    uint32_t value = 0;
    TEST_ASSERT(queue.Pop(value) == LibXR::ErrorCode::EMPTY);
    TEST_ASSERT(queue.Size() == 0);
  }
}

void test_spsc_queue_contract()
{
#if defined(LIBXR_SYSTEM_POSIX_HOST)
  constexpr size_t MAX_SZ = std::numeric_limits<size_t>::max();
  struct BadCase
  {
    size_t element_size;
    size_t element_align;
    size_t capacity;
  };
  constexpr BadCase CASES[] = {
      {0U, 1U, 4U},
      {4U, 1U, 0U},
      {4U, 0U, 2U},
      {4U, 3U, 2U},
      {32U, alignof(std::max_align_t) * 2U, 2U},
      {MAX_SZ, 2U, 1U},
      {1U, 1U, MAX_SZ},
      {1U, 1U, MAX_SZ - alignof(std::max_align_t)},
  };
  for (const auto& c : CASES)
  {
    LibXRTest::ExpectRequireFailure(
        [&]
        {
          LibXR::SPSCQueueBase queue(c.element_size, c.element_align, c.capacity);
          UNUSED(queue);
        });
  }
#endif
}
