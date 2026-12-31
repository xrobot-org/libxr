/**
 * @file test_spsc_prefix.cpp
 * @brief 检查 SPSC 前缀读写的长度、顺序和发布时机。 /
 * Tests SPSC prefix lengths, order and publication timing.
 */

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <thread>
#include <vector>

#include "spsc_queue.hpp"
#include "test.hpp"
#include "test_assert.hpp"

namespace
{
using Queue = LibXR::SPSCQueue<uint32_t>;

void CheckContents(Queue& queue, const std::vector<uint32_t>& expected)
{
  TEST_ASSERT(queue.Size() == expected.size());
  for (uint32_t value : expected)
  {
    uint32_t actual = 0U;
    TEST_ASSERT(queue.Pop(actual) == LibXR::ErrorCode::OK && actual == value);
  }
  TEST_ASSERT(queue.Size() == 0U);
}

void FillQueue(Queue& queue, size_t offset, size_t used, std::vector<uint32_t>& expected)
{
  while (offset-- > 0U)
    TEST_ASSERT(queue.Push(0U) == LibXR::ErrorCode::OK &&
                queue.Pop() == LibXR::ErrorCode::OK);
  for (size_t i = 0U; i < used; ++i)
  {
    expected.push_back(static_cast<uint32_t>(10U + i));
    TEST_ASSERT(queue.Push(expected.back()) == LibXR::ErrorCode::OK);
  }
}

void CheckProducePrefix(size_t cap, size_t off, size_t used, size_t lim, size_t prefix)
{
  Queue queue(cap);
  std::vector<uint32_t> expected;
  FillQueue(queue, off, used, expected);
  const size_t offer = std::min(lim, cap - used);
  size_t calls = 0U;
  const size_t produced = queue.ProduceWithWriter(
      lim,
      [&](uint32_t* f, size_t fn, uint32_t* s, size_t sn)
      {
        ++calls;
        TEST_ASSERT(f != nullptr && fn > 0U && fn + sn == offer &&
                    (s == nullptr) == (sn == 0U) && queue.Size() == used);
        for (size_t i = 0U; i < prefix; ++i)
          (i < fn ? f[i] : s[i - fn]) = static_cast<uint32_t>(100U + i);
        return prefix;
      });
  TEST_ASSERT(produced == prefix && calls == (offer == 0U ? 0U : 1U));
  for (size_t i = 0U; i < prefix; ++i)
    expected.push_back(static_cast<uint32_t>(100U + i));
  CheckContents(queue, expected);
}

void CheckConsumePrefix(size_t cap, size_t off, size_t used, size_t lim, size_t prefix)
{
  Queue queue(cap);
  std::vector<uint32_t> expected;
  FillQueue(queue, off, used, expected);
  const size_t offer = std::min(lim, used);
  size_t calls = 0U;
  const size_t consumed = queue.ConsumeWithReader(
      lim,
      [&](const uint32_t* f, size_t fn, const uint32_t* s, size_t sn)
      {
        ++calls;
        TEST_ASSERT(f != nullptr && fn > 0U && fn + sn == offer &&
                    (s == nullptr) == (sn == 0U) && queue.Size() == used);
        for (size_t i = 0U; i < offer; ++i)
          TEST_ASSERT((i < fn ? f[i] : s[i - fn]) == expected[i]);
        return prefix;
      });
  TEST_ASSERT(consumed == prefix && calls == (offer == 0U ? 0U : 1U));
  expected.erase(expected.begin(), expected.begin() + prefix);
  CheckContents(queue, expected);
}

void TestEveryPrefix()
{
  for (size_t cap = 1U; cap <= 8U; ++cap)
    for (size_t off = 0U; off <= cap; ++off)
      for (size_t used = 0U; used <= cap; ++used)
        for (size_t lim = 0U; lim <= cap + 2U; ++lim)
        {
          for (size_t p = 0U; p <= std::min(lim, cap - used); ++p)
            CheckProducePrefix(cap, off, used, lim, p);
          for (size_t p = 0U; p <= std::min(lim, used); ++p)
            CheckConsumePrefix(cap, off, used, lim, p);
        }
}

void TestOppositeSideProgress()
{
  Queue queue(3U);
  auto prod = [&](uint32_t* f, size_t n1, uint32_t*, size_t n2)
  {
    uint32_t v = 0U;
    TEST_ASSERT(n1 == 3U && n2 == 0U && queue.Pop(v) == LibXR::ErrorCode::EMPTY);
    f[0] = 71U;
    return 1U;
  };
  TEST_ASSERT(queue.ProduceWithWriter(std::numeric_limits<size_t>::max(), prod) == 1U);
  auto cons1 = [&](const uint32_t* f, size_t n1, const uint32_t*, size_t n2)
  {
    TEST_ASSERT(n1 == 1U && n2 == 0U && f[0] == 71U &&
                queue.Push(72U) == LibXR::ErrorCode::OK);
    return 1U;
  };
  TEST_ASSERT(queue.ConsumeWithReader(3U, cons1) == 1U);
  CheckContents(queue, {72U});

  const uint32_t full[] = {1U, 2U, 3U};
  TEST_ASSERT(queue.PushBatch(static_cast<const uint32_t*>(nullptr), 0U) ==
                  LibXR::ErrorCode::OK &&
              queue.PushBatch(full, 3U) == LibXR::ErrorCode::OK);
  auto cons2 = [&](const uint32_t*, size_t, const uint32_t*, size_t)
  {
    TEST_ASSERT(queue.Push(99U) == LibXR::ErrorCode::FULL);
    return 2U;
  };
  TEST_ASSERT(queue.ConsumeWithReader(3U, cons2) == 2U &&
              queue.Push(99U) == LibXR::ErrorCode::OK);
  CheckContents(queue, {3U, 99U});
}

struct alignas(16) AlignedPayload
{
  uint32_t value;
};

void TestAlignedPayloadAndRawStride()
{
  LibXR::SPSCQueue<AlignedPayload> queue(3U);
  AlignedPayload p{0U};
  TEST_ASSERT(queue.Push(p) == LibXR::ErrorCode::OK &&
              queue.Push(p) == LibXR::ErrorCode::OK &&
              queue.Pop() == LibXR::ErrorCode::OK && queue.Pop() == LibXR::ErrorCode::OK);
  auto w_aligned = [](AlignedPayload* f, size_t n1, AlignedPayload* s, size_t n2)
  {
    TEST_ASSERT(n1 == 2U && n2 == 1U &&
                reinterpret_cast<uintptr_t>(f) % alignof(AlignedPayload) == 0U &&
                reinterpret_cast<uintptr_t>(s) % alignof(AlignedPayload) == 0U);
    f[0] = {11U};
    f[1] = {12U};
    s[0] = {13U};
    return 3U;
  };
  TEST_ASSERT(queue.ProduceWithWriter(3U, w_aligned) == 3U);
  for (uint32_t exp = 11U; exp <= 13U; ++exp)
    TEST_ASSERT(queue.Pop(p) == LibXR::ErrorCode::OK && p.value == exp);
  LibXR::SPSCQueueBase raw(3U, 4U, 2U);
  auto w_raw = [](void* f, size_t n1, void*, size_t n2)
  {
    TEST_ASSERT(n1 == 2U && n2 == 0U);
    auto* bytes = static_cast<uint8_t*>(f);
    for (size_t i = 0U; i < n1; ++i)
      for (size_t b = 0U; b < 3U; ++b) bytes[i * 4U + b] = static_cast<uint8_t>(i + 1U);
    return n1;
  };
  TEST_ASSERT(raw.ProduceWithWriter(2U, w_raw) == 2U);
  uint8_t payload[3]{};
  for (uint8_t exp = 1U; exp <= 2U; ++exp)
    TEST_ASSERT(raw.PopBytes(payload) == LibXR::ErrorCode::OK && payload[0] == exp &&
                payload[1] == exp && payload[2] == exp);
}

void TestConcurrentPrefixes()
{
  constexpr uint32_t TOTAL = 50000U;
  Queue queue(17U);
  std::thread producer(
      [&]
      {
        for (uint32_t next = 0U; next != TOTAL;)
        {
          const size_t n = queue.ProduceWithWriter(
              std::min<uint32_t>(11U, TOTAL - next),
              [&](uint32_t* f, size_t n1, uint32_t* s, size_t n2)
              {
                const size_t p = std::min<size_t>(n1 + n2, 1U + next % 7U);
                for (size_t i = 0U; i < p; ++i)
                  (i < n1 ? f[i] : s[i - n1]) = next + static_cast<uint32_t>(i);
                return p;
              });
          next += static_cast<uint32_t>(n);
          if (n == 0U) std::this_thread::yield();
        }
      });
  for (uint32_t exp = 0U; exp != TOTAL;)
  {
    const size_t n = queue.ConsumeWithReader(
        13U,
        [&](const uint32_t* f, size_t n1, const uint32_t* s, size_t n2)
        {
          const size_t p = std::min<size_t>(n1 + n2, 1U + exp % 5U);
          for (size_t i = 0U; i < p; ++i)
            TEST_ASSERT((i < n1 ? f[i] : s[i - n1]) == exp + i);
          return p;
        });
    exp += static_cast<uint32_t>(n);
    if (n == 0U) std::this_thread::yield();
  }
  producer.join();
  TEST_ASSERT(queue.Size() == 0U);
}
}  // namespace

void test_spsc_prefix()
{
  TestEveryPrefix();
  TestOppositeSideProgress();
  TestAlignedPayloadAndRawStride();
  TestConcurrentPrefixes();
}
