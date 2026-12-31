/**
 * @file test_double_buffer.cpp
 * @brief 检查双缓冲区初始化、状态标记和切换。 /
 * Tests double-buffer initialization, staging flags and switching.
 */

#include <cstring>

#include "double_buffer.hpp"
#include "libxr_def.hpp"
#include "libxr_type.hpp"
#include "test.hpp"
#include "test_assert.hpp"

void test_double_buffer()
{
  alignas(size_t) uint8_t buff[128] = {};
  LibXR::RawData raw(buff, sizeof(buff));

  LibXR::DoubleBuffer init_later;
  init_later.Init(raw);
  TEST_ASSERT(
      init_later.Size() == 64 &&
      reinterpret_cast<uintptr_t>(init_later.ActiveBuffer()) % alignof(size_t) == 0U &&
      reinterpret_cast<uintptr_t>(init_later.PendingBuffer()) % alignof(size_t) == 0U);

  LibXR::DoubleBuffer empty;
  empty.Init(LibXR::RawData(nullptr, 0));
  TEST_ASSERT(empty.Size() == 0 && empty.ActiveBuffer() == nullptr &&
              empty.PendingBuffer() == nullptr && !empty.HasPending());
  empty.SetPendingLength(0);
  empty.EnablePending();
  TEST_ASSERT(empty.HasPending() && empty.GetPendingLength() == 0);
  empty.Switch();
  TEST_ASSERT(!empty.HasPending() && empty.ActiveBuffer() == nullptr);

  LibXR::DoubleBuffer buffer(raw);
  TEST_ASSERT(buffer.Size() == 64 && buffer.Buffer(0) == buff &&
              buffer.Buffer(1) == buff + 64 && !buffer.HasPending() &&
              buffer.GetPendingLength() == 0 && buffer.GetActiveLength() == 0);

  uint8_t test_data[16];
  for (int i = 0; i < 16; ++i) test_data[i] = static_cast<uint8_t>(i);
  std::memcpy(buffer.PendingBuffer(), test_data, 16);
  buffer.SetPendingLength(16);
  TEST_ASSERT(buffer.GetPendingLength() == 0);
  buffer.EnablePending();
  TEST_ASSERT(buffer.HasPending() && buffer.GetPendingLength() == 16 &&
              std::memcmp(buffer.PendingBuffer(), test_data, 16) == 0);

  const size_t pending_len = buffer.GetPendingLength();
  buffer.Switch();
  buffer.SetActiveLength(pending_len);
  TEST_ASSERT(!buffer.HasPending() && buffer.GetActiveLength() == 16 &&
              buffer.ActiveBuffer() == buff + 64 &&
              std::memcmp(buffer.ActiveBuffer(), test_data, 16) == 0);

  for (int i = 0; i < 10; ++i) test_data[i] = static_cast<uint8_t>(i + 100);
  std::memcpy(buffer.PendingBuffer(), test_data, 10);
  buffer.SetPendingLength(10);
  buffer.EnablePending();
  TEST_ASSERT(std::memcmp(buffer.PendingBuffer(), test_data, 10) == 0);
  buffer.Switch();
  TEST_ASSERT(buffer.ActiveBuffer() == buff);
  buffer.FlipActiveBlock();
  TEST_ASSERT(buffer.ActiveBuffer() == buff + 64);
  buffer.Reset();
  TEST_ASSERT(buffer.ActiveBuffer() == buff && !buffer.HasPending() &&
              buffer.GetActiveLength() == 0 && buffer.GetPendingLength() == 0);
}
