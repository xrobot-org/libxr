#include "libxr_system.hpp"

#include <emscripten.h>

#include <algorithm>
#include <atomic>
#include <cstring>

#include "libxr_assert.hpp"
#include "libxr_def.hpp"
#include "libxr_rw.hpp"
#include "libxr_type.hpp"
#include "queue.hpp"
#include "semaphore.hpp"
#include "serialized_service.hpp"
#include "thread.hpp"
#include "timebase.hpp"
#include "timer.hpp"
#include "webasm_timebase.hpp"

static constexpr size_t WEBASM_STDIO_QUEUE_BYTES = 4096;

namespace
{
constexpr uint32_t EVENT_WRITE = 1U;
LibXR::SerializedService webasm_write_service;
}  // namespace

extern "C"
{
  // 接收 JavaScript 提供的输入字符串 / Receive an input string from JavaScript.
  void receive_input(const char* js_input)
  {
    if (auto* read = LibXR::STDIO::read_.load(std::memory_order_acquire);
        read != nullptr && read->Readable())
    {
      auto queue = read->GetReadQueue(false);
      const size_t size = strlen(js_input);
      const size_t accepted = std::min(size, queue.EmptySize());
      if (accepted != 0U)
      {
        [[maybe_unused]] const auto push_batch_result =
            queue.PushBatch(reinterpret_cast<const uint8_t*>(js_input), accepted);
        DEV_ASSERT(push_batch_result == LibXR::ErrorCode::OK);
      }
      queue.Publish();
    }
  }
}

void LibXR::PlatformInit()
{
  static LibXR::WebAsmTimebase libxr_webasm_timebase;

  auto write_fun = [](WritePort& port, bool in_isr)
  {
    webasm_write_service.Invoke(
        EVENT_WRITE, in_isr,
        [&port](uint32_t, bool owner_in_isr)
        {
          for (;;)
          {
            auto queue = port.GetWriteQueue(owner_in_isr);
            if (queue.Empty())
            {
              return;
            }

            const size_t offered = queue.AvailableSize();
            [[maybe_unused]] const size_t accepted = queue.PopWithWriter(
                offered,
                [](const uint8_t* first, size_t first_size, const uint8_t* second,
                   size_t second_size) -> size_t
                {
                  auto emit = [](const uint8_t* data, size_t size)
                  {
                    if (size == 0U)
                    {
                      return;
                    }
                    EM_ASM(
                        {
                          var ptr = $0;
                          var len = $1;
                          for (var i = 0; i < len; i++)
                          {
                            Module.put_char(String.fromCharCode(HEAPU8[ptr + i]));
                          }
                        },
                        reinterpret_cast<uintptr_t>(data), size);
                  };

                  emit(first, first_size);
                  emit(second, second_size);
                  return first_size + second_size;
                });
            DEV_ASSERT_FROM_CALLBACK(accepted == offered, owner_in_isr);
          }
        });
  };

  auto* stdio_write = new LibXR::WritePort(32, WEBASM_STDIO_QUEUE_BYTES);
  *stdio_write = write_fun;
  LibXR::STDIO::write_.store(stdio_write, std::memory_order_release);

  LibXR::STDIO::read_.store(new LibXR::ReadPort(WEBASM_STDIO_QUEUE_BYTES),
                            std::memory_order_release);
}

void LibXR::Timer::RefreshTimerInIdle()
{
  static bool in_timer = false;
  if (in_timer)
  {
    return;
  }

  constexpr uint32_t MAX_CATCHUP_TICKS = 50U;
  static auto last_refresh_time = Timebase::GetMilliseconds();

  const auto now = Timebase::GetMilliseconds();
  const uint32_t elapsed = static_cast<uint32_t>(now - last_refresh_time);
  if (elapsed == 0U)
  {
    return;
  }

  // 限制单次空闲调用的追赶 tick 数，避免浏览器标签页挂起恢复后回调风暴阻塞事件循环；
  // 超出部分累加进各启用任务的 count_ 并饱和到 cycle_ - 1：未到期任务保留准确进度，
  // 已到期任务在尾部首个 tick 补发一次并丢弃多余跨周期余量（不保持原始相位）。
  // Cap catch-up ticks per idle call to avoid callback storms after tab suspension;
  // fold skipped elapsed ms into each enabled task's count_ saturated at cycle_ - 1 so
  // non-due tasks keep exact progress and overdue tasks fire once without keeping excess
  // remainder phase.
  in_timer = true;
  const uint32_t ticks_to_process = std::min(elapsed, MAX_CATCHUP_TICKS);
  if (elapsed > MAX_CATCHUP_TICKS)
  {
    const uint32_t skipped = elapsed - MAX_CATCHUP_TICKS;
    for (ControlBlock* pos = head_.load(std::memory_order_acquire);
         pos != &tail_sentinel_; pos = pos->next_.load(std::memory_order_acquire))
    {
      if (!pos->enable_ || pos->cycle_ == 0U)
      {
        continue;
      }
      const uint64_t advanced = static_cast<uint64_t>(pos->count_) + skipped;
      pos->count_ = (advanced >= pos->cycle_) ? (pos->cycle_ - 1U)
                                              : static_cast<uint32_t>(advanced);
    }
    last_refresh_time =
        MillisecondTimestamp(static_cast<uint32_t>(now) - MAX_CATCHUP_TICKS);
  }

  for (uint32_t i = 0U; i < ticks_to_process; ++i)
  {
    last_refresh_time =
        MillisecondTimestamp(static_cast<uint32_t>(last_refresh_time) + 1U);
    Timer::Refresh();
  }
  in_timer = false;
}
