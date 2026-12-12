#include "libxr_system.hpp"

#include <emscripten.h>

#include <algorithm>
#include <cstring>
#include <vector>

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

static constexpr size_t webasm_stdio_queue_bytes = 4096;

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
    if (LibXR::STDIO::read_ && LibXR::STDIO::read_->Readable())
    {
      auto queue = LibXR::STDIO::read_->GetReadQueue(false);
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

  LibXR::STDIO::write_ = new LibXR::WritePort(32, webasm_stdio_queue_bytes);

  *LibXR::STDIO::write_ = write_fun;

  LibXR::STDIO::read_ = new LibXR::ReadPort(webasm_stdio_queue_bytes);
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
  // 先对当前已启用定时器统一折叠超出部分的相位（保留 SetCycle
  // 缩容后的首次到期清零语义），
  // 再延迟执行本轮到期回调，避免回调内新启动的下游定时器被补算启动前流逝时间。
  // Cap catch-up ticks per idle call to avoid callback storms after tab suspension;
  // fold skipped ms across currently enabled timers first (preserving SetCycle reset-on-
  // first-expiry semantics), then fire overdue callbacks so newly started timers do not
  // receive retroactive elapsed time.
  in_timer = true;
  const uint32_t ticks_to_process = std::min(elapsed, MAX_CATCHUP_TICKS);
  if (elapsed > MAX_CATCHUP_TICKS)
  {
    const uint32_t skipped = elapsed - MAX_CATCHUP_TICKS;
    std::vector<ControlBlock*> due_tasks;
    for (ControlBlock* pos = head_.load(std::memory_order_acquire);
         pos != &tail_sentinel_; pos = pos->next_.load(std::memory_order_acquire))
    {
      if (!pos->enable_ || pos->cycle_ == 0U)
      {
        continue;
      }
      const uint64_t to_first = (pos->count_ >= pos->cycle_)
                                    ? 1ULL
                                    : static_cast<uint64_t>(pos->cycle_ - pos->count_);
      if (skipped >= to_first)
      {
        const uint64_t rem = static_cast<uint64_t>(skipped) - to_first;
        pos->count_ = static_cast<uint32_t>(rem % pos->cycle_);
        if (pos->cycle_ > MAX_CATCHUP_TICKS)
        {
          due_tasks.push_back(pos);
        }
      }
      else
      {
        pos->count_ = static_cast<uint32_t>(pos->count_ + skipped);
      }
    }
    for (ControlBlock* pos : due_tasks)
    {
      if (pos->enable_)
      {
        pos->Run();
      }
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
