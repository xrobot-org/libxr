#include "libxr_system.hpp"

#include <emscripten.h>

#include <algorithm>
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
  // 超出部分借助 ControlBlock 内部标记按最先到期时刻最多推进 MAX_CATCHUP_TICKS 个
  // 事件步（每个长周期定时器最多触发一次），其余按余量静音折叠，实现零堆分配 O(N)。
  // Cap catch-up ticks per idle call to avoid callback storms after tab suspension;
  // advance skipped ms chronologically across at most MAX_CATCHUP_TICKS expiry events
  // using an in-block mark (at most one firing per timer, deterministic O(N), zero heap
  // allocation) and silently fold any remaining excess by cycle remainder.
  in_timer = true;
  const uint32_t ticks_to_process = std::min(elapsed, MAX_CATCHUP_TICKS);
  if (elapsed > MAX_CATCHUP_TICKS)
  {
    uint32_t rem_skip = elapsed - MAX_CATCHUP_TICKS;
    auto advance_silent = [](uint32_t delta)
    {
      if (delta == 0U)
      {
        return;
      }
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
        if (delta >= to_first)
        {
          const uint64_t rem = static_cast<uint64_t>(delta) - to_first;
          pos->count_ = static_cast<uint32_t>(rem % pos->cycle_);
        }
        else
        {
          pos->count_ = static_cast<uint32_t>(pos->count_ + delta);
        }
      }
    };

    uint32_t event_steps = 0U;
    while (rem_skip > 0U && event_steps < MAX_CATCHUP_TICKS)
    {
      uint32_t step = rem_skip;
      bool any_due = false;
      for (ControlBlock* pos = head_.load(std::memory_order_acquire);
           pos != &tail_sentinel_; pos = pos->next_.load(std::memory_order_acquire))
      {
        if (!pos->enable_ || pos->cycle_ <= MAX_CATCHUP_TICKS ||
            pos->catchup_fired_ != 0U)
        {
          continue;
        }
        const uint32_t to_first =
            (pos->count_ >= pos->cycle_) ? 1U : (pos->cycle_ - pos->count_);
        if (to_first <= step)
        {
          step = to_first;
          any_due = true;
        }
      }
      if (!any_due)
      {
        break;
      }
      advance_silent(step - 1U);
      for (ControlBlock* pos = head_.load(std::memory_order_acquire);
           pos != &tail_sentinel_; pos = pos->next_.load(std::memory_order_acquire))
      {
        if (!pos->enable_ || pos->cycle_ == 0U)
        {
          continue;
        }
        pos->count_++;
        if (pos->count_ >= pos->cycle_)
        {
          pos->count_ = 0U;
          if (pos->cycle_ > MAX_CATCHUP_TICKS && pos->catchup_fired_ == 0U)
          {
            pos->catchup_fired_ = 1U;
            pos->Run();
          }
        }
      }
      rem_skip -= step;
      ++event_steps;
    }
    if (rem_skip > 0U)
    {
      advance_silent(rem_skip);
    }
    for (ControlBlock* pos = head_.load(std::memory_order_acquire);
         pos != &tail_sentinel_; pos = pos->next_.load(std::memory_order_acquire))
    {
      pos->catchup_fired_ = 0U;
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
