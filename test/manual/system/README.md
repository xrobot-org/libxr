# 系统手动测试 / Manual System Tests

本目录提供在目标 RTOS 上运行的并发原语与定时器测试，不适用于 `Thread::Create` 同步执行的裸机后端。

This directory provides concurrency and timer tests for target RTOS backends. It does not support bare-metal backends where `Thread::Create` runs synchronously.

## 调用前提与示例 / Preconditions and Usage

先完成系统初始化，再从普通任务上下文调用；`TestThread`、`TestSemaphore` 与 `TestMutex` 各创建一个辅助线程并在 RTOS 上保持休眠不回收，因此每项测试只应调用一次，可通过增大 `iterations` 延长压测。`TimerTest` 对象须保持地址不变至系统复位，且 `Run()` 仅调用一次。

Initialize the system before calling from normal task context. `TestThread`, `TestSemaphore`, and `TestMutex` each spawn one helper thread that remains parked on RTOS without reclamation, so invoke each once and increase `iterations` for longer runs. Keep `TimerTest` at a stable address until reset and call `Run()` once.

```cpp
#include "mutex/test_mutex.hpp"
#include "semaphore/test_semaphore.hpp"
#include "thread/test_thread.hpp"
#include "timer/test_timer.hpp"

void RunSystemTests()
{
  constexpr uint32_t tick_ms = 1;       // 按调度 tick 毫秒数向上取整 / Scheduler tick in ms.
  constexpr size_t stack_depth = 2048;  // 字节，ESP32/Linux 可设为 4096 / Bytes; 4096 on ESP32/Linux.
  LibXR::Test::TestThread(tick_ms, stack_depth);
  LibXR::Test::TestSemaphore(tick_ms, stack_depth);
  LibXR::Test::TestMutex(stack_depth);

  static LibXR::Test::TimerTest timer_test;
  timer_test.Run();
}
```

## 检查项目与预期结果 / Checks and Expected Behavior

| 入口 / Entry | 检查内容 / Checks | 预期结果 / Expected Behavior |
| --- | --- | --- |
| `TestThread` | 变长 `Sleep` 与连续周期 `SleepUntil` / Variable `Sleep` and periodic `SleepUntil` | 耗时与唤醒时间戳满足 tick 容差，正常返回 / Elapsed time and wakeups satisfy tick tolerances |
| `TestSemaphore` | 超时、回调发帖与交错批量通知 / Timeout, callback post, and interleaved batches | 无丢通知或多余唤醒，正常返回 / Zero lost or spurious wakeups |
| `TestMutex` | `TryLock` 互斥争用与双线程共享计数 / `TryLock` contention and shared counter | 无临界区重叠，共享计数准确递增 / Zero critical-section overlap; exact count |
| `TimerTest::Run` | 周期触发与回调内自停 / Periodic firing and self-stop inside callback | 精确触发 `callbacks` 次，停止后 4 个周期内无额外回调 / Exact `callbacks` fires; quiet after stop |
