/**
 * @file test_uart_config_stress.hpp
 * @brief UART 并发配置压力测试 / UART concurrent configuration stress test.
 */
#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>

#include "test_uart.hpp"

#if defined(LIBXR_NOT_SUPPORT_MUTI_THREAD)
#include "timer.hpp"
#endif

namespace LibXR::Test
{
/** @brief UART 配置压力测试同步上下文 / Caller-retained sync state for config stress. */
struct UARTConfigStressSync
{
  UARTTestSync io;
#if !defined(LIBXR_NOT_SUPPORT_MUTI_THREAD)
  Semaphore round_start{0}, round_done{0};
#endif
  explicit UARTConfigStressSync(UART& uart) : io(uart) {}
  UARTConfigStressSync(const UARTConfigStressSync&) = delete;
  UARTConfigStressSync& operator=(const UARTConfigStressSync&) = delete;
};

/** @brief 压力阶段的观测计数 / Observed counts from the stress phase. */
struct UARTConfigStressResult
{
  uint32_t config_ok = 0, config_busy = 0, during_read = 0;
  uint32_t write_ok = 0, write_rejected = 0, write_failed = 0;
  uint32_t read_ok = 0, read_timeout = 0;
};

/**
 * @brief 检查并发配置后的 UART 恢复 / Check UART recovery after concurrent configuration.
 * @param uart 已初始化的串口 / Initialized UART.
 * @param sync 压力测试同步上下文 / Caller-retained stress sync state.
 * @param tx 发送工作区 / TX work buffer.
 * @param rx 接收工作区 / RX work buffer.
 * @param configs 合法配置列表 / Legal configurations tried 1 ms apart.
 * @param stable_config 开始及结束时的固定配置 / Initial and final 8-bit configuration.
 * @param quiet_ms 停止干扰后线路排空时间 / Drain time after interference (ms).
 * @param stack_depth 辅助线程栈大小 / Helper thread stack size (bytes).
 * @param priority 辅助线程优先级 / Helper thread priority.
 * @param timeout_ms 超时上限 / Timeout limit (ms).
 * @param iterations 压力轮数 / Stress rounds.
 * @return 压力阶段统计 / Observed stress counts.
 */
inline UARTConfigStressResult TestUARTConfigStress(
    UART& uart, UARTConfigStressSync& sync, RawData tx, RawData rx,
    std::initializer_list<UART::Configuration> configs, UART::Configuration stable_config,
    uint32_t quiet_ms, size_t stack_depth,
    Thread::Priority priority = Thread::Priority::MEDIUM, uint32_t timeout_ms = 1000,
    uint32_t iterations = 100)
{
  TEST_ASSERT(sync.io.owner == &uart && iterations > 0U && configs.size() > 0U &&
              configs.size() <= UINT32_MAX / iterations && timeout_ms > 0U &&
              timeout_ms < UINT32_MAX / 2U && quiet_ms > 0U &&
              quiet_ms < UINT32_MAX / 2U && stable_config.data_bits == 8U &&
              uart.Read.Port() && uart.Write.Port() && uart.Read->Readable() &&
              uart.Write->Writable() && tx.size_ == rx.size_ &&
              tx.size_ <= uart.Read->Capacity() && tx.size_ <= uart.Write->Capacity());
#if !defined(LIBXR_NOT_SUPPORT_MUTI_THREAD)
  TEST_ASSERT(stack_depth > 0U && sync.round_start.Wait(0U) == ErrorCode::TIMEOUT &&
              sync.round_done.Wait(0U) == ErrorCode::TIMEOUT);
#else
  UNUSED(stack_depth);
  UNUSED(priority);
#endif
  Detail::CheckDisjointBuffers(tx.addr_, tx.size_, rx.addr_, rx.size_);
  TEST_ASSERT(uart.Read->Size() == 0U && uart.SetConfig(stable_config) == ErrorCode::OK);
  Thread::Sleep(quiet_ms);

  struct Context
  {
    UART& uart;
    std::initializer_list<UART::Configuration> configs;
    UARTConfigStressResult result{};
    size_t first_config = 0;
    uint32_t timeout_ms = 0, iterations = 0;
    std::atomic<uint32_t> reading{0}, tx_calls{0}, tx_failed{0}, bad_result{0};
#if defined(LIBXR_NOT_SUPPORT_MUTI_THREAD)
    std::atomic<uint32_t> step_pending{0};
#else
    Semaphore &round_start, &round_done;
    std::atomic<uint32_t> done{0};
#endif
    void RunConfigPass()
    {
      for (size_t i = 0, idx = first_config; i < configs.size();
           ++i, idx = (idx + 1 == configs.size()) ? 0 : idx + 1)
      {
        const bool is_r = reading.load(std::memory_order_acquire) != 0U;
        const auto ec = uart.SetConfig(configs.begin()[idx]);
        TEST_ASSERT(ec == ErrorCode::OK || ec == ErrorCode::BUSY);
        ++(ec == ErrorCode::OK ? result.config_ok : result.config_busy);
        if (is_r && reading.load(std::memory_order_acquire) != 0U) ++result.during_read;
        Thread::Sleep(1);
      }
    }
#if defined(LIBXR_NOT_SUPPORT_MUTI_THREAD)
  } ctx{uart, configs, {}, 0, timeout_ms, iterations};
  static std::atomic<Context*> active_ctx{nullptr};
  static Timer::TimerHandle th = nullptr;
  if (!th)
  {
    th = Timer::CreateTask<std::atomic<Context*>*>(
        [](std::atomic<Context*>* slot)
        {
          if (auto* s = slot->load(std::memory_order_acquire);
              s && s->step_pending.load(std::memory_order_acquire) != 0U)
          {
            s->RunConfigPass();
            s->step_pending.store(0U, std::memory_order_release);
          }
        },
        &active_ctx, 1U);
    Timer::Add(th);
  }
  TEST_ASSERT(active_ctx.exchange(&ctx, std::memory_order_acq_rel) == nullptr);
  Timer::Start(th);
#else
  } ctx{uart, configs, {},  0,   timeout_ms,       iterations,
        {0},  {0},     {0}, {0}, sync.round_start, sync.round_done};
  Thread worker;
  worker.Create<Context*>(
      &ctx,
      [](Context* s)
      {
        for (uint32_t r = 0; r < s->iterations; ++r)
        {
          TEST_ASSERT(s->round_start.Wait(s->timeout_ms) == ErrorCode::OK);
          s->RunConfigPass();
          s->round_done.Post();
        }
        s->done.store(1U, std::memory_order_release);
#if !defined(LIBXR_SYSTEM_POSIX_HOST)
        for (;;) Thread::Sleep(UINT32_MAX);
#endif
      },
      "xr_uart_stress", stack_depth, priority);
#endif

  auto cb = Callback<ErrorCode>::Create(
      [](bool, Context* s, ErrorCode ec)
      {
        if (ec == ErrorCode::FAILED)
          s->tx_failed.fetch_add(1U, std::memory_order_relaxed);
        else if (ec != ErrorCode::OK)
          s->bad_result.store(1U, std::memory_order_relaxed);
        s->tx_calls.fetch_add(1U, std::memory_order_release);
      },
      &ctx);
  const auto timeout = std::chrono::milliseconds(timeout_ms);
  auto check_tx = [&]()
  {
    const uint32_t c = ctx.tx_calls.load(std::memory_order_acquire);
    TEST_ASSERT(c <= ctx.result.write_ok && ctx.bad_result.load() == 0U);
    return c == ctx.result.write_ok;
  };
  for (uint32_t r = 0; r < iterations; ++r)
  {
    auto* sent = static_cast<uint8_t*>(tx.addr_);
    for (size_t i = 0; i < tx.size_; ++i) sent[i] = (i * 37U + r) & 0x7FU;
    const auto w = uart.Write({tx.addr_, tx.size_}, cb);
    TEST_ASSERT(w == ErrorCode::OK || w == ErrorCode::BUSY || w == ErrorCode::FULL);
    ++(w == ErrorCode::OK ? ctx.result.write_ok : ctx.result.write_rejected);
    ctx.first_config = r % configs.size();
#if defined(LIBXR_NOT_SUPPORT_MUTI_THREAD)
    ctx.step_pending.store(1U, std::memory_order_release);
#else
    ctx.round_start.Post();
#endif
    ctx.reading.store(1U, std::memory_order_release);
    const auto rec = sync.io.read.WithTimeout(timeout, rx);
    ctx.reading.store(0U, std::memory_order_release);
    TEST_ASSERT(rec == ErrorCode::OK || rec == ErrorCode::TIMEOUT);
    ++(rec == ErrorCode::OK ? ctx.result.read_ok : ctx.result.read_timeout);
#if defined(LIBXR_NOT_SUPPORT_MUTI_THREAD)
    Detail::PollUntil(timeout_ms, [&]() { return ctx.step_pending.load() == 0U; });
#else
    TEST_ASSERT(ctx.round_done.Wait(timeout_ms) == ErrorCode::OK);
#endif
    Detail::PollUntil(timeout_ms, check_tx);
  }
#if defined(LIBXR_NOT_SUPPORT_MUTI_THREAD)
  Timer::Stop(th);
  active_ctx.store(nullptr, std::memory_order_release);
#else
  Detail::PollUntil(timeout_ms, [&]() { return ctx.done.load() != 0U; });
#endif
  TEST_ASSERT(ctx.result.config_ok > 0U && ctx.result.during_read > 0U &&
              ctx.result.write_ok > 0U);
  auto set_stable = [&]()
  {
    const auto ec = uart.SetConfig(stable_config);
    TEST_ASSERT(ec == ErrorCode::OK || ec == ErrorCode::BUSY);
    return ec == ErrorCode::OK;
  };
  Detail::PollUntil(timeout_ms, set_stable);
  Thread::Sleep(quiet_ms);
  TEST_ASSERT(uart.Read->ClearQueuedData() == ErrorCode::OK);
  TestUARTLoopback(uart, sync.io, tx, rx, {tx.size_}, timeout_ms, 1);
  TEST_ASSERT(check_tx());
  ctx.result.write_failed = ctx.tx_failed.load(std::memory_order_relaxed);
  return ctx.result;
}
}  // namespace LibXR::Test
