/**
 * @file test_gpio.hpp
 * @brief GPIO 接线回环与边沿中断测试 / Wired GPIO loopback and edge interrupt tests.
 */
#pragma once

#include <atomic>

#include "gpio.hpp"
#include "test_assert.hpp"
#include "thread.hpp"
#include "transfer_wait.hpp"

namespace LibXR::Test
{
namespace Detail
{
inline void WaitForGPIOLevel(GPIO& input, bool level, uint32_t settle_ms,
                             uint32_t timeout_ms)
{
  PollUntil(timeout_ms, [&]() { return input.Read() == level; });
  Thread::Sleep(settle_ms);
  TEST_ASSERT(input.Read() == level);
}
}  // namespace Detail

/**
 * @brief 反复检查推挽输出到输入的接线回环 / Repeatedly check push-pull loopback.
 * @param output 输出引脚 / Output pin.
 * @param input 输入引脚 / Input pin.
 * @param settle_ms 电平稳定观察间隔 / Settle observation interval (ms).
 * @param timeout_ms 每次等待上限 / Level wait deadline (ms).
 * @param iterations 循环次数 / Number of low/high cycles.
 */
inline void TestGPIO(GPIO& output, GPIO& input, uint32_t settle_ms = 1,
                     uint32_t timeout_ms = 1000, uint32_t iterations = 1000)
{
  TEST_ASSERT(&output != &input && iterations > 0 && settle_ms > 0 &&
              settle_ms < timeout_ms && timeout_ms < UINT32_MAX / 2U &&
              input.SetConfig({GPIO::Direction::INPUT, GPIO::Pull::NONE}) ==
                  ErrorCode::OK &&
              output.SetConfig({GPIO::Direction::OUTPUT_PUSH_PULL, GPIO::Pull::NONE}) ==
                  ErrorCode::OK);
  auto set_check = [&](bool lvl)
  {
    output.Write(lvl);
    Detail::WaitForGPIOLevel(input, lvl, settle_ms, timeout_ms);
  };
  for (uint32_t i = 0; i < iterations; ++i)
  {
    set_check(false);
    set_check(true);
  }
  set_check(false);
}

/** @brief 长期保留的 GPIO 中断测试对象 / Caller-retained GPIO interrupt test object. */
class GPIOInterruptTest
{
 public:
  /**
   * @brief 构造 GPIO 中断测试 / Construct GPIO interrupt test.
   * @param output 输出引脚 / Output pin.
   * @param input 输入引脚 / Input pin.
   * @param expected_in_isr 预期回调是否在 ISR 中执行 / Whether callbacks run in ISR.
   */
  GPIOInterruptTest(GPIO& output, GPIO& input, bool expected_in_isr)
      : output_(output), input_(input), expected_in_isr_(expected_in_isr)
  {
  }
  GPIOInterruptTest(const GPIOInterruptTest&) = delete;
  GPIOInterruptTest& operator=(const GPIOInterruptTest&) = delete;

  /**
   * @brief 检查指定边沿及禁用后的回调次数 / Check selected edges and disabled callbacks.
   * @param edge 边沿方向 / Rising, falling or both edges.
   * @param settle_ms 观察间隔 / Observation interval (ms).
   * @param timeout_ms 等待上限 / Wait deadline (ms).
   * @param iterations 循环次数 / Cycles per phase.
   */
  void Run(GPIO::Direction edge = GPIO::Direction::FALL_RISING_INTERRUPT,
           uint32_t settle_ms = 1, uint32_t timeout_ms = 1000, uint32_t iterations = 1000)
  {
    TEST_ASSERT(&output_ != &input_ && iterations > 0 && iterations <= UINT32_MAX / 2U &&
                settle_ms > 0 && settle_ms < timeout_ms && timeout_ms < UINT32_MAX / 2U &&
                (edge == GPIO::Direction::RISING_INTERRUPT ||
                 edge == GPIO::Direction::FALL_INTERRUPT ||
                 edge == GPIO::Direction::FALL_RISING_INTERRUPT));
    TEST_ASSERT(
        input_.DisableInterrupt() == ErrorCode::OK &&
        input_.SetConfig({GPIO::Direction::INPUT, GPIO::Pull::NONE}) == ErrorCode::OK &&
        output_.SetConfig({GPIO::Direction::OUTPUT_PUSH_PULL, GPIO::Pull::NONE}) ==
            ErrorCode::OK);
    const bool initial = edge == GPIO::Direction::FALL_INTERRUPT;
    output_.Write(initial);
    Detail::WaitForGPIOLevel(input_, initial, settle_ms, timeout_ms);

    auto cb = GPIO::Callback::Create(
        [](bool in_isr, GPIOInterruptTest* self)
        {
          if (in_isr != self->expected_in_isr_)
            self->bad_context_.store(1, std::memory_order_relaxed);
          self->calls_.fetch_add(1, std::memory_order_release);
        },
        this);
    TEST_ASSERT(input_.RegisterCallback(cb) == ErrorCode::OK &&
                input_.SetConfig({edge, GPIO::Pull::NONE}) == ErrorCode::OK &&
                input_.EnableInterrupt() == ErrorCode::OK);

    uint32_t expected = 0;
    CheckCalls(expected, settle_ms, timeout_ms);
    auto step_edge = [&](bool lvl, bool count_edge)
    {
      output_.Write(lvl);
      Detail::WaitForGPIOLevel(input_, lvl, settle_ms, timeout_ms);
      if (count_edge) ++expected;
      CheckCalls(expected, settle_ms, timeout_ms);
    };
    for (uint32_t i = 0; i < iterations; ++i)
      step_edge(!initial, true),
          step_edge(initial, edge == GPIO::Direction::FALL_RISING_INTERRUPT);
    TEST_ASSERT(input_.DisableInterrupt() == ErrorCode::OK);
    for (uint32_t i = 0; i < iterations; ++i)
      step_edge(true, false), step_edge(false, false);
  }

 private:
  void CheckCalls(uint32_t expected, uint32_t settle_ms, uint32_t timeout_ms)
  {
    Detail::WaitForAtomicEq(timeout_ms, calls_, expected, &bad_context_);
    Thread::Sleep(settle_ms);
    TEST_ASSERT(calls_.load(std::memory_order_acquire) == expected &&
                bad_context_.load(std::memory_order_relaxed) == 0);
  }
  GPIO &output_, &input_;
  const bool expected_in_isr_;
  std::atomic<uint32_t> calls_{0}, bad_context_{0};
};
}  // namespace LibXR::Test
