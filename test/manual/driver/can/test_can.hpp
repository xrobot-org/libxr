/**
 * @file test_can.hpp
 * @brief 经典 CAN 内部回环测试 / Classic CAN internal loopback test.
 */
#pragma once

#include <atomic>

#include "can.hpp"
#include "spsc_queue.hpp"
#include "test_assert.hpp"
#include "thread.hpp"
#include "transfer_wait.hpp"

namespace LibXR::Test
{
/** @brief 长期保留的 CAN 回环测试对象 / Caller-retained CAN loopback test object. */
class CANLoopbackTest
{
 public:
  explicit CANLoopbackTest(CAN& can) : can_(can)
  {
    auto cb = CAN::Callback::Create(
        [](bool, CANLoopbackTest* self, const CAN::ClassicPack& frame)
        {
          if (self->received_.Push(frame) != ErrorCode::OK)
            self->overflow_.store(1, std::memory_order_relaxed);
          self->calls_.fetch_add(1, std::memory_order_release);
        },
        this);
    can_.Register(cb, CAN::Type::STANDARD);
    can_.Register(cb, CAN::Type::EXTENDED);
    can_.Register(cb, CAN::Type::ERROR);
  }
  CANLoopbackTest(const CANLoopbackTest&) = delete;
  CANLoopbackTest& operator=(const CANLoopbackTest&) = delete;

  /**
   * @brief 逐帧发送并核对内部回环结果 / Send and verify internal loopback frame by frame.
   * @param timeout_ms 每帧接收上限 / Receive deadline (ms).
   * @param iterations 轮数（每轮 18 帧）/ Rounds (18 frames each).
   */
  void Run(uint32_t timeout_ms = 1000, uint32_t iterations = 1000)
  {
    TEST_ASSERT(timeout_ms > 0 && timeout_ms < UINT32_MAX / 2U && iterations > 0 &&
                iterations <= UINT32_MAX / 18U);
    CheckEmpty(0);
    uint32_t seq = 0;
    for (uint32_t round = 0; round < iterations; ++round)
      for (unsigned ext = 0; ext < 2; ++ext)
      {
        const uint32_t id_mask = ext ? 0x1FFFFFFFU : 0x7FFU;
        for (uint8_t len = 0; len <= 8; ++len)
        {
          CAN::ClassicPack sent{}, rx{};
          sent.type = ext ? CAN::Type::EXTENDED : CAN::Type::STANDARD;
          sent.id = (round == 0 && len < 2) ? (len == 0 ? 0U : id_mask)
                                            : (seq * 0x1F123BB5U) & id_mask;
          sent.dlc = len;
          for (uint8_t i = 0; i < len; ++i)
            sent.data[i] = static_cast<uint8_t>(seq + i * 29U);
          CheckEmpty(seq);
          TEST_ASSERT(can_.AddMessage(sent) == ErrorCode::OK);
          Detail::WaitForAtomicEq(timeout_ms, calls_, seq + 1U, &overflow_);
          TEST_ASSERT(received_.Pop(rx) == ErrorCode::OK && rx.type == sent.type &&
                      rx.id == sent.id && rx.dlc == len);
          for (uint8_t i = 0; i < len; ++i)
            TEST_ASSERT(rx.data[i] == static_cast<uint8_t>(seq + i * 29U));
          CheckEmpty(++seq);
        }
      }
    Thread::Sleep(1);
    CheckEmpty(seq);
  }

 private:
  void CheckEmpty(uint32_t expected_calls) const
  {
    TEST_ASSERT(calls_.load(std::memory_order_acquire) == expected_calls &&
                overflow_.load(std::memory_order_relaxed) == 0 && received_.Size() == 0);
  }
  CAN& can_;
  SPSCQueue<CAN::ClassicPack> received_{2};
  std::atomic<uint32_t> calls_{0}, overflow_{0};
};
}  // namespace LibXR::Test
