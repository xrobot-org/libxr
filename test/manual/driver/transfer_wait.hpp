/**
 * @file transfer_wait.hpp
 * @brief 驱动测试共用的操作完成等待与缓冲区辅助 / Shared completion waits and buffer
 * helpers.
 */
#pragma once

#include <atomic>
#include <cstdint>
#include <utility>

#include "async_request.hpp"
#include "libxr_cb.hpp"
#include "test_assert.hpp"
#include "thread.hpp"

namespace LibXR::Test::Detail
{
/** @brief 测试提交完成模式 / Completion mode for driver test submissions. */
enum class TransferMode : uint8_t
{
  BLOCK = 0U,     ///< 通过 MakeSync 阻塞等待完成 / Blocking wait via MakeSync.
  CALLBACK = 1U,  ///< 异步回调通知完成 / Asynchronous callback notification.
  NONE = 2U       ///< 无通知提交，仅检查接纳 / Unnotified submission; admission only.
};

inline bool IsTransferOk(ErrorCode ec) { return ec == ErrorCode::OK; }
inline bool IsTransferOk(const AsyncRequest& req) { return req.Ok(); }

inline void CheckDisjointBuffers(const void* a, size_t a_size, const void* b,
                                 size_t b_size)
{
  TEST_ASSERT(a != nullptr && b != nullptr && a_size > 0U && b_size > 0U);
  const auto ab = reinterpret_cast<uintptr_t>(a), bb = reinterpret_cast<uintptr_t>(b);
  TEST_ASSERT(ab >= bb ? ab - bb >= b_size : bb - ab >= a_size);
}

template <typename Pred>
inline void PollUntilFrom(uint32_t start, uint32_t timeout_ms, Pred&& pred)
{
  for (; !pred(); Thread::Sleep(1)) TEST_ASSERT(Thread::GetTime() - start < timeout_ms);
}

template <typename Pred>
inline void PollUntil(uint32_t timeout_ms, Pred&& pred)
{
  PollUntilFrom(Thread::GetTime(), timeout_ms, std::forward<Pred>(pred));
}

template <typename T>
inline void WaitForAtomicEqFrom(uint32_t start, uint32_t timeout_ms,
                                const std::atomic<T>& val, T expected,
                                const std::atomic<uint32_t>* err = nullptr)
{
  PollUntilFrom(start, timeout_ms,
                [&]()
                {
                  const T c = val.load(std::memory_order_acquire);
                  TEST_ASSERT((!err || err->load(std::memory_order_relaxed) == 0U) &&
                              c <= expected);
                  return c == expected;
                });
}

template <typename T>
inline void WaitForAtomicEq(uint32_t timeout_ms, const std::atomic<T>& val, T expected,
                            const std::atomic<uint32_t>* err = nullptr)
{
  WaitForAtomicEqFrom(Thread::GetTime(), timeout_ms, val, expected, err);
}

template <typename Gen>
inline void FillPatternPair(void* tx, void* rx, size_t len, Gen&& gen)
{
  auto* s = static_cast<uint8_t*>(tx);
  auto* r = static_cast<uint8_t*>(rx);
  for (size_t i = 0; i < len; ++i)
  {
    const uint8_t v = gen(i);
    s[i] = v;
    r[i] = static_cast<uint8_t>(~v);
  }
}

/** @brief 一组可复用的测试完成通知 / Reusable completion notifications for tests. */
class TransferTestCompletion
{
 public:
  explicit TransferTestCompletion(uint32_t timeout_ms)
      : callback_(Callback<ErrorCode>::Create(
            [](bool, TransferTestCompletion* self, ErrorCode result)
            {
              if (result != ErrorCode::OK)
                self->failed_.store(1U, std::memory_order_relaxed);
              self->calls_.fetch_add(1U, std::memory_order_release);
            },
            this)),
        timeout_ms_(timeout_ms)
  {
    TEST_ASSERT(timeout_ms > 0U && timeout_ms < UINT32_MAX / 2U);
  }

  template <typename SubmitBlock, typename SubmitCallback>
  void Run(TransferMode mode, SubmitBlock&& submit_block, SubmitCallback&& submit_cb)
  {
    Start(mode, std::forward<SubmitBlock>(submit_block),
          std::forward<SubmitCallback>(submit_cb));
    Wait();
  }

  template <typename SubmitBlock, typename SubmitCallback>
  void Start(TransferMode mode, SubmitBlock&& submit_block, SubmitCallback&& submit_cb)
  {
    mode_ = mode;
    Check();
    if (mode_ == TransferMode::BLOCK)
      TEST_ASSERT(IsTransferOk(submit_block()));
    else if (mode_ == TransferMode::CALLBACK)
    {
      ++expected_calls_;
      TEST_ASSERT(IsTransferOk(submit_cb(callback_)));
    }
    else
    {
      TEST_ASSERT(mode_ == TransferMode::NONE &&
                  IsTransferOk(submit_cb(empty_callback_)));
    }
    started_ = Thread::GetTime();
  }

  void Wait()
  {
    if (mode_ == TransferMode::CALLBACK)
      WaitForAtomicEqFrom(started_, timeout_ms_, calls_, expected_calls_, &failed_);
    Check();
  }

  void Check() const
  {
    TEST_ASSERT(calls_.load(std::memory_order_acquire) == expected_calls_ &&
                failed_.load(std::memory_order_relaxed) == 0U);
  }

 private:
  std::atomic<uint32_t> calls_{0U}, failed_{0U};
  Callback<ErrorCode> callback_{}, empty_callback_{};
  uint32_t timeout_ms_ = 0U, expected_calls_ = 0U, started_ = 0U;
  TransferMode mode_ = TransferMode::BLOCK;
};
}  // namespace LibXR::Test::Detail
