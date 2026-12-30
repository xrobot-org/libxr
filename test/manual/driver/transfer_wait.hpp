/**
 * @file transfer_wait.hpp
 * @brief 驱动测试共用的操作完成等待 / Operation completion waits shared by driver tests.
 *
 * 复用 MakeSync
 * 阻塞等待、回调通知和无通知提交（NONE），检查错误、超时及观测到的回调次数。 Reuse
 * MakeSync blocking waits, callback notifications and unnotified (NONE) submissions;
 * check errors, timeouts and observed callback counts. This helper does not submit
 * transfers by itself.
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

/** @brief 判断 ErrorCode 提交是否成功 / Check whether an ErrorCode submit succeeded. */
inline bool IsTransferOk(ErrorCode ec) { return ec == ErrorCode::OK; }

/** @brief 判断 AsyncRequest 提交是否成功 / Check whether an AsyncRequest was admitted. */
inline bool IsTransferOk(const AsyncRequest& req) { return req.Ok(); }

/** @brief 一组可复用的测试完成通知 / Reusable completion notifications for tests. */
class TransferTestCompletion
{
 public:
  explicit TransferTestCompletion(uint32_t timeout_ms)
      : callback_(Callback<ErrorCode>::Create(
            [](bool, TransferTestCompletion* self, ErrorCode result)
            {
              if (result != ErrorCode::OK)
              {
                self->failed_.store(1U, std::memory_order_relaxed);
              }
              // 最后一次访问上下文才发布完成；ISR 中不打印或断言。
              // Publish on the last context access; no logging or assertions in ISR.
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

  // 分开提交和等待，允许先挂接收再发送；同一实例须完成后才能再次提交。
  // Split submission from waiting to arm RX before TX; finish before reusing an instance.
  template <typename SubmitBlock, typename SubmitCallback>
  void Start(TransferMode mode, SubmitBlock&& submit_block, SubmitCallback&& submit_cb)
  {
    mode_ = mode;
    Check();
    if (mode_ == TransferMode::BLOCK)
    {
      TEST_ASSERT(IsTransferOk(submit_block()));
    }
    else if (mode_ == TransferMode::CALLBACK)
    {
      ++expected_calls_;
      TEST_ASSERT(IsTransferOk(submit_cb(callback_)));
    }
    else
    {
      TEST_ASSERT(mode_ == TransferMode::NONE);
      TEST_ASSERT(IsTransferOk(submit_cb(empty_callback_)));
    }
    started_ = Thread::GetTime();
  }

  void Wait()
  {
    for (;;)
    {
      bool done = (mode_ == TransferMode::BLOCK || mode_ == TransferMode::NONE);
      if (mode_ == TransferMode::CALLBACK)
      {
        const uint32_t calls = calls_.load(std::memory_order_acquire);
        TEST_ASSERT(calls <= expected_calls_);
        done = (calls == expected_calls_);
      }
      TEST_ASSERT(failed_.load(std::memory_order_relaxed) == 0U);
      // 同步完成或无通知提交直接继续；不要求必须观察到挂起状态。
      // Continue immediately for inline completion or unnotified NONE submission.
      if (done)
      {
        break;
      }
      TEST_ASSERT(Thread::GetTime() - started_ < timeout_ms_);
      Thread::Sleep(1);
    }
    Check();
  }

  void Check() const
  {
    TEST_ASSERT(calls_.load(std::memory_order_acquire) == expected_calls_);
    TEST_ASSERT(failed_.load(std::memory_order_relaxed) == 0U);
  }

 private:
  std::atomic<uint32_t> calls_{0U};
  std::atomic<uint32_t> failed_{0U};
  Callback<ErrorCode> callback_{};
  Callback<ErrorCode> empty_callback_{};
  uint32_t timeout_ms_ = 0U;
  uint32_t expected_calls_ = 0U;
  uint32_t started_ = 0U;
  TransferMode mode_ = TransferMode::BLOCK;
};
}  // namespace LibXR::Test::Detail
