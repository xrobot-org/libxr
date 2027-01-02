#include "stdio.hpp"

#include <atomic>
#include <cstdint>
#include <limits>

#include "thread.hpp"

using namespace LibXR;

// STDIO 编译格式桥接层 / STDIO compiled-format bridge.
STDIO::CompiledSink::CompiledSink(WritePort::Stream& stream) : stream_(stream) {}

ErrorCode STDIO::CompiledSink::Write(std::string_view chunk)
{
  if (saturated_ || chunk.empty())
  {
    return ErrorCode::OK;
  }

  auto ec = stream_.Acquire();
  if (ec != ErrorCode::OK)
  {
    return ec;
  }

  size_t copy_size = chunk.size();
  size_t stream_writable = stream_.EmptySize();
  if (copy_size > stream_writable)
  {
    copy_size = stream_writable;
  }

  if (copy_size == 0)
  {
    saturated_ = true;
    return ErrorCode::OK;
  }

  // copy_size <= chunk.size(); substr would link the libstdc++ exception support.
  ec = stream_.Write(std::string_view(chunk.data(), copy_size));
  if (ec != ErrorCode::OK)
  {
    return ec;
  }

  retained_size_ += copy_size;
  if (copy_size != chunk.size() || stream_.EmptySize() == 0)
  {
    saturated_ = true;
  }
  return ErrorCode::OK;
}

LibXR::Mutex* STDIO::EnsureWriteMutex()
{
  auto* const creating =
      reinterpret_cast<LibXR::Mutex*>(static_cast<uintptr_t>(1));  // NOLINT

  for (;;)
  {
    LibXR::Mutex* mutex = write_mutex_.load(std::memory_order_acquire);
    if (mutex != nullptr && mutex != creating)
    {
      return mutex;
    }

    if (mutex == nullptr &&
        write_mutex_.compare_exchange_strong(mutex, creating, std::memory_order_acq_rel,
                                             std::memory_order_acquire))
    {
#if defined(__cpp_exceptions)
      try
      {
        mutex = new LibXR::Mutex();
      }
      catch (...)
      {
        write_mutex_.store(nullptr, std::memory_order_release);
        throw;
      }
#else
      mutex = new LibXR::Mutex();
#endif
      write_mutex_.store(mutex, std::memory_order_release);
      return mutex;
    }

    // 固定优先级 RTOS
    // 下必须挂起等待至少一个节拍，避免高优先级任务空转饿死低优先级创建者。 Fixed-priority
    // RTOS backends require sleeping so a high-priority waiter cannot starve a
    // lower-priority creator preempted before publishing the mutex.
    Thread::Sleep(1U);
  }
}

LibXR::Mutex* STDIO::BeginWriteSession()
{
  WritePort* write = write_.load(std::memory_order_acquire);
  if (write == nullptr || !write->Writable())
  {
    return nullptr;
  }

  LibXR::Mutex* mutex = EnsureWriteMutex();
  if (mutex->Lock() != ErrorCode::OK)
  {
    return nullptr;
  }

  return mutex;
}

int STDIO::WriteCompiledSession(LibXR::Mutex& write_mutex, void* context,
                                CompiledWriteFun write_fun)
{
  DEV_ASSERT(write_fun != nullptr);

  WritePort* write = write_.load(std::memory_order_acquire);
  if (write == nullptr || !write->Writable())
  {
    write_mutex.Unlock();
    return -1;
  }

  WritePort::Stream stream(write, {}, false);
  CompiledSink sink(stream);
  auto ec = write_fun(context, sink);
  return FinishWriteSession(stream, write_mutex, sink.RetainedSize(), ec);
}

int STDIO::FinishWriteSession(WritePort::Stream& stream, LibXR::Mutex& write_mutex,
                              size_t retained_size, ErrorCode format_result)
{
  // 基于 Stream 的 STDIO 现在明确采用“前缀保留”语义：格式化失败时，
  // 本会话已保留的字节仍然提交，不再尝试伪回滚。
  // Stream-backed STDIO is now explicitly prefix-preserving on formatting
  // failure: any bytes already retained in this session are committed instead
  // of being pseudo-rolled-back.
  auto ec = stream.Commit();

  write_mutex.Unlock();

  if (format_result != ErrorCode::OK || ec != ErrorCode::OK ||
      retained_size > static_cast<size_t>(std::numeric_limits<int>::max()))
  {
    return -1;
  }

  return static_cast<int>(retained_size);
}
