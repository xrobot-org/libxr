#pragma once

#include <atomic>
#include <cstddef>
#include <string_view>
#include <tuple>
#include <utility>

#include "mutex.hpp"
#include "print.hpp"
#include "read_port.hpp"
#include "write_port.hpp"

namespace LibXR
{

#ifndef __DOXYGEN__
struct StdioTestPeer;
#endif

/**
 * @brief 提供静态全局的输入输出接口绑定与写会话管理 / STDIO interface for read and write
 * ports
 */
class STDIO
{
 public:
  // 共享的全局 stdio 绑定状态 / Shared global stdio binding state.
  // NOLINTBEGIN
  static inline std::atomic<ReadPort*> read_{
      nullptr};  ///< 读取端口 / Read port instance.
  static inline std::atomic<WritePort*> write_{
      nullptr};  ///< 写入端口 / Write port instance.
  // NOLINTEND

  /**
   * @brief 获取或并发安全地懒初始化全局写互斥锁 / Get or thread-safely lazy-initialize
   *        the global write mutex
   * @return 已就绪的全局写互斥锁指针 / Ready global write mutex pointer
   * @note 若首次调用时互斥锁为空，仅允许一个调用方分配并发布给其余调用方（绝不销毁已分配
   *       互斥锁，兼容 FreeRTOS `heap_1`）。
   *       When the mutex is initially null, exactly one caller allocates and publishes
   *       it while concurrent callers sleep briefly until published (never deletes an
   *       allocated mutex, preserving FreeRTOS `heap_1` compatibility).
   */
  [[nodiscard]] static LibXR::Mutex* EnsureWriteMutex();

 private:
#ifndef __DOXYGEN__
  friend struct StdioTestPeer;
#endif
  static inline std::atomic<LibXR::Mutex*> write_mutex_{nullptr};

  /// @brief STDIO 编译格式会话的流式截断输出端 / Stream-backed truncating sink for STDIO
  class CompiledSink
  {
   public:
    explicit CompiledSink(WritePort::Stream& stream);

    /// @brief 追加文本切片（超限按剩余容量截断） / Append chunk (truncates to capacity)
    [[nodiscard]] ErrorCode Write(std::string_view chunk);

    [[nodiscard]] size_t RetainedSize() const { return retained_size_; }

   private:
    WritePort::Stream& stream_;
    size_t retained_size_ = 0;
    bool saturated_ = false;
  };

  using CompiledWriteFun = ErrorCode (*)(void* context, CompiledSink& sink);

  template <typename CompiledFormat, typename... Args>
  struct CompiledCall
  {
    const CompiledFormat& format;
    std::tuple<Args&&...> args;

    [[nodiscard]] static ErrorCode Write(void* context, CompiledSink& sink)
    {
      auto& compiled_call = *static_cast<CompiledCall*>(context);
      return std::apply(
          [&](auto&&... unpacked) -> ErrorCode
          {
            return Print::Write(sink, compiled_call.format,
                                std::forward<decltype(unpacked)>(unpacked)...);
          },
          compiled_call.args);
    }
  };

  [[nodiscard]] static int WriteCompiledSession(LibXR::Mutex& write_mutex, void* context,
                                                CompiledWriteFun write_fun);

  template <typename Call>
  [[nodiscard]] static int RunCompiledSession(Call& call)
  {
    LibXR::Mutex* write_mutex = BeginWriteSession();
    if (write_mutex == nullptr)
    {
      return -1;
    }

    return WriteCompiledSession(*write_mutex, &call, &Call::Write);
  }

  template <typename CompiledFormat, typename... Args>
  [[nodiscard]] static int RunCompiled(const CompiledFormat& format, Args&&... args)
  {
    CompiledCall<CompiledFormat, Args...> call{
        format, std::forward_as_tuple(std::forward<Args>(args)...)};
    return RunCompiledSession(call);
  }

  [[nodiscard]] static LibXR::Mutex* BeginWriteSession();

  [[nodiscard]] static int FinishWriteSession(WritePort::Stream& stream,
                                              LibXR::Mutex& write_mutex,
                                              size_t retained_size,
                                              ErrorCode format_result);

 public:
  /// @brief 按编译期 brace 字面量打印到 STDIO（返回提交字节数，失败返回 `-1`） /
  ///        Print compile-time brace literal to STDIO (bytes committed, or `-1` on error)
  template <Print::Text Source, typename... Args>
  static int Print(Args&&... args)
  {
    constexpr LibXR::Format<Source> FORMAT{};
    return RunCompiled(FORMAT, std::forward<Args>(args)...);
  }

  /// @brief 按编译期 printf 字面量打印到 STDIO（返回提交字节数，失败返回 `-1`） /
  ///        Print compile-time printf literal to STDIO (bytes committed, or `-1` on
  ///        error)
  template <Print::Text Source, typename... Args>
  static int Printf(Args&&... args)
  {
    constexpr auto FORMAT = Print::Printf::Build<Source>();
    return RunCompiled(FORMAT, std::forward<Args>(args)...);
  }
};

}  // namespace LibXR
