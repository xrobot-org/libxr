#pragma once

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

/**
 * @brief 提供静态全局的输入输出接口绑定与写会话管理 / STDIO interface for read and write
 * ports
 */
class STDIO
{
 public:
  // 共享的全局 stdio 绑定状态 / Shared global stdio binding state.
  // NOLINTBEGIN
  static inline ReadPort* read_ = nullptr;    ///< 读取端口 / Read port instance.
  static inline WritePort* write_ = nullptr;  ///< 写入端口 / Write port instance.
  static inline LibXR::Mutex* write_mutex_ =
      nullptr;  ///< 写入端口互斥锁 / Write port mutex.
  static inline LibXR::WritePort::Stream* write_stream_ =
      nullptr;  ///< 可选的外部托管写流 / Optional externally owned write stream.
                // NOLINTEND

  /**
   * @brief 获取或并发安全地懒初始化全局 `write_mutex_` / Get or thread-safely
   * lazy-initialize the global `write_mutex_`
   * @return 已就绪的全局写互斥锁指针 / Ready global write mutex pointer
   * @note 若首次调用时 `write_mutex_` 为空，仅允许一个调用方分配全局互斥锁并发布给其余
   *       调用方（绝不销毁已分配互斥锁，兼容 FreeRTOS `heap_1`）。不得与外部测试代码
   *       对 `STDIO::write_mutex_` 的非同步重绑并发执行。
   *       When `write_mutex_` is initially null, exactly one caller allocates and
   *       publishes the mutex while concurrent callers sleep briefly until published
   *       (never deletes an allocated mutex, preserving FreeRTOS `heap_1`
   *       compatibility). Must not race with unsynchronized test-harness rebinding of
   *       `STDIO::write_mutex_`.
   */
  [[nodiscard]] static LibXR::Mutex* EnsureWriteMutex();

 private:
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

  [[nodiscard]] static int WriteCompiledToStream(WritePort::Stream& stream,
                                                 LibXR::Mutex& write_mutex, void* context,
                                                 CompiledWriteFun write_fun);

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
