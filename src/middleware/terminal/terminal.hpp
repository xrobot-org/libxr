#pragma once

#include <array>
#include <atomic>
#include <cctype>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <utility>

#include "libxr_rw.hpp"
#include "ramfs.hpp"

namespace LibXR
{

/**
 * @brief 基于 RamFS 的命令行终端 / Command-line terminal backed by RamFS.
 * @tparam READ_BUFF_SIZE 读取缓冲区大小 / Read buffer size.
 * @tparam MAX_LINE_SIZE 最大输入行长度（字符数）。超出的字符不回显、不写入当前行，
 *         回车时先输出一行截断提示，再照常执行已保留的部分。
 *         Maximum input line length in characters. Further characters are neither
 *         echoed nor stored; on Enter a truncation notice is printed and the kept part
 *         is executed as usual.
 * @tparam MAX_ARG_NUMBER 保留输入行允许的最大参数数量（含命令名）；超限拒绝执行。
 *         Maximum argument count for the kept line (including the command name);
 *         excess arguments reject the command.
 * @tparam MAX_HISTORY_NUMBER 最大历史记录数量 / Maximum history entry count.
 */
template <size_t READ_BUFF_SIZE = 32, size_t MAX_LINE_SIZE = READ_BUFF_SIZE,
          size_t MAX_ARG_NUMBER = 5, size_t MAX_HISTORY_NUMBER = 5>
class Terminal
{
 private:
  static_assert(MAX_ARG_NUMBER > 0, "Terminal requires MAX_ARG_NUMBER > 0");
  static_assert(MAX_HISTORY_NUMBER > 0, "Terminal requires MAX_HISTORY_NUMBER > 0");

  /**
   * @brief 单条历史命令存储 / Storage for one command history entry.
   */
  using HistoryLine = std::array<char, MAX_LINE_SIZE + 1>;

  /**
   * @brief 终端控制序列 / Terminal control sequences.
   *
   * 直接写入输出流，用于清屏、清行、保存和恢复光标位置以及移动光标。
   * Written to the output stream to clear the screen or line, save and restore the
   * cursor, or move it.
   */
  static constexpr char CLEAR_ALL[] =
      "\033[2J\033[1H";  ///< 清屏命令 / Clear screen command
  static constexpr char CLEAR_LINE[] =
      "\033[2K\r";  ///< 清除当前行命令 / Clear current line command
  static constexpr char CLEAR_BEHIND[] =
      "\033[K";  ///< 清除光标后内容命令 / Clear content after cursor command
  static constexpr char KEY_RIGHT[] = "\033[C";  ///< 右箭头键 / Right arrow key
  static constexpr char KEY_LEFT[] = "\033[D";   ///< 左箭头键 / Left arrow key
  static constexpr char KEY_SAVE[] = "\033[s";   ///< 保存光标位置 / Save cursor position
  static constexpr char KEY_LOAD[] =
      "\033[u";  ///< 恢复光标位置 / Restore cursor position
  static constexpr char DELETE_CHAR[] =
      "\b \b";  ///< 退格删除字符 / Backspace delete character

  /**
   * @brief 反向查找字符 / Find a character from the end of a string.
   * @param str 输入字符串 / Input string.
   * @param c 待查找字符 / Character to find.
   * @return 最后一次出现的位置，未找到为 nullptr / Last occurrence, or nullptr if absent.
   */
  char* StrchrRev(char* str, char c)
  {
    auto len = strlen(str);
    for (int i = static_cast<int>(len - 1); i >= 0; i--)
    {
      if (str[i] == c)
      {
        return str + i;
      }
    }
    return nullptr;
  }

  /**
   * @brief 按当前可用空间分块写入终端输出 / Write terminal output in available chunks.
   * @param data 待写出的字节视图 / Byte view to emit.
   * @note 填满空闲空间时立即提交批次；若空间为零则释放空批次写入权后退出，不自旋等待。
   *       Submits immediately whenever a batch fills available space; releases empty
   *       producer ownership and exits without spinning when space is zero.
   */
  void WriteOutput(ConstRawData data)
  {
    const auto* next = static_cast<const uint8_t*>(data.addr_);
    size_t remaining = data.size_;
    while (remaining != 0U && write_stream_.Acquire() == ErrorCode::OK)
    {
      const size_t space = write_stream_.EmptySize();
      const size_t count = remaining < space ? remaining : space;
      if (count == 0U)
      {
        (void)write_stream_.Commit();
        break;
      }
      if (write_stream_.Write(ConstRawData(next, count)) != ErrorCode::OK)
      {
        break;
      }
      next += count;
      remaining -= count;
      if (count == space && write_stream_.Commit() != ErrorCode::OK)
      {
        break;
      }
    }
  }

 public:
  /**
   * @brief 终端换行模式 / Terminal line ending mode.
   */
  enum class Mode : uint8_t
  {
    CRLF = 0,  ///< 回车换行 / Carriage Return + Line Feed (`\r\n`)
    LF = 1,    ///< 仅换行 / Line Feed (`\n`)
    CR = 2     ///< 仅回车 / Carriage Return (`\r`)
  };

  /**
   * @brief 轮询读状态 / Polling read completion state.
   */
  enum class ReadState : uint32_t
  {
    READY = 0U,    ///< 尚未发起读请求 / No read request has been started yet.
    RUNNING = 1U,  ///< 读请求在途 / A read request is in flight.
    DONE = 2U,     ///< 读请求成功完成 / The read request completed successfully.
    ERROR = 3U     ///< 读请求失败、被拒绝或已取消 / Read failed, rejected, or cancelled.
  };

  /**
   * @brief 异步读完成回调 / Async read completion callback.
   *
   * 将异步读完成结果发布到 `read_state_`。
   * Publishes the async read completion outcome to `read_state_`.
   * @param self 终端实例 / Terminal instance.
   * @param result 读操作完成结果 / Read completion result.
   */
  static void OnReadComplete(bool, Terminal* self, ErrorCode result) noexcept
  {
    self->read_state_.store(
        (result == ErrorCode::OK) ? ReadState::DONE : ReadState::ERROR,
        std::memory_order_release);
  }

  /**
   * @brief 初始化终端 / Initialize the terminal.
   *
   * 初始化终端的文件系统和读写端口。
   * Initializes the terminal filesystem and read/write ports.
   * @param ramfs 关联的文件系统 / Associated filesystem.
   * @param current_dir 当前目录，默认根目录 / Current directory; defaults to the root.
   * @param read_port 读端口，默认标准输入 / Read port; defaults to standard input.
   * @param write_port 写端口，默认标准输出 / Write port; defaults to standard output.
   * @param mode 换行模式，默认 CRLF / Line ending mode; defaults to CRLF.
   * @pre 绑定 `STDIO::write_` 时若在任务上下文中将通过 `write_mutex_` 同步发布；在
   *      调度启动前（如 ThreadX
   * `tx_application_define()`）不可阻塞加锁时则回退为无锁绑定。 When binding
   * `STDIO::write_`, publication synchronizes under `write_mutex_` in thread/task context
   * and falls back without blocking during pre-scheduler initialization (e.g., ThreadX
   * `tx_application_define()`).
   * @note 构造时分配存储 / Allocates storage during construction.
   */
  Terminal(LibXR::RamFS& ramfs, RamFS::Dir* current_dir = nullptr,
           ReadPort* read_port = STDIO::read_, WritePort* write_port = STDIO::write_,
           Mode mode = Mode::CRLF)
      : read_state_(ReadState::READY),
        read_cb_(Callback<ErrorCode>::Create(&OnReadComplete, this)),
        read_req_{},
        mode_(mode),
        read_port_(read_port),
        write_port_(write_port),
        write_stream_(write_port_, {}, false),
        ramfs_(ramfs),
        current_dir_(current_dir ? current_dir : &ramfs_.root_)
  {
    ASSERT(read_port != nullptr);
    ASSERT(write_port != nullptr);
    ASSERT(read_port->Readable());
    ASSERT(write_port->Writable());

    if (write_port == STDIO::write_)
    {
      write_mutex_ = STDIO::EnsureWriteMutex();
      const bool locked = (write_mutex_->Lock() == ErrorCode::OK);
      STDIO::write_stream_ = &write_stream_;
      bound_stdio_ = true;
      if (locked)
      {
        write_mutex_->Unlock();
      }
    }
    else
    {
      write_mutex_ = new LibXR::Mutex();
    }
  }

  /**
   * @brief 销毁终端 / Destroy the terminal.
   *
   * 取消挂起读，并在持有写锁且仍绑定时解绑 `STDIO::write_stream_`。
   * Cancels any pending read and unbinds `STDIO::write_stream_` under the write mutex
   * when still bound.
   * @pre 销毁前须停止 `ThreadFun()` / `TaskFun()`，确保没有仍并发访问 `read_state_` 或
   *      `read_buff_` 的在途读完成过程，且没有外部并发访问本终端或与外部测试重绑
   *      `STDIO::write_mutex_` 竞争。
   *      Stop `ThreadFun()` / `TaskFun()` and ensure no in-flight read completion can
   *      still access `read_state_` or `read_buff_` concurrently, with no concurrent
   *      terminal access or unsynchronized test rebinding of `STDIO::write_mutex_`,
   *      before destruction.
   */
  ~Terminal()
  {
    read_req_.Cancel();
    if (bound_stdio_ && write_mutex_ != nullptr)
    {
      const bool locked = (write_mutex_->Lock() == ErrorCode::OK);
      if (STDIO::write_stream_ == &write_stream_)
      {
        STDIO::write_stream_ = nullptr;
        (void)write_stream_.Commit();
      }
      if (locked)
      {
        write_mutex_->Unlock();
      }
    }
  }

  /// 读完成方发布、轮询入口读取的状态 / Read completion status used by the polling entry.
  std::atomic<ReadState> read_state_{ReadState::READY};
  Callback<ErrorCode> read_cb_;  ///< 异步读完成回调 / Async read completion callback.
  AsyncRequest read_req_{};      ///< 当前挂起的异步读句柄 / Current async read handle.

  const Mode mode_;                 ///< 终端换行模式 / Terminal line feed mode
  ReadPort* read_port_;             ///< 读取端口 / Read port
  WritePort* write_port_;           ///< 写入端口 / Write port
  WritePort::Stream write_stream_;  ///< 写入流 / Write stream

  LibXR::Mutex* write_mutex_ = nullptr;  ///< 写入端口互斥锁 / Write port mutex

  RamFS& ramfs_;                    ///< 关联的文件系统 / Associated file system
  char read_buff_[READ_BUFF_SIZE];  ///< 读取缓冲区 / Read buffer

  size_t request_read_size_ =
      0;  ///< 本轮计划读取的字节数 / Byte count requested for the current read attempt.
  RamFS::Dir* current_dir_;  ///< 当前目录 / Current directory
  uint8_t flag_ansi_ = 0;    ///< ANSI 控制字符状态 / ANSI control character state
  int offset_ = 0;           ///< 光标偏移 / Cursor offset
  std::array<char, MAX_LINE_SIZE + 1>
      input_line_{};               ///< 输入行缓冲区 / Input line buffer
  size_t input_len_ = 0;           ///< 当前输入行有效字符数 / Current input line length
  char* arg_tab_[MAX_ARG_NUMBER];  ///< 命令参数列表 / Command argument list
  size_t arg_number_ = 0;          ///< 参数数量 / Number of arguments
  std::array<HistoryLine, MAX_HISTORY_NUMBER>
      history_{};                   ///< 历史命令环形缓冲区 / Command history ring buffer
  size_t history_write_index_ = 0;  ///< 下一条历史命令写入槽位 / Next history write slot
  size_t history_count_ = 0;    ///< 当前已保存的历史命令数 / Stored history entry count
  int history_index_ = -1;      ///< 当前历史索引 / Current history index
  bool linefeed_flag_ = false;  ///< CRLF 抑制标志 / CRLF suppression flag
  char linefeed_char_ = '\0';   ///< 上一个换行字符 / Previous line feed character
  bool line_truncated_ =
      false;  ///< 当前输入行丢弃过超长字符 / Characters beyond MAX_LINE_SIZE were dropped
  bool bound_stdio_ = false;  ///< 构造时是否绑定了全局 STDIO 写流 / Bound global STDIO
                              ///< write stream at init

  /**
   * @brief 行编辑、显示与历史记录实现 / Line editing, display, and command history.
   */
#include "display.hpp"

  /**
   * @brief 路径解析、命令执行与补全实现
   *        / Path parsing, command execution, and completion.
   */
#include "command.hpp"

  /**
   * @brief 输入与控制字符解析实现 / Input and control-character parsing.
   */
#include "input.hpp"

  /**
   * @brief 线程与轮询入口实现 / Thread and polling entry point implementations.
   */
#include "driver.hpp"
};

}  // namespace LibXR
