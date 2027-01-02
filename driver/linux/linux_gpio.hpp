#pragma once

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>

#include "gpio.hpp"
#include "thread.hpp"

struct pollfd;

namespace LibXR
{

/**
 * @class LinuxGPIO
 * @brief 基于 Linux GPIO character-device uAPI 的 GPIO 实现 /
 *        Linux GPIO implementation using GPIO character-device uAPI (v2 preferred, v1
 *        fallback).
 * @note 须在 `EnableInterrupt()` 前注册回调并仅在禁用期间更新；外部 `SetConfig()`、
 *       `EnableInterrupt()`/`DisableInterrupt()` 会等待轮询与在途回调暂停，勿在持有
 *       回调锁时调用；`~LinuxGPIO()` 会 join 中断线程，勿在回调内析构。
 *       Register callback before `EnableInterrupt()` and update only while disabled.
 *       External `SetConfig`/`EnableInterrupt`/`DisableInterrupt` wait for active
 *       polling/callbacks to pause; do not hold callback locks across them. Never
 *       destroy inside the interrupt callback.
 */
class LinuxGPIO : public GPIO
{
 public:
  /**
   * @brief 构造 `LinuxGPIO` 对象、打开 GPIO chip 设备并探测 chardev ABI（具体 line 在
   *        后续 `SetConfig()` 时申请）
   *        Construct `LinuxGPIO`, open the GPIO chip device, and probe chardev ABI
   *        (the line handle/event is requested on subsequent `SetConfig()`).
   * @param chip_path GPIO 芯片设备路径（如 `/dev/gpiochip0`） / GPIO chip device path
   *        (e.g., `/dev/gpiochip0`).
   * @param line_offset 目标 GPIO line 编号 / Target GPIO line offset.
   */
  LinuxGPIO(const std::string& chip_path, unsigned int line_offset);

  /**
   * @brief 析构函数，唤醒并等待中断工作线程退出后再关闭相关描述符
   *        Destructor that wakes and joins the interrupt worker thread before closing
   *        file descriptors.
   */
  ~LinuxGPIO() override;

  /// 禁止拷贝构造 / Copy construction disabled.
  LinuxGPIO(const LinuxGPIO&) = delete;
  /// 禁止拷贝赋值 / Copy assignment disabled.
  LinuxGPIO& operator=(const LinuxGPIO&) = delete;

  bool Read() override;
  void Write(bool value) override;
  /**
   * @brief
   * 使能中断；当需从未使能切为使能或存在外部在途回调时，等待轮询与在途回调暂停后再提交
   *        Enable interrupts; waits for active polling or an external in-flight callback
   *        to pause before committing when transitioning state or while dispatching.
   * @return 操作结果 / Operation result.
   */
  ErrorCode EnableInterrupt() override;

  /**
   * @brief 禁用中断；当需从使能切为禁用或存在外部在途回调时，等待在途回调返回
   *        Disable interrupts; waits for any active poll or external in-flight callback
   *        dispatch to finish when transitioning state or while dispatching.
   * @return 操作结果 / Operation result.
   */
  ErrorCode DisableInterrupt() override;

  /**
   * @brief 配置 GPIO 方向与上下拉；若有活跃轮询或外部在途回调，会先等待其暂停后再提交
   *        Configure GPIO direction and pull; waits for active polling or external
   *        in-flight callback dispatch to pause before applying the configuration.
   * @param config 目标配置 / Target configuration.
   * @return 操作结果 / Operation result.
   */
  ErrorCode SetConfig(Configuration config) override;

 protected:
  /**
   * @brief 底层设备描述符操作表，用于测试注入假芯片后端 / Low-level fd operations
   *        table for injecting a mock chip backend in tests.
   */
  struct IoOps
  {
    int (*open_fn)(void* ctx, const char* path, int flags);  ///< 打开设备 / Open fd.
    int (*ioctl_fn)(void* ctx, int fd, unsigned long req,
                    void* arg);          ///< ioctl 调用 / ioctl call.
    int (*close_fn)(void* ctx, int fd);  ///< 关闭设备 / Close fd.
    int (*poll_fn)(void* ctx, struct pollfd* fds, size_t nfds,
                   int timeout_ms);  ///< 轮询等待 / Poll fds.
    void* ctx = nullptr;             ///< 上下文指针 / Opaque context.
  };

  /**
   * @brief 查询是否存在等待暂停中断线程的外部调用 / Query whether an external caller
   *        is currently waiting inside `ScopedInterruptPause`.
   * @return true 表示已有调用者在等待暂停；false 表示无。
   */
  bool HasPendingInterruptPause()
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return interrupt_pause_requests_ > 0U;
  }

  /**
   * @brief 使用自定义 `IoOps` 构造 `LinuxGPIO` / Construct `LinuxGPIO` with custom
   *        `IoOps`.
   * @param chip_path GPIO 芯片设备路径 / GPIO chip device path.
   * @param line_offset 目标 GPIO line 编号 / Target GPIO line offset.
   * @param ops 设备操作表（按值保存，其中的 `ops.ctx` 须在对象生命周期内保持有效） /
   *        Operations table (copied by value; `ops.ctx` must outlive this instance).
   */
  LinuxGPIO(const std::string& chip_path, unsigned int line_offset, const IoOps& ops);

 private:
  static constexpr size_t EVENT_BUFFER_CAPACITY = 64;
  static constexpr size_t INTERRUPT_THREAD_STACK_SIZE = 16384;

  enum class AbiVersion : uint8_t
  {
    UNKNOWN = 0,
    V2 = 1,
    V1 = 2,
  };

  enum class PollReadableResult : int8_t
  {
    ERROR = -1,
    DATA = 1,
    WAKE = 2,
  };

  struct ScopedInterruptPause
  {
    LinuxGPIO& owner;
    ScopedInterruptPause(LinuxGPIO& gpio, std::unique_lock<std::mutex>& lock);
    ~ScopedInterruptPause();
    ScopedInterruptPause(const ScopedInterruptPause&) = delete;
    ScopedInterruptPause& operator=(const ScopedInterruptPause&) = delete;
  };

  std::string chip_path_;
  unsigned int line_offset_ = 0U;
  IoOps ops_;
  std::mutex state_mutex_;
  std::condition_variable state_cv_;
  int chip_fd_ = -1;
  int request_fd_ = -1;
  AbiVersion abi_version_ = AbiVersion::UNKNOWN;
  Configuration current_config_ = {Direction::INPUT, Pull::NONE};
  bool interrupt_enabled_ = false;
  bool interrupt_thread_started_ = false;
  bool interrupt_thread_exit_ = false;
  bool interrupt_polling_ = false;
  bool interrupt_dispatching_ = false;
  uint32_t interrupt_pause_requests_ = 0U;
  uint32_t event_generation_ = 0U;
  std::thread::id interrupt_thread_id_{};
  GPIO::Callback active_callback_;
  Thread interrupt_thread_;
  int interrupt_wake_pipe_[2] = {-1, -1};

  static const IoOps& DefaultIoOps();
  ErrorCode OpenChip();
  void CloseChip();
  void CloseRequestLocked();
  ErrorCode InitInterruptWakePipe();
  void CloseInterruptWakePipe();
  void NotifyInterruptThread();
  ErrorCode DetectAbiVersion();
  ErrorCode ApplyRequestConfig(Configuration config);
  ErrorCode ReopenRequest(Configuration config);
  ErrorCode OpenRequestV2(Configuration config);
  ErrorCode ReconfigureRequestV2(Configuration config);
  ErrorCode OpenRequestV1(Configuration config);
  ErrorCode ReconfigureRequestV1(Configuration config);
  ErrorCode PumpEventQueue(int fd, AbiVersion abi_version, size_t& event_count) const;
  PollReadableResult PollReadable(int fd, int wake_fd) const;
  ErrorCode ReadEventsV2(int fd, size_t& event_count) const;
  ErrorCode ReadEventsV1(int fd, size_t& event_count) const;
  void StartInterruptThread();
  void InterruptLoop();
  ErrorCode EnsureConfigured() const;
  static bool IsInterruptDirection(Direction direction);
  bool NeedsRequestReopen(Configuration config) const;
};

}  // namespace LibXR
