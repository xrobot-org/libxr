#pragma once

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>

#include "gpio.hpp"
#include "thread.hpp"

namespace LibXR
{

/**
 * @class LinuxGPIO
 * @brief 基于 Linux GPIO character device uAPI 的 Linux GPIO 实现
 *        Linux GPIO implementation based on the Linux GPIO character-device uAPI
 *
 * @note 优先使用 GPIO chardev v2；旧内核仅在需要时回退到 v1。
 * @note Prefer GPIO chardev v2; fall back to v1 only on older kernels.
 * @note 当前运行级验证聚焦在 chardev v2；v1 fallback 目前仅作为兼容路径保留。
 * @note Runtime validation currently focuses on chardev v2; the v1 fallback is kept as a
 *       compatibility path.
 * @note 必须在 `EnableInterrupt()` 前通过 `RegisterCallback()` 注册回调，并在禁用期间
 *       更新回调；`DisableInterrupt()` 会在返回前等待外部线程正在派发的旧回调完成（若在
 *       回调内部调用自身则不等待），`~LinuxGPIO()` 会等待中断工作线程退出，且禁止在回调
 *       内部销毁 `LinuxGPIO` 实例。
 *       `RegisterCallback()` must be called before `EnableInterrupt()` and updated only
 *       while interrupts are disabled; `DisableInterrupt()` waits for any in-flight
 *       callback on the worker thread before returning (unless called from inside the
 *       callback itself), `~LinuxGPIO()` joins the interrupt worker thread, and
 *       `~LinuxGPIO()` must not be invoked from inside the interrupt callback.
 */
class LinuxGPIO : public GPIO
{
 public:
  /**
   * @brief 构造 LinuxGPIO 对象并打开指定 GPIO line / Construct LinuxGPIO and open the
   *        specified GPIO line.
   * @param chip_path GPIO 芯片设备路径（如 `/dev/gpiochip0`） / GPIO chip device path
   *        (e.g., `/dev/gpiochip0`).
   * @param line_offset 目标 GPIO line 编号 / Target GPIO line offset.
   */
  LinuxGPIO(const std::string& chip_path, unsigned int line_offset);
  ~LinuxGPIO() override;

  LinuxGPIO(const LinuxGPIO&) = delete;
  LinuxGPIO& operator=(const LinuxGPIO&) = delete;

  bool Read() override;
  void Write(bool value) override;
  ErrorCode EnableInterrupt() override;
  ErrorCode DisableInterrupt() override;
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
    void* ctx = nullptr;                 ///< 上下文指针 / Opaque context.
  };

  /**
   * @brief 使用自定义 `IoOps` 构造 `LinuxGPIO` / Construct `LinuxGPIO` with custom
   *        `IoOps`.
   * @param chip_path GPIO 芯片设备路径 / GPIO chip device path.
   * @param line_offset 目标 GPIO line 编号 / Target GPIO line offset.
   * @param ops 设备操作表（生命周期须覆盖本实例） / Operations table (must outlive
   *        this instance).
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
  ErrorCode ReadEventsV2(int fd, size_t& event_count) const;
  ErrorCode ReadEventsV1(int fd, size_t& event_count) const;
  void StartInterruptThread();
  void InterruptLoop();
  ErrorCode EnsureConfigured() const;
  static bool IsInterruptDirection(Direction direction);
  bool NeedsRequestReopen(Configuration config) const;
};

}  // namespace LibXR
