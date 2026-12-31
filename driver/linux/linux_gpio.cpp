#include "linux_gpio.hpp"

#include <fcntl.h>
#include <linux/gpio.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <array>
#include <cerrno>
#include <cstring>

#include "logger.hpp"

#if !defined(XR_LINUX_GPIO_DISABLE_V2) && defined(GPIO_V2_GET_LINEINFO_IOCTL) && \
    defined(GPIO_V2_GET_LINE_IOCTL) && defined(GPIO_V2_LINE_SET_CONFIG_IOCTL) && \
    defined(GPIO_V2_LINE_GET_VALUES_IOCTL) && defined(GPIO_V2_LINE_SET_VALUES_IOCTL)
#define XR_LINUX_GPIO_HAS_V2 1
#else
#define XR_LINUX_GPIO_HAS_V2 0
#endif

#if defined(GPIOHANDLE_REQUEST_BIAS_DISABLE) && \
    defined(GPIOHANDLE_REQUEST_BIAS_PULL_UP) && \
    defined(GPIOHANDLE_REQUEST_BIAS_PULL_DOWN)
#define XR_LINUX_GPIO_V1_HAS_BIAS_FLAGS 1
#else
#define XR_LINUX_GPIO_V1_HAS_BIAS_FLAGS 0
#endif

#if defined(GPIOHANDLE_SET_CONFIG_IOCTL)
#define XR_LINUX_GPIO_V1_HAS_SET_CONFIG 1
#else
#define XR_LINUX_GPIO_V1_HAS_SET_CONFIG 0
#endif

namespace
{
constexpr const char* LINUX_GPIO_CONSUMER = "LinuxGPIO";

int PosixOpen(void*, const char* path, int flags) { return ::open(path, flags); }

int PosixIoctl(void*, int fd, unsigned long req, void* arg)
{
  return ::ioctl(fd, req, arg);
}

int PosixClose(void*, int fd) { return ::close(fd); }

int PosixPoll(void*, struct pollfd* fds, size_t nfds, int timeout_ms)
{
  return ::poll(fds, static_cast<nfds_t>(nfds), timeout_ms);
}

LibXR::GPIO::Configuration ResolveRequestConfig(LibXR::GPIO::Configuration desired,
                                                bool interrupt_enabled)
{
  if (!interrupt_enabled &&
      (desired.direction == LibXR::GPIO::Direction::RISING_INTERRUPT ||
       desired.direction == LibXR::GPIO::Direction::FALL_INTERRUPT ||
       desired.direction == LibXR::GPIO::Direction::FALL_RISING_INTERRUPT))
  {
    desired.direction = LibXR::GPIO::Direction::INPUT;
  }

  return desired;
}

template <size_t N>
void CopyConsumer(char (&dst)[N], const char* src)
{
  std::strncpy(dst, src, N - 1U);
  dst[N - 1U] = '\0';
}

#if XR_LINUX_GPIO_HAS_V2
uint64_t BuildLineFlagsV2(LibXR::GPIO::Configuration config)
{
  uint64_t flags = 0U;

  switch (config.direction)
  {
    case LibXR::GPIO::Direction::INPUT:
      flags |= GPIO_V2_LINE_FLAG_INPUT;
      break;
    case LibXR::GPIO::Direction::OUTPUT_PUSH_PULL:
      flags |= GPIO_V2_LINE_FLAG_OUTPUT;
      break;
    case LibXR::GPIO::Direction::OUTPUT_OPEN_DRAIN:
      flags |= GPIO_V2_LINE_FLAG_OUTPUT | GPIO_V2_LINE_FLAG_OPEN_DRAIN;
      break;
    case LibXR::GPIO::Direction::RISING_INTERRUPT:
      flags |= GPIO_V2_LINE_FLAG_INPUT | GPIO_V2_LINE_FLAG_EDGE_RISING;
      break;
    case LibXR::GPIO::Direction::FALL_INTERRUPT:
      flags |= GPIO_V2_LINE_FLAG_INPUT | GPIO_V2_LINE_FLAG_EDGE_FALLING;
      break;
    case LibXR::GPIO::Direction::FALL_RISING_INTERRUPT:
      flags |= GPIO_V2_LINE_FLAG_INPUT | GPIO_V2_LINE_FLAG_EDGE_RISING |
               GPIO_V2_LINE_FLAG_EDGE_FALLING;
      break;
  }

  switch (config.pull)
  {
    case LibXR::GPIO::Pull::NONE:
      flags |= GPIO_V2_LINE_FLAG_BIAS_DISABLED;
      break;
    case LibXR::GPIO::Pull::UP:
      flags |= GPIO_V2_LINE_FLAG_BIAS_PULL_UP;
      break;
    case LibXR::GPIO::Pull::DOWN:
      flags |= GPIO_V2_LINE_FLAG_BIAS_PULL_DOWN;
      break;
  }

  return flags;
}
#endif

uint32_t BuildHandleFlagsV1(LibXR::GPIO::Configuration config)
{
  uint32_t flags = 0U;

  switch (config.direction)
  {
    case LibXR::GPIO::Direction::INPUT:
    case LibXR::GPIO::Direction::RISING_INTERRUPT:
    case LibXR::GPIO::Direction::FALL_INTERRUPT:
    case LibXR::GPIO::Direction::FALL_RISING_INTERRUPT:
      flags |= GPIOHANDLE_REQUEST_INPUT;
      break;
    case LibXR::GPIO::Direction::OUTPUT_PUSH_PULL:
      flags |= GPIOHANDLE_REQUEST_OUTPUT;
      break;
    case LibXR::GPIO::Direction::OUTPUT_OPEN_DRAIN:
      flags |= GPIOHANDLE_REQUEST_OUTPUT | GPIOHANDLE_REQUEST_OPEN_DRAIN;
      break;
  }

  switch (config.pull)
  {
    case LibXR::GPIO::Pull::NONE:
#if XR_LINUX_GPIO_V1_HAS_BIAS_FLAGS
      flags |= GPIOHANDLE_REQUEST_BIAS_DISABLE;
#endif
      break;
    case LibXR::GPIO::Pull::UP:
#if XR_LINUX_GPIO_V1_HAS_BIAS_FLAGS
      flags |= GPIOHANDLE_REQUEST_BIAS_PULL_UP;
#endif
      break;
    case LibXR::GPIO::Pull::DOWN:
#if XR_LINUX_GPIO_V1_HAS_BIAS_FLAGS
      flags |= GPIOHANDLE_REQUEST_BIAS_PULL_DOWN;
#endif
      break;
  }

  return flags;
}

uint32_t BuildEventFlagsV1(LibXR::GPIO::Direction direction)
{
  switch (direction)
  {
    case LibXR::GPIO::Direction::RISING_INTERRUPT:
      return GPIOEVENT_REQUEST_RISING_EDGE;
    case LibXR::GPIO::Direction::FALL_INTERRUPT:
      return GPIOEVENT_REQUEST_FALLING_EDGE;
    case LibXR::GPIO::Direction::FALL_RISING_INTERRUPT:
      return GPIOEVENT_REQUEST_BOTH_EDGES;
    default:
      return 0U;
  }
}

int SetNonBlocking(int fd)
{
  const int flags = fcntl(fd, F_GETFL, 0);
  if (flags < 0)
  {
    return -1;
  }

  return fcntl(fd, F_SETFL, flags | O_NONBLOCK);
}

void DrainInterruptWakeFd(int fd)
{
  std::array<uint8_t, 32> buffer = {};
  while (true)
  {
    const ssize_t bytes = read(fd, buffer.data(), buffer.size());
    if (bytes > 0)
    {
      continue;
    }
    return;
  }
}

bool IsKnownGPIOEvent(uint32_t event_id)
{
#if XR_LINUX_GPIO_HAS_V2
  static_assert(GPIOEVENT_EVENT_RISING_EDGE == GPIO_V2_LINE_EVENT_RISING_EDGE &&
                    GPIOEVENT_EVENT_FALLING_EDGE == GPIO_V2_LINE_EVENT_FALLING_EDGE,
                "v1 and v2 edge event IDs diverged");
#endif
  if ((event_id == GPIOEVENT_EVENT_RISING_EDGE) ||
      (event_id == GPIOEVENT_EVENT_FALLING_EDGE))
  {
    return true;
  }

  XR_LOG_WARN("Unknown GPIO event id: %u", event_id);
  return false;
}

#if XR_LINUX_GPIO_HAS_V2
void DrainEventsV2(int fd)
{
  if (fd < 0)
  {
    return;
  }

  constexpr size_t MAX_DRAIN_BATCHES = 4U;
  std::array<gpio_v2_line_event, 64> events = {};
  for (size_t batch = 0U; batch < MAX_DRAIN_BATCHES; ++batch)
  {
    ssize_t bytes = 0;
    do
    {
      bytes = read(fd, events.data(), sizeof(events));
    } while ((bytes < 0) && (errno == EINTR));

    if (bytes < static_cast<ssize_t>(sizeof(events)))
    {
      return;
    }
  }
}
#endif

}  // namespace

namespace LibXR
{

const LinuxGPIO::IoOps& LinuxGPIO::DefaultIoOps()
{
  static constexpr IoOps POSIX_OPS = {&PosixOpen, &PosixIoctl, &PosixClose, &PosixPoll,
                                      nullptr};
  return POSIX_OPS;
}

LinuxGPIO::ScopedInterruptPause::ScopedInterruptPause(LinuxGPIO& gpio,
                                                      std::unique_lock<std::mutex>& lock)
    : owner(gpio)
{
  ++owner.interrupt_pause_requests_;
  const bool on_worker = std::this_thread::get_id() == owner.interrupt_thread_id_;
  if (owner.interrupt_polling_)
  {
    owner.NotifyInterruptThread();
  }
  owner.state_cv_.wait(lock,
                       [&owner = owner, on_worker]
                       {
                         return !owner.interrupt_polling_ &&
                                (on_worker || !owner.interrupt_dispatching_);
                       });
}

LinuxGPIO::ScopedInterruptPause::~ScopedInterruptPause()
{
  --owner.interrupt_pause_requests_;
  owner.state_cv_.notify_all();
}

LinuxGPIO::LinuxGPIO(const std::string& chip_path, unsigned int line_offset)
    : LinuxGPIO(chip_path, line_offset, DefaultIoOps())
{
}

LinuxGPIO::LinuxGPIO(const std::string& chip_path, unsigned int line_offset,
                     const IoOps& ops)
    : chip_path_(chip_path), line_offset_(line_offset), ops_(ops)
{
  UNUSED(InitInterruptWakePipe());
  UNUSED(OpenChip());
}

LinuxGPIO::~LinuxGPIO()
{
  bool should_join = false;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    interrupt_thread_exit_ = true;
    interrupt_enabled_ = false;
    should_join = interrupt_thread_started_;
    if (interrupt_polling_)
    {
      NotifyInterruptThread();
    }
  }
  state_cv_.notify_all();

  if (should_join)
  {
    const ErrorCode join_ec = interrupt_thread_.Join();
    REQUIRE(join_ec == ErrorCode::OK);
  }

  std::lock_guard<std::mutex> lock(state_mutex_);
  interrupt_thread_started_ = false;
  CloseRequestLocked();
  CloseChip();
  CloseInterruptWakePipe();
}

bool LinuxGPIO::Read()
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (interrupt_thread_exit_ || (EnsureConfigured() != ErrorCode::OK))
  {
    return false;
  }

  if (abi_version_ == AbiVersion::V2)
  {
#if XR_LINUX_GPIO_HAS_V2
    gpio_v2_line_values values = {};
    values.mask = 1ULL;
    if (ops_.ioctl_fn(ops_.ctx, request_fd_, GPIO_V2_LINE_GET_VALUES_IOCTL, &values) < 0)
    {
      XR_LOG_ERROR("Failed to read GPIO value: %s", std::strerror(errno));
      return false;
    }
    return (values.bits & 1ULL) != 0U;
#else
    return false;
#endif
  }

  gpiohandle_data values = {};
  if (ops_.ioctl_fn(ops_.ctx, request_fd_, GPIOHANDLE_GET_LINE_VALUES_IOCTL, &values) < 0)
  {
    XR_LOG_ERROR("Failed to read GPIO value: %s", std::strerror(errno));
    return false;
  }

  return values.values[0] != 0U;
}

void LinuxGPIO::Write(bool value)
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (interrupt_thread_exit_ || (EnsureConfigured() != ErrorCode::OK))
  {
    return;
  }

  if (abi_version_ == AbiVersion::V2)
  {
#if XR_LINUX_GPIO_HAS_V2
    gpio_v2_line_values values = {};
    values.mask = 1ULL;
    values.bits = value ? 1ULL : 0ULL;
    if (ops_.ioctl_fn(ops_.ctx, request_fd_, GPIO_V2_LINE_SET_VALUES_IOCTL, &values) < 0)
    {
      XR_LOG_WARN("Failed to write GPIO value: %s", std::strerror(errno));
    }
    return;
#else
    return;
#endif
  }

  gpiohandle_data values = {};
  values.values[0] = value ? 1U : 0U;
  if (ops_.ioctl_fn(ops_.ctx, request_fd_, GPIOHANDLE_SET_LINE_VALUES_IOCTL, &values) < 0)
  {
    XR_LOG_WARN("Failed to write GPIO value: %s", std::strerror(errno));
  }
}

ErrorCode LinuxGPIO::EnableInterrupt()
{
  std::unique_lock<std::mutex> lock(state_mutex_);
  if (interrupt_thread_exit_)
  {
    return ErrorCode::STATE_ERR;
  }
  if (!interrupt_dispatching_)
  {
    if (EnsureConfigured() != ErrorCode::OK)
    {
      return ErrorCode::STATE_ERR;
    }
    if (!IsInterruptDirection(current_config_.direction))
    {
      return ErrorCode::ARG_ERR;
    }
    if (interrupt_enabled_)
    {
      return ErrorCode::OK;
    }
  }

  ScopedInterruptPause pause(*this, lock);
  if (interrupt_thread_exit_ || (EnsureConfigured() != ErrorCode::OK))
  {
    return ErrorCode::STATE_ERR;
  }
  if (!IsInterruptDirection(current_config_.direction))
  {
    return ErrorCode::ARG_ERR;
  }
  if (interrupt_enabled_)
  {
    return ErrorCode::OK;
  }

  const ErrorCode pipe_ec = InitInterruptWakePipe();
  if (pipe_ec != ErrorCode::OK)
  {
    return pipe_ec;
  }

  const ErrorCode ec = ApplyRequestConfig(current_config_);
  if (ec != ErrorCode::OK)
  {
    return ec;
  }

  active_callback_ = callback_;
  interrupt_enabled_ = true;
  ++event_generation_;
  StartInterruptThread();
  return ErrorCode::OK;
}

ErrorCode LinuxGPIO::DisableInterrupt()
{
  std::unique_lock<std::mutex> lock(state_mutex_);
  if (interrupt_thread_exit_)
  {
    return ErrorCode::STATE_ERR;
  }
  if (!interrupt_enabled_ && !interrupt_dispatching_)
  {
    if (EnsureConfigured() != ErrorCode::OK)
    {
      return ErrorCode::STATE_ERR;
    }
    return IsInterruptDirection(current_config_.direction) ? ErrorCode::OK
                                                           : ErrorCode::ARG_ERR;
  }

  ScopedInterruptPause pause(*this, lock);
  if (interrupt_thread_exit_)
  {
    return ErrorCode::STATE_ERR;
  }
  if (!interrupt_enabled_)
  {
    if (EnsureConfigured() != ErrorCode::OK)
    {
      return ErrorCode::STATE_ERR;
    }
    return IsInterruptDirection(current_config_.direction) ? ErrorCode::OK
                                                           : ErrorCode::ARG_ERR;
  }
  if (!IsInterruptDirection(current_config_.direction))
  {
    return ErrorCode::ARG_ERR;
  }
  if (request_fd_ < 0)
  {
    interrupt_enabled_ = false;
    ++event_generation_;
    return ErrorCode::OK;
  }

  const Configuration inactive_config = ResolveRequestConfig(current_config_, false);
  const ErrorCode ec = ApplyRequestConfig(inactive_config);
  interrupt_enabled_ = false;
  ++event_generation_;
  return ec;
}

ErrorCode LinuxGPIO::SetConfig(Configuration config)
{
  std::unique_lock<std::mutex> lock(state_mutex_);
  if (interrupt_thread_exit_)
  {
    return ErrorCode::STATE_ERR;
  }

  ScopedInterruptPause pause(*this, lock);
  if (interrupt_thread_exit_)
  {
    return ErrorCode::STATE_ERR;
  }

  const ErrorCode chip_ready = OpenChip();
  if (chip_ready != ErrorCode::OK)
  {
    return chip_ready;
  }

  const bool keep_interrupt_enabled =
      interrupt_enabled_ && IsInterruptDirection(config.direction);
  const Configuration request_config =
      ResolveRequestConfig(config, keep_interrupt_enabled);
  const ErrorCode ec = ApplyRequestConfig(request_config);
  if (ec != ErrorCode::OK)
  {
    if (request_fd_ < 0)
    {
      interrupt_enabled_ = false;
      ++event_generation_;
    }
    return ec;
  }

  current_config_ = config;
  interrupt_enabled_ = keep_interrupt_enabled;
  ++event_generation_;
  return ErrorCode::OK;
}

void LinuxGPIO::StartInterruptThread()
{
  if (interrupt_thread_started_)
  {
    return;
  }

  interrupt_thread_started_ = true;
  interrupt_thread_.Create<LinuxGPIO*>(
      this, [](LinuxGPIO* self) { self->InterruptLoop(); }, "irq_gpio",
      INTERRUPT_THREAD_STACK_SIZE, Thread::Priority::MEDIUM);
}

void LinuxGPIO::InterruptLoop()
{
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    interrupt_thread_id_ = std::this_thread::get_id();
  }

  while (true)
  {
    int fd = -1;
    AbiVersion abi = AbiVersion::UNKNOWN;
    uint32_t generation = 0U;
    {
      std::unique_lock<std::mutex> lock(state_mutex_);
      state_cv_.wait(lock,
                     [this]
                     {
                       return interrupt_thread_exit_ ||
                              ((interrupt_pause_requests_ == 0U) && interrupt_enabled_ &&
                               (request_fd_ >= 0));
                     });
      if (interrupt_thread_exit_)
      {
        return;
      }

      fd = request_fd_;
      abi = abi_version_;
      generation = event_generation_;
      interrupt_polling_ = true;
    }

    size_t event_count = 0U;
    const ErrorCode pump = PumpEventQueue(fd, abi, event_count);

    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      interrupt_polling_ = false;
    }
    state_cv_.notify_all();

    if (pump == ErrorCode::OK)
    {
      for (size_t i = 0U; i < event_count; ++i)
      {
        GPIO::Callback cb;
        {
          std::lock_guard<std::mutex> lock(state_mutex_);
          if (interrupt_thread_exit_ || !interrupt_enabled_ || (request_fd_ < 0) ||
              (event_generation_ != generation))
          {
            break;
          }
          cb = active_callback_;
          interrupt_dispatching_ = true;
        }
        cb.Run(false);
        {
          std::lock_guard<std::mutex> lock(state_mutex_);
          interrupt_dispatching_ = false;
        }
        state_cv_.notify_all();
      }
      continue;
    }

    if (pump != ErrorCode::EMPTY)
    {
      Thread::Sleep(1);
    }
  }
}

ErrorCode LinuxGPIO::OpenChip()
{
  if (chip_fd_ >= 0)
  {
    return ErrorCode::OK;
  }

  chip_fd_ = ops_.open_fn(ops_.ctx, chip_path_.c_str(), O_RDONLY | O_CLOEXEC);
  if (chip_fd_ < 0)
  {
    XR_LOG_ERROR("Failed to open GPIO chip: %s (%s)", chip_path_.c_str(),
                 std::strerror(errno));
    return ErrorCode::INIT_ERR;
  }

  const ErrorCode abi_ec = DetectAbiVersion();
  if (abi_ec != ErrorCode::OK)
  {
    CloseChip();
  }
  return abi_ec;
}

void LinuxGPIO::CloseChip()
{
  if (chip_fd_ >= 0)
  {
    ops_.close_fn(ops_.ctx, chip_fd_);
    chip_fd_ = -1;
  }
  abi_version_ = AbiVersion::UNKNOWN;
}

void LinuxGPIO::CloseRequestLocked()
{
  if (request_fd_ >= 0)
  {
    ops_.close_fn(ops_.ctx, request_fd_);
    request_fd_ = -1;
  }
}

ErrorCode LinuxGPIO::InitInterruptWakePipe()
{
  if (interrupt_wake_pipe_[0] >= 0)
  {
    return ErrorCode::OK;
  }

  if (pipe2(interrupt_wake_pipe_, O_NONBLOCK | O_CLOEXEC) < 0)
  {
    XR_LOG_ERROR("Failed to create GPIO interrupt wake pipe: %s", std::strerror(errno));
    return ErrorCode::INIT_ERR;
  }

  return ErrorCode::OK;
}

void LinuxGPIO::CloseInterruptWakePipe()
{
  for (int& fd : interrupt_wake_pipe_)
  {
    if (fd >= 0)
    {
      close(fd);
      fd = -1;
    }
  }
}

void LinuxGPIO::NotifyInterruptThread()
{
  if (interrupt_wake_pipe_[1] < 0)
  {
    return;
  }

  const uint8_t signal = 1U;
  while (true)
  {
    const ssize_t ret = write(interrupt_wake_pipe_[1], &signal, sizeof(signal));
    if (ret >= 0)
    {
      return;
    }

    if ((errno == EAGAIN) || (errno == EWOULDBLOCK))
    {
      return;
    }

    if (errno == EINTR)
    {
      continue;
    }

    XR_LOG_WARN("Failed to signal GPIO interrupt wake pipe: %s", std::strerror(errno));
    return;
  }
}

ErrorCode LinuxGPIO::DetectAbiVersion()
{
  gpiochip_info chip_info = {};
  if (ops_.ioctl_fn(ops_.ctx, chip_fd_, GPIO_GET_CHIPINFO_IOCTL, &chip_info) < 0)
  {
    XR_LOG_ERROR("Failed to read GPIO chip info: %s", std::strerror(errno));
    return ErrorCode::FAILED;
  }

  if (chip_info.lines == 0U)
  {
    XR_LOG_ERROR("GPIO chip exposes zero lines");
    return ErrorCode::FAILED;
  }

#if XR_LINUX_GPIO_HAS_V2
  gpio_v2_line_info info = {};
  info.offset = (line_offset_ < chip_info.lines) ? line_offset_ : 0U;
  if (ops_.ioctl_fn(ops_.ctx, chip_fd_, GPIO_V2_GET_LINEINFO_IOCTL, &info) == 0)
  {
    abi_version_ = AbiVersion::V2;
    return ErrorCode::OK;
  }

  if ((errno == ENOTTY) || (errno == EINVAL)
#ifdef EOPNOTSUPP
      || (errno == EOPNOTSUPP)
#endif
  )
  {
    abi_version_ = AbiVersion::V1;
    return ErrorCode::OK;
  }

  XR_LOG_ERROR("Failed to probe GPIO chardev ABI: %s", std::strerror(errno));
  return ErrorCode::FAILED;
#else
  abi_version_ = AbiVersion::V1;
  return ErrorCode::OK;
#endif
}

ErrorCode LinuxGPIO::ApplyRequestConfig(Configuration config)
{
  if (NeedsRequestReopen(config))
  {
    return ReopenRequest(config);
  }

  if (abi_version_ == AbiVersion::V2)
  {
    return ReconfigureRequestV2(config);
  }

  return ReconfigureRequestV1(config);
}

ErrorCode LinuxGPIO::ReopenRequest(Configuration config)
{
  CloseRequestLocked();

  if (abi_version_ == AbiVersion::V2)
  {
    return OpenRequestV2(config);
  }

  return OpenRequestV1(config);
}

ErrorCode LinuxGPIO::OpenRequestV2(Configuration config)
{
#if XR_LINUX_GPIO_HAS_V2
  gpio_v2_line_request request = {};
  request.offsets[0] = line_offset_;
  request.num_lines = 1U;
  request.event_buffer_size =
      IsInterruptDirection(config.direction) ? EVENT_BUFFER_CAPACITY : 0U;
  CopyConsumer(request.consumer, LINUX_GPIO_CONSUMER);
  request.config.flags = BuildLineFlagsV2(config);

  if (ops_.ioctl_fn(ops_.ctx, chip_fd_, GPIO_V2_GET_LINE_IOCTL, &request) < 0)
  {
    XR_LOG_ERROR("Failed to request GPIO line (v2): %s", std::strerror(errno));
    return ErrorCode::FAILED;
  }

  const int fd = request.fd;
  if (SetNonBlocking(fd) < 0)
  {
    XR_LOG_ERROR("Failed to enable non-blocking GPIO request fd: %s",
                 std::strerror(errno));
    ops_.close_fn(ops_.ctx, fd);
    return ErrorCode::FAILED;
  }

  request_fd_ = fd;
  return ErrorCode::OK;
#else
  (void)config;
  return ErrorCode::NOT_SUPPORT;
#endif
}

ErrorCode LinuxGPIO::ReconfigureRequestV2(Configuration config)
{
#if XR_LINUX_GPIO_HAS_V2
  auto apply_v2_flags = [&](uint64_t flags) -> bool
  {
    gpio_v2_line_config line_config = {};
    line_config.flags = flags;
    return ops_.ioctl_fn(ops_.ctx, request_fd_, GPIO_V2_LINE_SET_CONFIG_IOCTL,
                         &line_config) >= 0;
  };

  const bool switching_edge = IsInterruptDirection(current_config_.direction) &&
                              IsInterruptDirection(config.direction) &&
                              (config.direction != current_config_.direction);
  bool ok = true;
  if (switching_edge)
  {
    const Configuration detached_config{Direction::INPUT, config.pull};
    ok = apply_v2_flags(BuildLineFlagsV2(detached_config));
    if (ok)
    {
      DrainEventsV2(request_fd_);
      ok = apply_v2_flags(BuildLineFlagsV2(config));
    }
  }
  else
  {
    ok = apply_v2_flags(BuildLineFlagsV2(config));
  }

  if (!ok)
  {
    const int err = errno;
    XR_LOG_ERROR("Failed to reconfigure GPIO line (v2): %s", std::strerror(err));
    const Configuration restore_config =
        ResolveRequestConfig(current_config_, interrupt_enabled_);
    if (!apply_v2_flags(BuildLineFlagsV2(restore_config)))
    {
      XR_LOG_WARN("Failed to restore GPIO line config (v2): %s", std::strerror(errno));
      CloseRequestLocked();
    }
    errno = err;
    return ErrorCode::FAILED;
  }

  return ErrorCode::OK;
#else
  (void)config;
  return ErrorCode::NOT_SUPPORT;
#endif
}

ErrorCode LinuxGPIO::OpenRequestV1(Configuration config)
{
  int fd = -1;

  if (IsInterruptDirection(config.direction))
  {
    gpioevent_request request = {};
    request.lineoffset = line_offset_;
    request.handleflags = BuildHandleFlagsV1(config);
    request.eventflags = BuildEventFlagsV1(config.direction);
    CopyConsumer(request.consumer_label, LINUX_GPIO_CONSUMER);

    if (ops_.ioctl_fn(ops_.ctx, chip_fd_, GPIO_GET_LINEEVENT_IOCTL, &request) < 0)
    {
      XR_LOG_ERROR("Failed to request GPIO event line (v1): %s", std::strerror(errno));
      return ErrorCode::FAILED;
    }

    fd = request.fd;
  }
  else
  {
    gpiohandle_request request = {};
    request.lineoffsets[0] = line_offset_;
    request.lines = 1U;
    request.flags = BuildHandleFlagsV1(config);
    CopyConsumer(request.consumer_label, LINUX_GPIO_CONSUMER);

    if (ops_.ioctl_fn(ops_.ctx, chip_fd_, GPIO_GET_LINEHANDLE_IOCTL, &request) < 0)
    {
      XR_LOG_ERROR("Failed to request GPIO handle line (v1): %s", std::strerror(errno));
      return ErrorCode::FAILED;
    }

    fd = request.fd;
  }

  if (SetNonBlocking(fd) < 0)
  {
    XR_LOG_ERROR("Failed to enable non-blocking GPIO request fd: %s",
                 std::strerror(errno));
    ops_.close_fn(ops_.ctx, fd);
    return ErrorCode::FAILED;
  }

  request_fd_ = fd;
  return ErrorCode::OK;
}

ErrorCode LinuxGPIO::ReconfigureRequestV1(Configuration config)
{
#if XR_LINUX_GPIO_V1_HAS_SET_CONFIG
  gpiohandle_config handle_config = {};
  handle_config.flags = BuildHandleFlagsV1(config);
  if (ops_.ioctl_fn(ops_.ctx, request_fd_, GPIOHANDLE_SET_CONFIG_IOCTL, &handle_config) <
      0)
  {
    XR_LOG_ERROR("Failed to reconfigure GPIO line (v1): %s", std::strerror(errno));
    return ErrorCode::FAILED;
  }

  return ErrorCode::OK;
#else
  return ReopenRequest(config);
#endif
}

LinuxGPIO::PollReadableResult LinuxGPIO::PollReadable(int fd, int wake_fd) const
{
  std::array<pollfd, 2> poll_fds = {};
  poll_fds[0].fd = fd;
  poll_fds[0].events = POLLIN;
  poll_fds[1].fd = wake_fd;
  poll_fds[1].events = POLLIN;

  while (true)
  {
    const int ret = ops_.poll_fn(ops_.ctx, poll_fds.data(), poll_fds.size(), -1);
    if ((ret < 0) && (errno == EINTR))
    {
      continue;
    }
    if (ret < 0)
    {
      return PollReadableResult::ERROR;
    }

    if ((poll_fds[1].revents & POLLIN) != 0)
    {
      DrainInterruptWakeFd(wake_fd);
      return PollReadableResult::WAKE;
    }

    if ((poll_fds[0].revents & (POLLNVAL | POLLERR | POLLHUP)) != 0)
    {
      errno = EBADF;
      return PollReadableResult::ERROR;
    }

    if ((poll_fds[0].revents & POLLIN) != 0)
    {
      return PollReadableResult::DATA;
    }

    errno = EIO;
    return PollReadableResult::ERROR;
  }
}

ErrorCode LinuxGPIO::PumpEventQueue(int fd, AbiVersion abi_version,
                                    size_t& event_count) const
{
  DEV_ASSERT(fd >= 0);

  const PollReadableResult ready = PollReadable(fd, interrupt_wake_pipe_[0]);
  if (ready == PollReadableResult::ERROR)
  {
    XR_LOG_ERROR("Failed to poll GPIO fd: %s", std::strerror(errno));
    return ErrorCode::FAILED;
  }

  if (ready == PollReadableResult::WAKE)
  {
    return ErrorCode::EMPTY;
  }

  if (abi_version == AbiVersion::V2)
  {
    return ReadEventsV2(fd, event_count);
  }

  return ReadEventsV1(fd, event_count);
}

ErrorCode LinuxGPIO::ReadEventsV2(int fd, size_t& event_count) const
{
#if XR_LINUX_GPIO_HAS_V2
  std::array<gpio_v2_line_event, EVENT_BUFFER_CAPACITY> events = {};
  const ssize_t bytes = read(fd, events.data(), sizeof(events));
  if (bytes < 0)
  {
    if ((errno == EAGAIN) || (errno == EWOULDBLOCK) || (errno == EINTR))
    {
      return ErrorCode::EMPTY;
    }

    XR_LOG_ERROR("Failed to read GPIO v2 events: %s", std::strerror(errno));
    return ErrorCode::FAILED;
  }

  if (bytes == 0)
  {
    return ErrorCode::EMPTY;
  }

  if ((bytes % static_cast<ssize_t>(sizeof(gpio_v2_line_event))) != 0)
  {
    XR_LOG_ERROR("Corrupted GPIO v2 event payload length");
    return ErrorCode::FAILED;
  }

  const size_t count = static_cast<size_t>(bytes / sizeof(gpio_v2_line_event));
  for (size_t i = 0; i < count; ++i)
  {
    if (IsKnownGPIOEvent(events[i].id))
    {
      ++event_count;
    }
  }

  return (event_count > 0U) ? ErrorCode::OK : ErrorCode::EMPTY;
#else
  (void)fd;
  event_count = 0U;
  return ErrorCode::NOT_SUPPORT;
#endif
}

ErrorCode LinuxGPIO::ReadEventsV1(int fd, size_t& event_count) const
{
  for (size_t i = 0U; i < EVENT_BUFFER_CAPACITY; ++i)
  {
    gpioevent_data event = {};
    const ssize_t bytes = read(fd, &event, sizeof(event));
    if (bytes < 0)
    {
      if ((errno == EAGAIN) || (errno == EWOULDBLOCK) || (errno == EINTR))
      {
        break;
      }

      XR_LOG_ERROR("Failed to read GPIO v1 events: %s", std::strerror(errno));
      return ErrorCode::FAILED;
    }

    if (bytes == 0)
    {
      break;
    }

    if (bytes != static_cast<ssize_t>(sizeof(event)))
    {
      XR_LOG_ERROR("Corrupted GPIO v1 event payload length");
      return ErrorCode::FAILED;
    }

    if (IsKnownGPIOEvent(event.id))
    {
      ++event_count;
    }
  }

  return (event_count > 0U) ? ErrorCode::OK : ErrorCode::EMPTY;
}

ErrorCode LinuxGPIO::EnsureConfigured() const
{
  if (request_fd_ < 0)
  {
    XR_LOG_ERROR("GPIO is not configured");
    return ErrorCode::STATE_ERR;
  }

  return ErrorCode::OK;
}

bool LinuxGPIO::IsInterruptDirection(Direction direction)
{
  return direction == Direction::RISING_INTERRUPT ||
         direction == Direction::FALL_INTERRUPT ||
         direction == Direction::FALL_RISING_INTERRUPT;
}

bool LinuxGPIO::NeedsRequestReopen(Configuration config) const
{
  if (request_fd_ < 0)
  {
    return true;
  }

  const bool old_interrupt = interrupt_enabled_;
  const bool new_interrupt = IsInterruptDirection(config.direction);

  if (abi_version_ == AbiVersion::V2)
  {
    return old_interrupt != new_interrupt;
  }

  return new_interrupt || old_interrupt;
}

}  // namespace LibXR
