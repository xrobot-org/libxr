// SocketCAN 驱动实现：经典 CAN 与 CAN FD / SocketCAN driver: classic CAN and CAN FD.
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include "linux_can.hpp"

#include <linux/can.h>
#include <linux/can/error.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sched.h>
#include <sys/eventfd.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <climits>
#include <cstdio>
#include <cstring>

#include "linux_can_error.hpp"
#include "linux_can_netlink.hpp"
#include "thread.hpp"

namespace
{
using namespace LibXR;

// 单次唤醒最多连续读取的帧数，摊薄 poll 系统调用 / Frames drained per poll wakeup.
constexpr int RX_BATCH = 32;
// poll 超时：即使停止唤醒丢失，接收线程也会复核停止标志 / Stop-request safety net.
constexpr int RX_POLL_TIMEOUT_MS = 100;
// 接收缓冲放大到 1 MiB（内核再翻倍），缓解突发丢帧 / Larger RX buffer for FD bursts.
constexpr int RX_SOCKET_BUFFER = 1 << 20;
// 接收线程 SCHED_FIFO 优先级相对最小值的偏移 / SCHED_FIFO offset over the minimum.
constexpr int RX_REALTIME_PRIORITY = 1;
// 等待接口 up 或重连的间隔 / Interval between interface-ready or reconnect attempts.
constexpr uint32_t INTERFACE_RETRY_MS = 100;

// 即使接收线程先于 pthread_create 返回执行，也能识别回调中的 Close 调用。
// Identify callbacks even if the worker runs before pthread_create returns to Open.
thread_local const LinuxCANFD* active_receiver = nullptr;

bool ValidId(uint32_t id, CAN::Type type)
{
  return id <= ((type == CAN::Type::EXTENDED || type == CAN::Type::REMOTE_EXTENDED)
                    ? CAN_EFF_MASK
                    : CAN_SFF_MASK);
}

canid_t EncodeId(uint32_t id, CAN::Type type)
{
  if (type == CAN::Type::EXTENDED || type == CAN::Type::REMOTE_EXTENDED)
  {
    id |= CAN_EFF_FLAG;
  }
  if (type == CAN::Type::REMOTE_STANDARD || type == CAN::Type::REMOTE_EXTENDED)
  {
    id |= CAN_RTR_FLAG;
  }
  return id;
}

CAN::Type DecodeType(canid_t id)
{
  if (id & CAN_RTR_FLAG)
  {
    return (id & CAN_EFF_FLAG) ? CAN::Type::REMOTE_EXTENDED : CAN::Type::REMOTE_STANDARD;
  }
  return (id & CAN_EFF_FLAG) ? CAN::Type::EXTENDED : CAN::Type::STANDARD;
}

// 把任意长度向上取到 CAN FD 合法长度 / Round a length up to a valid CAN FD length.
constexpr uint8_t WireLength(uint8_t len)
{
  constexpr uint8_t CANONICAL[] = {12, 16, 20, 24, 32, 48, 64};
  if (len <= CAN_MAX_DLEN)
  {
    return len;
  }
  for (uint8_t size : CANONICAL)
  {
    if (len <= size)
    {
      return size;
    }
  }
  return CANFD_MAX_DLEN;
}
}  // namespace

namespace LibXR
{
LinuxCANFD::LinuxCANFD(const std::string& interface_name, bool enable_fd, bool brs,
                       size_t rx_stack_size, bool realtime)
    : interface_name_(interface_name),
      enable_fd_(enable_fd),
      brs_(brs),
      rx_stack_size_(rx_stack_size),
      realtime_(realtime)
{
  ValidateInterfaceName();
  StartRuntime();
}

LinuxCANFD::LinuxCANFD(const std::string& interface_name,
                       const CAN::Configuration& config, size_t rx_stack_size,
                       bool realtime)
    : interface_name_(interface_name),
      enable_fd_(false),
      brs_(false),
      rx_stack_size_(rx_stack_size),
      realtime_(realtime)
{
  ValidateInterfaceName();

  // 兼容接口：只配置仲裁相位和模式，FD 状态保持系统原状。
  // Compatibility overload: nominal phase and mode only; FD state is untouched.
  FDCAN::Configuration fd_config{};
  fd_config.bitrate = config.bitrate;
  fd_config.sample_point = config.sample_point;
  fd_config.bit_timing = config.bit_timing;
  fd_config.mode = config.mode;

  REQUIRE(LinuxCANDetail::ValidateCanConfiguration(fd_config, false) == ErrorCode::OK);
  WaitForInterface();
  const ErrorCode config_result = ApplyLinkConfig(fd_config, false);
  REQUIRE(config_result == ErrorCode::OK);
  StartRuntime();
}

LinuxCANFD::LinuxCANFD(const std::string& interface_name,
                       const FDCAN::Configuration& config, size_t rx_stack_size,
                       bool realtime)
    : interface_name_(interface_name),
      enable_fd_(config.fd_mode.fd_enabled),
      brs_(config.fd_mode.brs),
      rx_stack_size_(rx_stack_size),
      realtime_(realtime)
{
  ValidateInterfaceName();
  REQUIRE(LinuxCANDetail::ValidateCanConfiguration(config, true) == ErrorCode::OK);
  WaitForInterface();
  const ErrorCode config_result = ApplyLinkConfig(config, true);
  REQUIRE(config_result == ErrorCode::OK);
  StartRuntime();
}

void LinuxCANFD::ValidateInterfaceName() const
{
  REQUIRE(!interface_name_.empty());
  REQUIRE(interface_name_.size() < IFNAMSIZ);
  REQUIRE(interface_name_.find('\0') == std::string::npos);
}

void LinuxCANFD::WaitForInterface()
{
  while (if_nametoindex(interface_name_.c_str()) == 0U)
  {
    XR_LOG_WARN("CAN interface %s does not exist, retrying...", interface_name_.c_str());
    Thread::Sleep(INTERFACE_RETRY_MS);
  }
}

void LinuxCANFD::StartRuntime()
{
  wake_fd_ = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
  REQUIRE(wake_fd_ >= 0);

  // 与 LinuxUART 一致：构造期完成等待与打开，调用方不再处理 down 状态。
  // Like LinuxUART: the constructor waits and opens, so callers never see down.
  const ErrorCode open_result = OpenSocket();
  REQUIRE(open_result == ErrorCode::OK);
  const ErrorCode start_result = StartReceiveThread();
  REQUIRE(start_result == ErrorCode::OK);
  open_.store(true, std::memory_order_release);
}

LinuxCANFD::~LinuxCANFD()
{
  const auto result = Close();
  REQUIRE(result == ErrorCode::OK);
}

bool LinuxCANFD::ConfigureRealtime(pthread_attr_t& attr) const
{
  const int min_priority = sched_get_priority_min(SCHED_FIFO);
  const int max_priority = sched_get_priority_max(SCHED_FIFO);
  if (min_priority < 0 || max_priority < 0 ||
      max_priority - min_priority < RX_REALTIME_PRIORITY)
  {
    return false;
  }

  sched_param param{};
  param.sched_priority = min_priority + RX_REALTIME_PRIORITY;
  if (pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED) != 0)
  {
    return false;
  }
  if (pthread_attr_setschedpolicy(&attr, SCHED_FIFO) != 0)
  {
    return false;
  }
  return pthread_attr_setschedparam(&attr, &param) == 0;
}

ErrorCode LinuxCANFD::StartReceiveThread()
{
  const size_t stack_size =
      std::max(rx_stack_size_, static_cast<size_t>(PTHREAD_STACK_MIN));

  // 无 CAP_SYS_NICE 时带 SCHED_FIFO 的创建会失败，退回默认调度策略再试一次。
  // Without CAP_SYS_NICE the SCHED_FIFO creation fails; retry with default scheduling.
  auto create = [&](bool realtime)
  {
    pthread_attr_t attr;
    if (pthread_attr_init(&attr) != 0)
    {
      return EAGAIN;
    }
    (void)pthread_attr_setstacksize(&attr, stack_size);
    if (realtime)
    {
      (void)ConfigureRealtime(attr);
    }
    const int result = pthread_create(&receive_thread_, &attr, ReceiveEntry, this);
    (void)pthread_attr_destroy(&attr);
    return result;
  };

  int result = create(realtime_);
  if (result != 0 && realtime_)
  {
    result = create(false);
  }
  if (result != 0)
  {
    return LinuxCANDetail::MapSocketErrno(result);
  }

  thread_started_ = true;
  return ErrorCode::OK;
}

ErrorCode LinuxCANFD::OpenSocket()
{
  const int fd = socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW);
  if (fd < 0)
  {
    return LinuxCANDetail::MapSocketErrno(errno);
  }
  auto fail = [fd](ErrorCode error)
  {
    (void)close(fd);
    return error;
  };

  ifreq request{};
  std::memcpy(request.ifr_name, interface_name_.c_str(), interface_name_.size() + 1);

  // 等待接口出现并 up；与 LinuxUART 构造期等待设备节点一致，重连也走这条路径。
  // Wait for the interface to appear and come up; reconnect uses the same path.
  for (;;)
  {
    if (ioctl(fd, SIOCGIFINDEX, &request) == 0)
    {
      ifreq flags{};
      std::memcpy(flags.ifr_name, interface_name_.c_str(), interface_name_.size() + 1);
      if (ioctl(fd, SIOCGIFFLAGS, &flags) == 0 && (flags.ifr_flags & IFF_UP) != 0)
      {
        break;
      }
    }
    if (stopping_.load(std::memory_order_acquire))
    {
      return fail(ErrorCode::STATE_ERR);
    }
    XR_LOG_WARN("CAN interface %s is not up, retrying...", interface_name_.c_str());
    Thread::Sleep(INTERFACE_RETRY_MS);
  }
  const int index = request.ifr_ifindex;

  // 仲裁丢失是总线上的正常现象，不是错误，不订阅。
  // Lost arbitration is normal on a shared bus, not an error; it is not subscribed.
  const can_err_mask_t errors =
      CAN_ERR_MASK & ~static_cast<can_err_mask_t>(CAN_ERR_LOSTARB);
  if (setsockopt(fd, SOL_CAN_RAW, CAN_RAW_ERR_FILTER, &errors, sizeof(errors)) < 0)
  {
    return fail(LinuxCANDetail::MapSocketErrno(errno));
  }

  // 按突发量放大接收缓冲；失败不致命 / Enlarge the RX buffer; failure is not fatal.
  int receive_buffer = RX_SOCKET_BUFFER;
  (void)setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &receive_buffer, sizeof(receive_buffer));

  sockaddr_can address{};
  address.can_family = AF_CAN;
  address.can_ifindex = index;
  if (bind(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) < 0)
  {
    return fail(LinuxCANDetail::MapSocketErrno(errno));
  }

  ifreq mtu{};
  std::memcpy(mtu.ifr_name, interface_name_.c_str(), interface_name_.size() + 1);
  if (ioctl(fd, SIOCGIFMTU, &mtu) < 0)
  {
    return fail(LinuxCANDetail::MapSocketErrno(errno));
  }
  bool mtu_supports_fd = false;
  const ErrorCode mtu_check = LinuxCANDetail::ResolveLinkFdSupport(
      static_cast<unsigned int>(index), mtu.ifr_mtu, mtu_supports_fd);
  if (mtu_check != ErrorCode::OK)
  {
    return fail(mtu_check);
  }

  // netlink 查询在锁外完成，避免重连阻塞发送；发布前持锁复核接口索引、UP 与 MTU 未变。
  // Run netlink query outside io_mutex_ so reconnect does not stall Send(); recheck
  // interface index, UP state, and MTU under io_mutex_ before publishing socket_fd_.
  std::lock_guard<std::mutex> lock(io_mutex_);
  if (stopping_.load(std::memory_order_acquire))
  {
    return fail(ErrorCode::STATE_ERR);
  }
  ifreq index_now{};
  std::memcpy(index_now.ifr_name, interface_name_.c_str(), interface_name_.size() + 1);
  ifreq flags_now{};
  std::memcpy(flags_now.ifr_name, interface_name_.c_str(), interface_name_.size() + 1);
  ifreq mtu_now{};
  std::memcpy(mtu_now.ifr_name, interface_name_.c_str(), interface_name_.size() + 1);
  if (ioctl(fd, SIOCGIFINDEX, &index_now) < 0 ||
      ioctl(fd, SIOCGIFFLAGS, &flags_now) < 0 || ioctl(fd, SIOCGIFMTU, &mtu_now) < 0)
  {
    return fail(LinuxCANDetail::MapSocketErrno(errno));
  }
  if (index_now.ifr_ifindex != index || (flags_now.ifr_flags & IFF_UP) == 0 ||
      mtu_now.ifr_mtu != mtu.ifr_mtu)
  {
    return fail(ErrorCode::STATE_ERR);
  }

  const bool allow_fd = enable_fd_.load(std::memory_order_acquire) && mtu_supports_fd;
  if (allow_fd)
  {
    const int enable = 1;
    if (setsockopt(fd, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &enable, sizeof(enable)) < 0)
    {
      return fail(LinuxCANDetail::MapSocketErrno(errno));
    }
  }

  socket_fd_ = fd;
  fd_available_.store(allow_fd, std::memory_order_release);
  return ErrorCode::OK;
}

void LinuxCANFD::ReopenSocket()
{
  {
    std::lock_guard<std::mutex> lock(io_mutex_);
    if (socket_fd_ >= 0)
    {
      (void)close(socket_fd_);
      socket_fd_ = -1;
    }
  }
  fd_available_.store(false, std::memory_order_release);

  // 接口被 down 或内核报告错误后自动重连，行为对齐 LinuxUART 的重连线程。
  // Reconnect after the link goes down, mirroring LinuxUART's reconnect loop.
  while (!stopping_.load(std::memory_order_acquire))
  {
    const ErrorCode result = OpenSocket();
    if (result == ErrorCode::OK)
    {
      return;
    }
    if (result != ErrorCode::STATE_ERR)
    {
      XR_LOG_ERROR("Cannot reopen CAN interface %s", interface_name_.c_str());
    }
    Thread::Sleep(INTERFACE_RETRY_MS);
  }
}

ErrorCode LinuxCANFD::Close()
{
  if (active_receiver == this)
  {
    return ErrorCode::BUSY;
  }

  ErrorCode result = ErrorCode::OK;
  if (thread_started_)
  {
    stopping_.store(true, std::memory_order_release);
    if (wake_fd_ >= 0)
    {
      const uint64_t wake = 1;
      ssize_t written;
      do
      {
        written = write(wake_fd_, &wake, sizeof(wake));
      } while (written < 0 && errno == EINTR);
      // EAGAIN 表示已有唤醒事件；其它错误也不提前返回，poll 超时会兜底。
      // EAGAIN means a wake is already pending; other errors are still not fatal
      // because the poll timeout lets the RX thread observe the stop request.
      if (written < 0 && errno != EAGAIN && errno != EWOULDBLOCK)
      {
        result = ErrorCode::FAILED;
      }
    }
    if (pthread_join(receive_thread_, nullptr) != 0)
    {
      result = ErrorCode::FAILED;
    }
    thread_started_ = false;
  }

  if (wake_fd_ >= 0)
  {
    (void)close(wake_fd_);
    wake_fd_ = -1;
  }

  // join 之后才关闭 socket，并持锁等待在途 write 结束。
  // Close the socket only after the join, holding the lock to drain in-flight sends.
  {
    std::lock_guard<std::mutex> lock(io_mutex_);
    if (socket_fd_ >= 0)
    {
      (void)close(socket_fd_);
      socket_fd_ = -1;
    }
  }

  open_.store(false, std::memory_order_release);
  fd_available_.store(false, std::memory_order_release);
  return result;
}

ErrorCode LinuxCANFD::SetConfig(const CAN::Configuration& config)
{
  // 兼容接口：只改仲裁相位和模式，FD 状态与数据相位保持原状。
  // Compatibility overload: nominal phase and mode only; FD state is untouched.
  FDCAN::Configuration fd_config{};
  fd_config.bitrate = config.bitrate;
  fd_config.sample_point = config.sample_point;
  fd_config.bit_timing = config.bit_timing;
  fd_config.mode = config.mode;
  return SetConfig(fd_config, false);
}

ErrorCode LinuxCANFD::SetConfig(const FDCAN::Configuration& config)
{
  return SetConfig(config, true);
}

ErrorCode LinuxCANFD::SetConfig(const FDCAN::Configuration& config, bool apply_fd)
{
  if (!open_.load(std::memory_order_acquire))
  {
    return ErrorCode::STATE_ERR;
  }

  const ErrorCode validation = LinuxCANDetail::ValidateCanConfiguration(config, apply_fd);
  if (validation != ErrorCode::OK)
  {
    return validation;
  }

  const ErrorCode result = ApplyLinkConfig(config, apply_fd);
  if (result != ErrorCode::OK)
  {
    XR_LOG_WARN("Cannot configure CAN interface %s: %d", interface_name_.c_str(),
                static_cast<int>(result));
    return result;
  }

  if (apply_fd)
  {
    enable_fd_.store(config.fd_mode.fd_enabled, std::memory_order_release);
    brs_.store(config.fd_mode.brs, std::memory_order_release);
  }
  return RefreshSocketCapabilities();
}

ErrorCode LinuxCANFD::ApplyLinkConfig(const FDCAN::Configuration& config, bool apply_fd)
{
  return LinuxCANDetail::ConfigureCanLink(interface_name_.c_str(), config, apply_fd);
}

ErrorCode LinuxCANFD::RefreshSocketCapabilities()
{
  const unsigned int index = if_nametoindex(interface_name_.c_str());
  if (index == 0U)
  {
    return ErrorCode::NOT_FOUND;
  }

  int mtu = 0;
  const ErrorCode result = LinuxCANDetail::ReadLinkMtu(interface_name_.c_str(), mtu);
  if (result != ErrorCode::OK)
  {
    return result;
  }

  bool mtu_supports_fd = false;
  const ErrorCode mtu_check =
      LinuxCANDetail::ResolveLinkFdSupport(index, mtu, mtu_supports_fd);
  if (mtu_check != ErrorCode::OK)
  {
    return mtu_check;
  }

  const bool use_fd = enable_fd_.load(std::memory_order_acquire) && mtu_supports_fd;

  std::lock_guard<std::mutex> lock(io_mutex_);
  if (socket_fd_ >= 0 && open_.load(std::memory_order_acquire))
  {
    const int enable = use_fd ? 1 : 0;
    if (setsockopt(socket_fd_, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &enable, sizeof(enable)) <
        0)
    {
      return LinuxCANDetail::MapSocketErrno(errno);
    }
  }
  // 即使 socket 正在重连，也先发布目标能力，重连会按同样规则重建。
  // Publish the target capability even while a reconnect is in progress; the reopen
  // derives the same state from the MTU and enable_fd_.
  fd_available_.store(use_fd, std::memory_order_release);
  return ErrorCode::OK;
}

ErrorCode LinuxCANFD::GetErrorState(CAN::ErrorState& state) const
{
  state = CAN::ErrorState{};
  return LinuxCANDetail::QueryCanErrorState(interface_name_.c_str(), state);
}

ErrorCode LinuxCANFD::Send(const void* frame, size_t size)
{
  std::lock_guard<std::mutex> lock(io_mutex_);
  if (socket_fd_ < 0 || !open_.load(std::memory_order_acquire) ||
      stopping_.load(std::memory_order_acquire))
  {
    return ErrorCode::STATE_ERR;
  }

  ssize_t result;
  do
  {
    result = write(socket_fd_, frame, size);
  } while (result < 0 && errno == EINTR);

  if (result < 0)
  {
    return LinuxCANDetail::MapSocketErrno(errno);
  }
  return result == static_cast<ssize_t>(size) ? ErrorCode::OK : ErrorCode::FAILED;
}

ErrorCode LinuxCANFD::AddMessage(const ClassicPack& pack)
{
  if (pack.type > Type::REMOTE_EXTENDED || !ValidId(pack.id, pack.type))
  {
    return ErrorCode::ARG_ERR;
  }
  if (pack.dlc > CAN_MAX_DLEN)
  {
    return ErrorCode::SIZE_ERR;
  }

  can_frame frame{};
  frame.can_id = EncodeId(pack.id, pack.type);
  frame.len = pack.dlc;
  if (!(frame.can_id & CAN_RTR_FLAG))
  {
    std::memcpy(frame.data, pack.data, pack.dlc);
  }
  return Send(&frame, CAN_MTU);
}

ErrorCode LinuxCANFD::AddMessage(const FDPack& pack)
{
  if (pack.type > Type::EXTENDED || !ValidId(pack.id, pack.type))
  {
    return ErrorCode::ARG_ERR;
  }
  if (pack.len > CANFD_MAX_DLEN)
  {
    return ErrorCode::SIZE_ERR;
  }
  if (!open_.load(std::memory_order_acquire))
  {
    return ErrorCode::STATE_ERR;
  }
  if (!fd_available_.load(std::memory_order_acquire))
  {
    return ErrorCode::NOT_SUPPORT;
  }

  canfd_frame frame{};
  frame.can_id = EncodeId(pack.id, pack.type);
  frame.len = WireLength(pack.len);
  frame.flags = brs_.load(std::memory_order_acquire) ? CANFD_BRS : 0;
  std::memcpy(frame.data, pack.data, pack.len);
  return Send(&frame, CANFD_MTU);
}

void* LinuxCANFD::ReceiveEntry(void* self)
{
  auto* driver = static_cast<LinuxCANFD*>(self);
  active_receiver = driver;

  char name[16] = {};
  (void)std::snprintf(name, sizeof(name), "can:%s", driver->interface_name_.c_str());
  (void)pthread_setname_np(pthread_self(), name);

  driver->ReceiveLoop();
  active_receiver = nullptr;
  return nullptr;
}

void LinuxCANFD::ReceiveLoop()
{
  while (!stopping_.load(std::memory_order_acquire))
  {
    // socket_fd_ 可能被重连替换，每轮重新读取 / The fd may change on reconnect.
    pollfd descriptors[2] = {{socket_fd_, POLLIN, 0}, {wake_fd_, POLLIN, 0}};
    const int result = poll(descriptors, 2, RX_POLL_TIMEOUT_MS);
    if (result < 0)
    {
      if (errno == EINTR)
      {
        continue;
      }
      ReopenSocket();
      continue;
    }
    if (result == 0)
    {
      // 超时只用于复核停止标志 / A timeout only rechecks the stop flag.
      continue;
    }
    if (descriptors[1].revents != 0)
    {
      break;
    }

    bool link_lost = false;
    if (descriptors[0].revents & POLLIN)
    {
      // 一次唤醒排空最多 RX_BATCH 帧，减少 poll/read 系统调用次数。
      // Drain up to RX_BATCH frames per wakeup to amortize poll/read syscalls.
      for (int budget = RX_BATCH; budget > 0; --budget)
      {
        canfd_frame frame{};
        const ssize_t size = read(socket_fd_, &frame, sizeof(frame));
        if (size == CAN_MTU || size == CANFD_MTU)
        {
          Dispatch(frame, static_cast<size_t>(size));
          continue;
        }
        if (size < 0 && errno == EINTR)
        {
          continue;
        }
        if (size < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
        {
          break;
        }
        link_lost = true;
        break;
      }
    }
    else if (descriptors[0].revents & (POLLERR | POLLHUP | POLLNVAL))
    {
      link_lost = true;
    }

    if (link_lost && !stopping_.load(std::memory_order_acquire))
    {
      XR_LOG_WARN("CAN interface %s stopped, reconnecting...", interface_name_.c_str());
      ReopenSocket();
    }
  }
  stopping_.store(true, std::memory_order_release);
}

void LinuxCANFD::Dispatch(const canfd_frame& frame, size_t size)
{
  if (size == CAN_MTU && frame.len <= CAN_MAX_DLEN)
  {
    if (frame.can_id & CAN_ERR_FLAG)
    {
      DispatchError(frame, frame.len);
      return;
    }

    ClassicPack pack{};
    pack.dlc = frame.len;
    pack.type = DecodeType(frame.can_id);
    pack.id =
        frame.can_id & ((frame.can_id & CAN_EFF_FLAG) ? CAN_EFF_MASK : CAN_SFF_MASK);
    if (!(frame.can_id & CAN_RTR_FLAG))
    {
      std::memcpy(pack.data, frame.data, pack.dlc);
    }
    CAN::OnMessage(pack, false);
    return;
  }

  if (size == CANFD_MTU && fd_available_.load(std::memory_order_acquire) &&
      frame.len <= CANFD_MAX_DLEN && !(frame.can_id & (CAN_RTR_FLAG | CAN_ERR_FLAG)))
  {
    FDPack pack{};
    pack.type = DecodeType(frame.can_id);
    pack.id =
        frame.can_id & ((frame.can_id & CAN_EFF_FLAG) ? CAN_EFF_MASK : CAN_SFF_MASK);
    pack.len = frame.len;
    std::memcpy(pack.data, frame.data, pack.len);
    FDCAN::OnMessage(pack, false);
  }
}

void LinuxCANFD::DispatchError(const canfd_frame& frame, uint8_t length)
{
  // 保留内核错误字节；事件 ID 使用 LibXR 的跨平台错误空间。
  // Linux error bytes are retained; IDs use LibXR's portable error namespace.
  ClassicPack pack{};
  pack.type = Type::ERROR;
  pack.dlc = length;
  const uint8_t copy_length = length < CAN_MAX_DLEN ? length : CAN_MAX_DLEN;
  std::memcpy(pack.data, frame.data, copy_length);

  pack.id = FromErrorID(LinuxCANDetail::FrameErrorID(frame, copy_length));
  CAN::OnMessage(pack, false);
}
}  // namespace LibXR
