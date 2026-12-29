// SocketCAN rtnetlink 配置与状态查询辅助实现 / SocketCAN rtnetlink configuration & query.
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include "linux_can_netlink.hpp"

#include <linux/can/netlink.h>
#include <linux/if_link.h>
#include <linux/netlink.h>
#include <linux/rtnetlink.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <array>
#include <cerrno>
#include <cstring>
#include <memory>
#include <new>

namespace LibXR::LinuxCANDetail
{
namespace
{

// rtnetlink 查询超时（微秒） / rtnetlink query timeout in microseconds.
constexpr long NETLINK_TIMEOUT_US = 200000;

constexpr uint32_t MODE_MASK = CAN_CTRLMODE_LOOPBACK | CAN_CTRLMODE_LISTENONLY |
                               CAN_CTRLMODE_3_SAMPLES | CAN_CTRLMODE_ONE_SHOT;

#ifdef CAN_CTRLMODE_XL
static_assert(static_cast<uint32_t>(CAN_CTRLMODE_XL) == LINK_CAN_CTRLMODE_XL);
#endif

constexpr bool LinkMtuSupported(int mtu) noexcept
{
  return mtu == CAN_MTU || mtu == CANFD_MTU || mtu == LINK_CANXL_MTU;
}

ErrorCode ReadLinkFlags(const char* interface_name, unsigned int& flags) noexcept
{
  const int fd = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
  if (fd < 0)
  {
    return MapSocketErrno(errno);
  }
  ifreq request{};
  std::memcpy(request.ifr_name, interface_name, std::strlen(interface_name) + 1);
  ErrorCode result = ErrorCode::OK;
  if (ioctl(fd, SIOCGIFFLAGS, &request) < 0)
  {
    result = MapSocketErrno(errno);
  }
  else
  {
    flags = static_cast<unsigned int>(request.ifr_flags);
  }
  (void)close(fd);
  return result;
}

bool HasBitTiming(const CAN::BitTiming& timing) noexcept
{
  return timing.brp != 0U || timing.prop_seg != 0U || timing.phase_seg1 != 0U ||
         timing.phase_seg2 != 0U || timing.sjw != 0U;
}

bool CompleteBitTiming(const CAN::BitTiming& timing) noexcept
{
  return timing.brp != 0U && timing.prop_seg != 0U && timing.phase_seg1 != 0U &&
         timing.phase_seg2 != 0U && timing.sjw != 0U;
}

bool HasDataTimingFields(const FDCAN::Configuration& config) noexcept
{
  const auto& timing = config.data_timing;
  return timing.brp != 0U || timing.prop_seg != 0U || timing.phase_seg1 != 0U ||
         timing.phase_seg2 != 0U || timing.sjw != 0U;
}

bool HasDataTiming(const FDCAN::Configuration& config) noexcept
{
  return config.data_bitrate != 0U || HasDataTimingFields(config);
}

bool CompleteDataTiming(const FDCAN::Configuration& config) noexcept
{
  const auto& timing = config.data_timing;
  return timing.brp != 0U && timing.prop_seg != 0U && timing.phase_seg1 != 0U &&
         timing.phase_seg2 != 0U && timing.sjw != 0U;
}

bool ValidSamplePoint(float sample_point) noexcept
{
  return sample_point >= 0.0f && sample_point < 1.0f;
}

bool ValidNominalTiming(uint32_t bitrate, const CAN::BitTiming& timing) noexcept
{
  if (bitrate == 0U && !HasBitTiming(timing))
  {
    return true;
  }
  if (HasBitTiming(timing))
  {
    return CompleteBitTiming(timing);
  }
  return true;
}

bool ValidDataTiming(const FDCAN::Configuration& config) noexcept
{
  if (!HasDataTimingFields(config))
  {
    return true;
  }
  return CompleteDataTiming(config);
}

bool FdRequested(const FDCAN::Configuration& config, bool apply_fd) noexcept
{
  return apply_fd && config.fd_mode.fd_enabled;
}

uint32_t ModeFlags(const CAN::Mode& mode) noexcept
{
  uint32_t flags = 0U;
  if (mode.loopback)
  {
    flags |= CAN_CTRLMODE_LOOPBACK;
  }
  if (mode.listen_only)
  {
    flags |= CAN_CTRLMODE_LISTENONLY;
  }
  if (mode.triple_sampling)
  {
    flags |= CAN_CTRLMODE_3_SAMPLES;
  }
  if (mode.one_shot)
  {
    flags |= CAN_CTRLMODE_ONE_SHOT;
  }
  return flags;
}

can_bittiming ToKernelBittiming(uint32_t bitrate, float sample_point,
                                const CAN::BitTiming& timing) noexcept
{
  can_bittiming result{};
  result.bitrate = bitrate;
  if (sample_point > 0.0f)
  {
    // 内核 sample_point 单位是千分之一（0~999）。
    // The kernel expresses sample_point in one-tenth of a percent.
    const uint32_t scaled = static_cast<uint32_t>(sample_point * 1000.0f + 0.5f);
    result.sample_point = scaled > 999U ? 999U : scaled;
  }
  result.brp = timing.brp;
  result.prop_seg = timing.prop_seg;
  result.phase_seg1 = timing.phase_seg1;
  result.phase_seg2 = timing.phase_seg2;
  result.sjw = timing.sjw;
  return result;
}

can_bittiming ToKernelDataBittiming(const FDCAN::Configuration& config) noexcept
{
  can_bittiming result{};
  result.bitrate = config.data_bitrate;
  if (config.data_sample_point > 0.0f)
  {
    const uint32_t scaled =
        static_cast<uint32_t>(config.data_sample_point * 1000.0f + 0.5f);
    result.sample_point = scaled > 999U ? 999U : scaled;
  }
  result.brp = config.data_timing.brp;
  result.prop_seg = config.data_timing.prop_seg;
  result.phase_seg1 = config.data_timing.phase_seg1;
  result.phase_seg2 = config.data_timing.phase_seg2;
  result.sjw = config.data_timing.sjw;
  return result;
}

// RTM_NEWLINK 消息构造器 / RTM_NEWLINK message builder.
class NetlinkMessage
{
 public:
  NetlinkMessage(uint16_t type, uint16_t flags, int ifindex, uint16_t interface_flags,
                 uint32_t interface_change)
  {
    std::memset(buffer_.data(), 0, buffer_.size());
    auto* header = reinterpret_cast<nlmsghdr*>(buffer_.data());
    header->nlmsg_len = static_cast<uint32_t>(NLMSG_LENGTH(sizeof(ifinfomsg)));
    header->nlmsg_type = type;
    header->nlmsg_flags = flags;
    header->nlmsg_seq = 1U;
    auto* info = static_cast<ifinfomsg*>(NLMSG_DATA(header));
    info->ifi_family = AF_UNSPEC;
    info->ifi_index = ifindex;
    info->ifi_flags = interface_flags;
    info->ifi_change = interface_change;
  }

  bool Add(uint16_t type, const void* data, size_t length)
  {
    auto* header = reinterpret_cast<nlmsghdr*>(buffer_.data());
    const size_t offset = NLMSG_ALIGN(header->nlmsg_len);
    const size_t attribute_length = RTA_LENGTH(length);
    const size_t total = RTA_ALIGN(attribute_length);
    if (offset + total > buffer_.size())
    {
      return false;
    }
    auto* attribute = reinterpret_cast<rtattr*>(buffer_.data() + offset);
    std::memset(attribute, 0, total);
    attribute->rta_type = type;
    attribute->rta_len = static_cast<uint16_t>(attribute_length);
    if (data != nullptr && length != 0U)
    {
      std::memcpy(RTA_DATA(attribute), data, length);
    }
    header->nlmsg_len = static_cast<uint32_t>(offset + total);
    return true;
  }

  bool BeginNested(uint16_t type, rtattr*& attribute)
  {
    auto* header = reinterpret_cast<nlmsghdr*>(buffer_.data());
    const size_t offset = NLMSG_ALIGN(header->nlmsg_len);
    const size_t total = RTA_ALIGN(RTA_LENGTH(0));
    if (offset + total > buffer_.size())
    {
      return false;
    }
    attribute = reinterpret_cast<rtattr*>(buffer_.data() + offset);
    std::memset(attribute, 0, total);
    attribute->rta_type = static_cast<uint16_t>(type | NLA_F_NESTED);
    attribute->rta_len = static_cast<uint16_t>(RTA_LENGTH(0));
    header->nlmsg_len = static_cast<uint32_t>(offset + total);
    return true;
  }

  void EndNested(rtattr* attribute)
  {
    auto* header = reinterpret_cast<nlmsghdr*>(buffer_.data());
    const auto* base = reinterpret_cast<const uint8_t*>(buffer_.data());
    const auto* start = reinterpret_cast<const uint8_t*>(attribute);
    attribute->rta_len = static_cast<uint16_t>(base + header->nlmsg_len - start);
  }

  ErrorCode Send(int fd) const
  {
    const auto* header = reinterpret_cast<const nlmsghdr*>(buffer_.data());
    ssize_t written = 0;
    do
    {
      written = send(fd, buffer_.data(), header->nlmsg_len, 0);
    } while (written < 0 && errno == EINTR);
    if (written < 0)
    {
      return MapSocketErrno(errno);
    }
    return written == static_cast<ssize_t>(header->nlmsg_len) ? ErrorCode::OK
                                                              : ErrorCode::FAILED;
  }

 private:
  alignas(nlmsghdr) std::array<uint8_t, 512> buffer_{};
};

int OpenNetlinkRoute()
{
  const int fd = socket(AF_NETLINK, SOCK_RAW | SOCK_CLOEXEC, NETLINK_ROUTE);
  if (fd < 0)
  {
    return -1;
  }
  timeval timeout{};
  timeout.tv_usec = NETLINK_TIMEOUT_US;
  (void)setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
  return fd;
}

// 等待 RTM_NEWLINK 的 ACK；超时返回 TIMEOUT，内核错误码按 MapSocketErrno 映射。
// Wait for RTM_NEWLINK ACK; return TIMEOUT on timeout, mapped errno otherwise.
ErrorCode WaitNetlinkAck(int fd)
{
  alignas(nlmsghdr) std::array<uint8_t, 1024> reply{};
  for (;;)
  {
    ssize_t size = 0;
    do
    {
      size = recv(fd, reply.data(), reply.size(), 0);
    } while (size < 0 && errno == EINTR);
    if (size < 0)
    {
      return (errno == EAGAIN || errno == EWOULDBLOCK) ? ErrorCode::TIMEOUT
                                                       : MapSocketErrno(errno);
    }
    if (size == 0)
    {
      return ErrorCode::FAILED;
    }
    int remaining = static_cast<int>(size);
    for (auto* header = reinterpret_cast<nlmsghdr*>(reply.data());
         NLMSG_OK(header, remaining); header = NLMSG_NEXT(header, remaining))
    {
      if (header->nlmsg_type != NLMSG_ERROR)
      {
        continue;
      }
      if (header->nlmsg_len < NLMSG_LENGTH(sizeof(nlmsgerr)))
      {
        return ErrorCode::FAILED;
      }
      const auto* error = reinterpret_cast<const nlmsgerr*>(NLMSG_DATA(header));
      return error->error == 0 ? ErrorCode::OK : MapSocketErrno(-error->error);
    }
  }
}

ErrorCode SendLinkState(int netlink_fd, unsigned int ifindex, bool up)
{
  NetlinkMessage message(RTM_NEWLINK, NLM_F_REQUEST | NLM_F_ACK,
                         static_cast<int>(ifindex), up ? IFF_UP : 0U, IFF_UP);
  const ErrorCode result = message.Send(netlink_fd);
  if (result != ErrorCode::OK)
  {
    return result;
  }
  return WaitNetlinkAck(netlink_fd);
}

ErrorCode SendLinkMtu(int netlink_fd, unsigned int ifindex, int mtu)
{
  NetlinkMessage message(RTM_NEWLINK, NLM_F_REQUEST | NLM_F_ACK,
                         static_cast<int>(ifindex), 0U, 0U);
  if (!message.Add(static_cast<uint16_t>(IFLA_MTU), &mtu, sizeof(mtu)))
  {
    return ErrorCode::NO_BUFF;
  }
  const ErrorCode result = message.Send(netlink_fd);
  if (result != ErrorCode::OK)
  {
    return result;
  }
  return WaitNetlinkAck(netlink_fd);
}

// 按 iproute2 生成 IFLA_LINKINFO/IFLA_INFO_DATA 的方式下发 bittiming/ctrlmode。
// Submit bittiming/ctrlmode the same way iproute2 builds IFLA_LINKINFO.
ErrorCode SendLinkConfig(int netlink_fd, unsigned int ifindex,
                         const FDCAN::Configuration& config, bool apply_fd)
{
  NetlinkMessage message(RTM_NEWLINK, NLM_F_REQUEST | NLM_F_ACK,
                         static_cast<int>(ifindex), 0U, 0U);

  rtattr* link_info = nullptr;
  if (!message.BeginNested(static_cast<uint16_t>(IFLA_LINKINFO), link_info) ||
      !message.Add(static_cast<uint16_t>(IFLA_INFO_KIND), "can", sizeof("can")))
  {
    return ErrorCode::NO_BUFF;
  }

  rtattr* info_data = nullptr;
  if (!message.BeginNested(static_cast<uint16_t>(IFLA_INFO_DATA), info_data))
  {
    return ErrorCode::NO_BUFF;
  }

  if (config.bitrate != 0U || HasBitTiming(config.bit_timing))
  {
    const can_bittiming bittiming =
        ToKernelBittiming(config.bitrate, config.sample_point, config.bit_timing);
    if (!message.Add(static_cast<uint16_t>(IFLA_CAN_BITTIMING), &bittiming,
                     sizeof(bittiming)))
    {
      return ErrorCode::NO_BUFF;
    }
  }

  const bool fd_enabled = FdRequested(config, apply_fd);
  if (fd_enabled)
  {
    const can_bittiming data_bittiming = ToKernelDataBittiming(config);
    if (!message.Add(static_cast<uint16_t>(IFLA_CAN_DATA_BITTIMING), &data_bittiming,
                     sizeof(data_bittiming)))
    {
      return ErrorCode::NO_BUFF;
    }
  }

  can_ctrlmode control_mode{};
  control_mode.mask = MODE_MASK;
  if (apply_fd)
  {
    control_mode.mask |= CAN_CTRLMODE_FD;
    if (fd_enabled)
    {
      control_mode.flags |= CAN_CTRLMODE_FD;
    }
  }
  control_mode.flags |= ModeFlags(config.mode);
  if (!message.Add(static_cast<uint16_t>(IFLA_CAN_CTRLMODE), &control_mode,
                   sizeof(control_mode)))
  {
    return ErrorCode::NO_BUFF;
  }

  message.EndNested(info_data);
  message.EndNested(link_info);

  const ErrorCode result = message.Send(netlink_fd);
  if (result != ErrorCode::OK)
  {
    return result;
  }
  return WaitNetlinkAck(netlink_fd);
}

// 遍历单层 rtnetlink TLV 属性块 / Iterate one rtnetlink TLV attribute layer.
template <typename Fn>
void ForEachRtAttr(const uint8_t* attributes, size_t attributes_len,
                   Fn&& visitor) noexcept
{
  size_t offset = 0;
  while (offset + sizeof(rtattr) <= attributes_len)
  {
    const auto* attribute = reinterpret_cast<const rtattr*>(attributes + offset);
    if (attribute->rta_len < sizeof(rtattr) ||
        offset + attribute->rta_len > attributes_len)
    {
      break;
    }
    const uint16_t type = static_cast<uint16_t>(attribute->rta_type & NLA_TYPE_MASK);
    const uint8_t* value = attributes + offset + sizeof(rtattr);
    const size_t value_len = attribute->rta_len - sizeof(rtattr);
    visitor(type, value, value_len);
    offset += RTA_ALIGN(attribute->rta_len);
  }
}

void ParseCanInfoDataAttributes(const uint8_t* attributes, size_t attributes_len,
                                LinkSnapshot& snapshot) noexcept
{
  ForEachRtAttr(
      attributes, attributes_len,
      [&](uint16_t type, const uint8_t* value, size_t value_len)
      {
        switch (type)
        {
          case IFLA_CAN_CTRLMODE:
            if (value_len >= sizeof(can_ctrlmode))
            {
              can_ctrlmode mode{};
              std::memcpy(&mode, value, sizeof(mode));
              snapshot.has_ctrlmode = true;
              snapshot.ctrlmode_flags = mode.flags;
            }
            break;
          case IFLA_CAN_BERR_COUNTER:
            if (value_len >= sizeof(can_berr_counter))
            {
              can_berr_counter counter{};
              std::memcpy(&counter, value, sizeof(counter));
              // 内核在 bus-off 时报告 256，而 ErrorState 用 uint8_t 表示，需要裁剪。
              // The kernel reports 256 while bus-off; ErrorState carries a uint8_t.
              snapshot.error_state.tx_error_counter =
                  static_cast<uint8_t>(counter.txerr > 255U ? 255U : counter.txerr);
              snapshot.error_state.rx_error_counter =
                  static_cast<uint8_t>(counter.rxerr > 255U ? 255U : counter.rxerr);
            }
            break;
          case IFLA_CAN_STATE:
            if (value_len >= sizeof(uint32_t))
            {
              uint32_t controller_state = 0;
              std::memcpy(&controller_state, value, sizeof(controller_state));
              snapshot.error_state.bus_off = controller_state == CAN_STATE_BUS_OFF;
              snapshot.error_state.error_passive =
                  controller_state == CAN_STATE_ERROR_PASSIVE;
              snapshot.error_state.error_warning =
                  controller_state == CAN_STATE_ERROR_WARNING;
            }
            break;
          default:
            break;
        }
      });
}

void ParseLinkInfoAttributes(const uint8_t* attributes, size_t attributes_len,
                             LinkSnapshot& snapshot) noexcept
{
  const uint8_t* info_data = nullptr;
  size_t info_data_len = 0U;

  ForEachRtAttr(attributes, attributes_len,
                [&](uint16_t type, const uint8_t* value, size_t value_len)
                {
                  if (type == IFLA_INFO_KIND && value_len > 0U)
                  {
                    const size_t kind_len =
                        strnlen(reinterpret_cast<const char*>(value), value_len);
                    if ((kind_len == 4U && std::memcmp(value, "vcan", 4U) == 0) ||
                        (kind_len == 5U && std::memcmp(value, "vxcan", 5U) == 0))
                    {
                      snapshot.is_virtual_can = true;
                    }
                    else if (kind_len == 3U && std::memcmp(value, "can", 3U) == 0)
                    {
                      snapshot.is_real_can = true;
                    }
                  }
                  else if (type == IFLA_INFO_DATA)
                  {
                    info_data = value;
                    info_data_len = value_len;
                  }
                });

  if (snapshot.is_real_can && info_data != nullptr)
  {
    ParseCanInfoDataAttributes(info_data, info_data_len, snapshot);
  }
}

ErrorCode QueryLinkSnapshot(unsigned int index, LinkSnapshot& snapshot) noexcept
{
  if (index == 0U)
  {
    return ErrorCode::NOT_FOUND;
  }

  const int netlink = OpenNetlinkRoute();
  if (netlink < 0)
  {
    return MapSocketErrno(errno);
  }

  struct
  {
    nlmsghdr header;
    ifinfomsg info;
  } request{};
  request.header.nlmsg_len = NLMSG_LENGTH(sizeof(ifinfomsg));
  request.header.nlmsg_type = RTM_GETLINK;
  request.header.nlmsg_flags = NLM_F_REQUEST;
  request.header.nlmsg_seq = 1;
  request.info.ifi_family = AF_UNSPEC;
  request.info.ifi_index = static_cast<int>(index);

  ErrorCode result = ErrorCode::FAILED;
  ssize_t sent = 0;
  do
  {
    sent = send(netlink, &request, request.header.nlmsg_len, 0);
  } while (sent < 0 && errno == EINTR);
  if (sent >= 0)
  {
    ssize_t peeked = 0;
    do
    {
      peeked = recv(netlink, nullptr, 0, MSG_PEEK | MSG_TRUNC);
    } while (peeked < 0 && errno == EINTR);
    if (peeked > 0)
    {
      const size_t total_len = static_cast<size_t>(peeked);
      const size_t header_slots = (total_len + sizeof(nlmsghdr) - 1U) / sizeof(nlmsghdr);
      std::unique_ptr<nlmsghdr[]> buffer(new (std::nothrow) nlmsghdr[header_slots]);
      if (!buffer)
      {
        (void)close(netlink);
        return ErrorCode::NO_MEM;
      }
      const size_t cap_bytes = header_slots * sizeof(nlmsghdr);

      ssize_t received = 0;
      do
      {
        received = recv(netlink, buffer.get(), cap_bytes, MSG_TRUNC);
      } while (received < 0 && errno == EINTR);
      if (received > 0)
      {
        const size_t actual_len = static_cast<size_t>(received);
        result = actual_len <= cap_bytes
                     ? ParseLinkSnapshot(reinterpret_cast<const uint8_t*>(buffer.get()),
                                         actual_len, snapshot)
                     : ErrorCode::FAILED;
      }
      else if (received < 0)
      {
        result = (errno == EAGAIN || errno == EWOULDBLOCK) ? ErrorCode::TIMEOUT
                                                           : MapSocketErrno(errno);
      }
    }
    else if (peeked < 0)
    {
      result = (errno == EAGAIN || errno == EWOULDBLOCK) ? ErrorCode::TIMEOUT
                                                         : MapSocketErrno(errno);
    }
  }
  else
  {
    result = MapSocketErrno(errno);
  }

  (void)close(netlink);
  return result;
}

}  // namespace

ErrorCode MapSocketErrno(int error) noexcept
{
  switch (error)
  {
    case EAGAIN:
    case ENOBUFS:
      return ErrorCode::FULL;
    case ENODEV:
    case ENXIO:
    case ENOENT:
      return ErrorCode::NOT_FOUND;
    case ENETDOWN:
    case ENETUNREACH:
    case EBADF:
      return ErrorCode::STATE_ERR;
    case EINVAL:
      return ErrorCode::ARG_ERR;
    case EBUSY:
      return ErrorCode::BUSY;
    case ETIMEDOUT:
      return ErrorCode::TIMEOUT;
    case EOPNOTSUPP:
    case ENOPROTOOPT:
    case EPROTONOSUPPORT:
    case EAFNOSUPPORT:
      return ErrorCode::NOT_SUPPORT;
    default:
      return ErrorCode::FAILED;
  }
}

ErrorCode ReadLinkMtu(const char* interface_name, int& mtu) noexcept
{
  const int fd = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
  if (fd < 0)
  {
    return MapSocketErrno(errno);
  }
  ifreq request{};
  std::memcpy(request.ifr_name, interface_name, std::strlen(interface_name) + 1);
  ErrorCode result = ErrorCode::OK;
  if (ioctl(fd, SIOCGIFMTU, &request) < 0)
  {
    result = MapSocketErrno(errno);
  }
  else
  {
    mtu = request.ifr_mtu;
  }
  (void)close(fd);
  return result;
}

ErrorCode ValidateCanConfiguration(const FDCAN::Configuration& config,
                                   bool apply_fd) noexcept
{
  if (!ValidSamplePoint(config.sample_point) ||
      !ValidSamplePoint(config.data_sample_point) ||
      !ValidNominalTiming(config.bitrate, config.bit_timing) || !ValidDataTiming(config))
  {
    return ErrorCode::ARG_ERR;
  }

  if (FdRequested(config, apply_fd))
  {
    // 内核开启 FD 时要求同时给出仲裁相位与数据相位。
    // Enabling FD requires both nominal and data bittiming.
    if (config.bitrate == 0U && !CompleteBitTiming(config.bit_timing))
    {
      return ErrorCode::ARG_ERR;
    }
    if (config.data_bitrate == 0U && !CompleteDataTiming(config))
    {
      return ErrorCode::ARG_ERR;
    }
  }
  else if (HasDataTiming(config))
  {
    return ErrorCode::ARG_ERR;  // FD 未开启却给了数据相位 / Data phase without FD.
  }
  // 显式时序需要用控制器时钟把 brp 换算为 tq，目前尚未查询该时钟。
  // Explicit timing needs the controller clock to convert brp to tq.
  if (HasBitTiming(config.bit_timing) || HasDataTimingFields(config))
  {
    return ErrorCode::NOT_SUPPORT;
  }
  return ErrorCode::OK;
}

ErrorCode ParseLinkSnapshot(const uint8_t* data, size_t size,
                            LinkSnapshot& snapshot) noexcept
{
  size_t offset = 0;
  while (offset + sizeof(nlmsghdr) <= size)
  {
    const auto* header = reinterpret_cast<const nlmsghdr*>(data + offset);
    if (header->nlmsg_len < sizeof(nlmsghdr) || offset + header->nlmsg_len > size)
    {
      break;
    }
    offset += NLMSG_ALIGN(header->nlmsg_len);

    if (header->nlmsg_type == NLMSG_ERROR)
    {
      if (header->nlmsg_len >= NLMSG_LENGTH(sizeof(nlmsgerr)))
      {
        const auto* err = reinterpret_cast<const nlmsgerr*>(NLMSG_DATA(header));
        if (err->error == 0)
        {
          continue;
        }
        return MapSocketErrno(-err->error);
      }
      return ErrorCode::FAILED;
    }
    if (header->nlmsg_type != RTM_NEWLINK)
    {
      continue;
    }

    const size_t payload = header->nlmsg_len - NLMSG_HDRLEN;
    if (payload < NLMSG_ALIGN(sizeof(ifinfomsg)))
    {
      continue;
    }

    const auto* info = reinterpret_cast<const ifinfomsg*>(NLMSG_DATA(header));
    const uint8_t* attributes =
        reinterpret_cast<const uint8_t*>(info) + NLMSG_ALIGN(sizeof(ifinfomsg));
    const size_t attributes_len = payload - NLMSG_ALIGN(sizeof(ifinfomsg));
    ForEachRtAttr(attributes, attributes_len,
                  [&](uint16_t type, const uint8_t* value, size_t value_len)
                  {
                    if (type == IFLA_LINKINFO)
                    {
                      ParseLinkInfoAttributes(value, value_len, snapshot);
                    }
                  });
    return ErrorCode::OK;
  }

  return ErrorCode::FAILED;
}

ErrorCode EvaluateLinkFdSupport(const LinkSnapshot& snapshot, int mtu,
                                bool& out_mtu_supports_fd) noexcept
{
  out_mtu_supports_fd = false;
  if (!LinkMtuSupported(mtu))
  {
    return ErrorCode::NOT_SUPPORT;
  }

  if (snapshot.has_ctrlmode && (snapshot.ctrlmode_flags & LINK_CAN_CTRLMODE_XL) != 0U)
  {
    return ErrorCode::NOT_SUPPORT;
  }

  if (mtu == LINK_CANXL_MTU)
  {
    if (!snapshot.is_virtual_can)
    {
      return ErrorCode::NOT_SUPPORT;
    }
    out_mtu_supports_fd = true;
    return ErrorCode::OK;
  }

  out_mtu_supports_fd = (mtu == CANFD_MTU);
  return ErrorCode::OK;
}

ErrorCode ResolveLinkFdSupport(unsigned int ifindex, int mtu, bool& out_mtu_supports_fd)
{
  out_mtu_supports_fd = false;
  if (!LinkMtuSupported(mtu))
  {
    return ErrorCode::NOT_SUPPORT;
  }

  LinkSnapshot snapshot{};
  const ErrorCode result = QueryLinkSnapshot(ifindex, snapshot);
  if (result != ErrorCode::OK)
  {
    return result;
  }
  return EvaluateLinkFdSupport(snapshot, mtu, out_mtu_supports_fd);
}

ErrorCode QueryCanErrorState(const char* interface_name, CAN::ErrorState& state)
{
  const unsigned int index = if_nametoindex(interface_name);
  if (index == 0U)
  {
    return ErrorCode::NOT_FOUND;
  }
  LinkSnapshot snapshot{};
  const ErrorCode result = QueryLinkSnapshot(index, snapshot);
  if (result == ErrorCode::OK)
  {
    state = snapshot.error_state;
  }
  return result;
}

ErrorCode ConfigureCanLink(const char* interface_name, const FDCAN::Configuration& config,
                           bool apply_fd)
{
  const unsigned int index = if_nametoindex(interface_name);
  if (index == 0U)
  {
    return ErrorCode::NOT_FOUND;
  }

  unsigned int previous_flags = 0U;
  ErrorCode result = ReadLinkFlags(interface_name, previous_flags);
  if (result != ErrorCode::OK)
  {
    return result;
  }

  int current_mtu = 0;
  result = ReadLinkMtu(interface_name, current_mtu);
  if (result != ErrorCode::OK)
  {
    return result;
  }

  LinkSnapshot snapshot{};
  result = QueryLinkSnapshot(index, snapshot);
  if (result != ErrorCode::OK)
  {
    return result;
  }
  if (snapshot.is_virtual_can ||
      (snapshot.has_ctrlmode && (snapshot.ctrlmode_flags & LINK_CAN_CTRLMODE_XL) != 0U) ||
      current_mtu > static_cast<int>(CANFD_MTU))
  {
    return ErrorCode::NOT_SUPPORT;
  }

  const int netlink_fd = OpenNetlinkRoute();
  if (netlink_fd < 0)
  {
    return MapSocketErrno(errno);
  }

  // bittiming/ctrlmode 只允许在接口 down 时修改，因此先停接口再配置。
  // bittiming/ctrlmode may only change while the link is down.
  if ((previous_flags & IFF_UP) != 0U)
  {
    result = SendLinkState(netlink_fd, index, false);
  }

  if (result == ErrorCode::OK)
  {
    result = SendLinkConfig(netlink_fd, index, config, apply_fd);
  }

  if (result == ErrorCode::OK && apply_fd)
  {
    // FD 开关决定 MTU；部分内核不会自动切换，这里显式补齐。
    // FD mode decides the MTU; some kernels do not switch it implicitly.
    const int target_mtu = config.fd_mode.fd_enabled ? CANFD_MTU : CAN_MTU;
    int mtu = 0;
    result = ReadLinkMtu(interface_name, mtu);
    if (result == ErrorCode::OK && mtu != target_mtu)
    {
      result = SendLinkMtu(netlink_fd, index, target_mtu);
    }
  }

  if (result == ErrorCode::OK)
  {
    result = SendLinkState(netlink_fd, index, true);
  }

  (void)close(netlink_fd);

  if (result != ErrorCode::OK && (previous_flags & IFF_UP) != 0U)
  {
    // 失败时尽力恢复原来的 up 状态 / Best-effort restore of the previous up state.
    const int restore_fd = OpenNetlinkRoute();
    if (restore_fd >= 0)
    {
      (void)SendLinkState(restore_fd, index, true);
      (void)close(restore_fd);
    }
  }
  return result;
}

}  // namespace LibXR::LinuxCANDetail
