#include "linux_hardware_id.hpp"

#include <fcntl.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

namespace LibXR
{

namespace
{

int HexNibble(char c) noexcept
{
  if (c >= '0' && c <= '9')
  {
    return c - '0';
  }
  if (c >= 'a' && c <= 'f')
  {
    return 10 + (c - 'a');
  }
  if (c >= 'A' && c <= 'F')
  {
    return 10 + (c - 'A');
  }
  return -1;
}

ssize_t ReadFileNoHeap(const char* path, char* buf, size_t cap) noexcept
{
  const int fd = ::open(path, O_RDONLY | O_CLOEXEC);
  if (fd < 0)
  {
    return -1;
  }
  size_t total = 0U;
  while (total < cap)
  {
    const ssize_t n = ::read(fd, buf + total, cap - total);
    if (n > 0)
    {
      total += static_cast<size_t>(n);
    }
    else if (n == 0)
    {
      break;
    }
    else if (errno != EINTR)
    {
      ::close(fd);
      return -1;
    }
  }
  ::close(fd);
  return static_cast<ssize_t>(total);
}

bool TryReadMachineIdFile(const char* path, uint8_t out[16]) noexcept
{
  char raw[36]{};
  const ssize_t n = ReadFileNoHeap(path, raw, sizeof(raw));
  if (n < 32 || n > 34)
  {
    return false;
  }
  return LinuxHardwareID::ParseMachineIdHex(raw, static_cast<size_t>(n), out);
}

}  // namespace

bool LinuxHardwareID::ParseMachineIdHex(const char* text, size_t len,
                                        uint8_t out[16]) noexcept
{
  if (text == nullptr || out == nullptr)
  {
    return false;
  }
  if (!(len == 32U || (len == 33U && text[32] == '\n') ||
        (len == 34U && text[32] == '\r' && text[33] == '\n')))
  {
    return false;
  }

  uint8_t tmp[16]{};
  bool any_nonzero = false;
  for (size_t i = 0U; i < 16U; ++i)
  {
    const int hi = HexNibble(text[i * 2U]);
    const int lo = HexNibble(text[i * 2U + 1U]);
    if (hi < 0 || lo < 0)
    {
      return false;
    }
    tmp[i] = static_cast<uint8_t>((hi << 4) | lo);
    if (tmp[i] != 0U)
    {
      any_nonzero = true;
    }
  }
  if (!any_nonzero)
  {
    return false;
  }
  std::memcpy(out, tmp, sizeof(tmp));
  return true;
}

LinuxHardwareID::LinuxHardwareID() noexcept
{
  uint8_t decoded[16]{};
  if (TryReadMachineIdFile("/etc/machine-id", decoded) ||
      TryReadMachineIdFile("/var/lib/dbus/machine-id", decoded))
  {
    Assign(decoded, sizeof(decoded));
  }
}

}  // namespace LibXR
