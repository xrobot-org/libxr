#pragma once

#include <cstddef>
#include <string_view>

#include "gpio.hpp"
#include "libxr.hpp"
#include "ramfs.hpp"
#include "test_assert.hpp"

namespace power_test
{

struct ScopedStdioCapture
{
  explicit ScopedStdioCapture()
      : prev_write(LibXR::STDIO::write_),
        prev_mutex(LibXR::STDIO::write_mutex_),
        prev_stream(LibXR::STDIO::write_stream_)
  {
    LibXR::STDIO::write_ = &pipe.GetWritePort();
    LibXR::STDIO::write_mutex_ = &mutex;
    LibXR::STDIO::write_stream_ = nullptr;
  }

  ~ScopedStdioCapture()
  {
    LibXR::STDIO::write_ = prev_write;
    LibXR::STDIO::write_mutex_ = prev_mutex;
    LibXR::STDIO::write_stream_ = prev_stream;
  }

  std::string_view ReadAll()
  {
    const size_t avail = pipe.GetReadPort().Size();
    TEST_ASSERT(avail < sizeof(buf));
    if (avail > 0U)
    {
      LibXR::ReadOperation op;
      TEST_ASSERT(pipe.GetReadPort()(LibXR::RawData{buf, avail}, op) ==
                  LibXR::ErrorCode::OK);
    }
    buf[avail] = '\0';
    return std::string_view(buf, avail);
  }

  LibXR::Pipe pipe{128};
  LibXR::Mutex mutex;
  LibXR::WritePort* prev_write = nullptr;
  LibXR::Mutex* prev_mutex = nullptr;
  LibXR::WritePort::Stream* prev_stream = nullptr;
  char buf[128] = {};
};

class FixedGPIO : public LibXR::GPIO
{
 public:
  explicit FixedGPIO(bool level) : level_(level) {}

  bool Read() override { return level_; }
  void Write(bool) override {}
  LibXR::ErrorCode EnableInterrupt() override { return LibXR::ErrorCode::OK; }
  LibXR::ErrorCode DisableInterrupt() override { return LibXR::ErrorCode::OK; }
  LibXR::ErrorCode SetConfig(Configuration) override { return LibXR::ErrorCode::OK; }

 private:
  bool level_;
};

inline int Run(LibXR::RamFS::File& command, const char* arg)
{
  char name[] = "power";
  char buffer[16] = {};
  char* argv[2] = {name, buffer};
  if (arg == nullptr)
  {
    return command.Run(1, argv);
  }
  for (int i = 0; arg[i] != '\0' && i < 15; i++)
  {
    buffer[i] = arg[i];
  }
  return command.Run(2, argv);
}

}  // namespace power_test
