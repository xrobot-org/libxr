/**
 * @file usb_test_stubs.hpp
 * @brief USB 测试共用的轻量桩类 / Shared thin test stubs for USB unit tests
 */

#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <thread>

#include "flash.hpp"
#include "test_assert.hpp"
#include "usb/core/usb_service.hpp"

namespace LibXRUsbTest
{

class StubDeviceService : public LibXR::USB::DeviceService
{
 protected:
  void ServiceHardware(bool) override {}
  void MaskInterrupt() override {}
  void UnmaskInterrupt() override {}
};

class RamFlash : public LibXR::Flash
{
 public:
  RamFlash(size_t min_erase_size, size_t min_write_size, LibXR::RawData area)
      : Flash(min_erase_size, min_write_size, area), area_(area)
  {
  }

  LibXR::ErrorCode Erase(size_t off, size_t sz) override
  {
    TEST_ASSERT(off + sz <= area_.size_);
    std::memset(static_cast<uint8_t*>(area_.addr_) + off, 0xFF, sz);
    erases.fetch_add(1U, std::memory_order_relaxed);
    return LibXR::ErrorCode::OK;
  }

  LibXR::ErrorCode Write(size_t off, LibXR::ConstRawData data) override
  {
    if (hold.load(std::memory_order_acquire))
    {
      held.store(true, std::memory_order_release);
      while (hold.load(std::memory_order_acquire))
      {
        std::this_thread::yield();
      }
    }
    TEST_ASSERT(off + data.size_ <= area_.size_);
    std::memcpy(static_cast<uint8_t*>(area_.addr_) + off, data.addr_, data.size_);
    writes.fetch_add(1U, std::memory_order_relaxed);
    return LibXR::ErrorCode::OK;
  }

  std::atomic<bool> hold{false}, held{false};
  std::atomic<size_t> erases{0U}, writes{0U};

 private:
  LibXR::RawData area_;
};

}  // namespace LibXRUsbTest
