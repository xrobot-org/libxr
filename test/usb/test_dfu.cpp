/**
 * @file test_dfu.cpp
 * @brief DFU 类的假后端测试 / Fake-backend tests of the DFU classes
 */

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <thread>

#include "class_lifecycle_test_common.hpp"
#include "crc.hpp"
#include "dfu_bootloader.hpp"
#include "dfu_runtime.hpp"
#include "flash.hpp"
#include "test_assert.hpp"
#include "winusb_msos20.hpp"

namespace
{
using namespace UsbClassTest;
using LibXR::ConstRawData;
using LibXR::USB::DfuBootloaderBackend;
using LibXR::USB::DfuBootloaderClassT;
using LibXR::USB::DFUCapabilities;
using LibXR::USB::DFUClass;
using LibXR::USB::DfuRuntimeClass;
using LibXR::USB::DFUState;
using LibXR::USB::DFUStatusCode;
namespace WinUsb = LibXR::USB::WinUsbMsOs20;
using Hw = FakeHw;
using Boot = DfuBootloaderClassT<256U>;

class RamFlash : public LibXR::Flash
{
 public:
  RamFlash(size_t me, size_t mw, RawData area) : Flash(me, mw, area), area_(area) {}
  ErrorCode Erase(size_t off, size_t sz) override
  {
    TEST_ASSERT(off + sz <= area_.size_);
    std::memset(static_cast<uint8_t*>(area_.addr_) + off, 0xFF, sz);
    erases.fetch_add(1U, std::memory_order_relaxed);
    return ErrorCode::OK;
  }
  ErrorCode Write(size_t off, ConstRawData data) override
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
    return ErrorCode::OK;
  }
  std::atomic<bool> hold{false}, held{false};
  std::atomic<size_t> erases{0U}, writes{0U};

 private:
  RawData area_;
};

std::atomic<unsigned> app_jumps{0U}, boot_jumps{0U};
void JumpToApp(void*) { app_jumps.fetch_add(1U, std::memory_order_relaxed); }
void JumpToBootloader(void*) { boot_jumps.fetch_add(1U, std::memory_order_relaxed); }

template <typename Condition>
bool WaitUntil(Condition cond, unsigned timeout_ms = 5000U)
{
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  while (!cond())
  {
    if (std::chrono::steady_clock::now() >= deadline)
    {
      return false;
    }
    std::this_thread::sleep_for(std::chrono::microseconds(100));
  }
  return true;
}

void SleepMs(uint32_t ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
bool WaitForJump(DfuRuntimeClass& rt, unsigned timeout_ms = 5000U)
{
  return WaitUntil(
      [&]()
      {
        rt.Process();
        return boot_jumps != 0U;
      },
      timeout_ms);
}

constexpr uint8_t DETACH = 0x00U, DNLOAD = 0x01U, UPLOAD = 0x02U, GETSTATUS = 0x03U,
                  CLRSTATUS = 0x04U, GETSTATE = 0x05U, ABORT = 0x06U, RUN_APP = 0x5AU;
constexpr uint8_t S(DFUState st) { return static_cast<uint8_t>(st); }
constexpr uint8_t C(DFUStatusCode code) { return static_cast<uint8_t>(code); }

struct Status
{
  uint8_t status;
  uint32_t poll;
  uint8_t state;
};

Status GetStatus(FakeUsb& dev, Hw& hw, uint16_t itf = 0U, bool finish = true)
{
  const Bytes g = ControlIn(dev, hw, Make(0xA1U, GETSTATUS, 0U, itf, 6U), finish);
  TEST_ASSERT(g.size() == 6U);
  return {g[0], static_cast<uint32_t>(g[1] | g[2] << 8U | g[3] << 16U), g[4]};
}

uint8_t GetState(FakeUsb& dev, Hw& hw, uint16_t itf = 0U)
{
  const Bytes g = ControlIn(dev, hw, Make(0xA1U, GETSTATE, 0U, itf, 1U));
  TEST_ASSERT(g.size() == 1U);
  return g[0];
}

bool Dnload(FakeUsb& dev, Hw& hw, uint16_t block, const Bytes& data, bool finish = true)
{
  const SetupPacket s =
      Make(0x21U, DNLOAD, block, 0U, static_cast<uint16_t>(data.size()));
  if (data.empty())
  {
    ControlNone(dev, hw, s, finish);
    return true;
  }
  return TryControlOut(dev, hw, s, data, finish);
}

Bytes Upload(FakeUsb& dev, Hw& hw, uint16_t block, uint16_t length)
{
  return ControlIn(dev, hw, Make(0xA1U, UPLOAD, block, 0U, length));
}
void ClearStatus(FakeUsb& dev, Hw& hw)
{
  ControlNone(dev, hw, Make(0x21U, CLRSTATUS, 0U, 0U, 0U));
}

Status PollUntilIdle(FakeUsb& dev, Hw& hw, Status status,
                     const std::function<void()>& process)
{
  for (size_t g = 0; status.state == S(DFUState::DFU_DNBUSY) ||
                     status.state == S(DFUState::DFU_MANIFEST);
       ++g)
  {
    TEST_ASSERT(g < 1000U);
    process();
    SleepMs(status.poll);
    status = GetStatus(dev, hw);
  }
  return status;
}

Status DownloadImage(FakeUsb& dev, Hw& hw, const Bytes& image, size_t block,
                     const std::function<void()>& process)
{
  uint16_t num = 0;
  for (size_t off = 0; off < image.size(); off += block, ++num)
  {
    const size_t n = std::min(block, image.size() - off);
    TEST_ASSERT(Dnload(dev, hw, num,
                       Bytes(image.begin() + static_cast<ptrdiff_t>(off),
                             image.begin() + static_cast<ptrdiff_t>(off + n))));
    const Status st = PollUntilIdle(dev, hw, GetStatus(dev, hw), process);
    TEST_ASSERT(st.status == 0U && st.state == S(DFUState::DFU_DNLOAD_IDLE));
  }
  TEST_ASSERT(Dnload(dev, hw, num, {}));
  return PollUntilIdle(dev, hw, GetStatus(dev, hw), process);
}

struct BootFixture
{
  explicit BootFixture(bool autorun = false)
      : boot(flash, 0, 2304, 2048, &JumpToApp, nullptr, autorun)
  {
  }
  Bytes flash_mem = Bytes(4096U, 0U);
  RamFlash flash{256U, 8U, {flash_mem.data(), flash_mem.size()}};
  Boot boot;
  Hw hw;
};

struct EnumBoot : BootFixture
{
  explicit EnumBoot(bool autorun = false) : BootFixture(autorun) { Enumerate(dev, hw); }
  FakeUsb dev{hw, {{&boot}}};
};

struct FakeBackend
{
  using SC = DFUStatusCode;
  DFUCapabilities GetDfuCapabilities() const { return {}; }
  ErrorCode DfuSetAlternate(uint8_t) { return set_alt_result; }
  void DfuAbort(uint8_t) { ++aborts; }
  void DfuClearStatus(uint8_t) {}
  SC DfuDownload(uint8_t, uint16_t, ConstRawData, uint32_t&) { return SC::OK; }
  SC DfuGetDownloadStatus(uint8_t, bool& b, uint32_t&)
  {
    b = false;
    return SC::OK;
  }
  size_t DfuUpload(uint8_t, uint16_t, RawData, SC& s, uint32_t&)
  {
    s = SC::OK;
    return 0;
  }
  SC DfuManifest(uint8_t, uint32_t&) { return SC::OK; }
  SC DfuGetManifestStatus(uint8_t, bool& b, uint32_t&)
  {
    b = false;
    return SC::OK;
  }
  void AllowPendingWork() {}
  void CommitWorkResult() {}
  void DfuCommitManifestWaitReset(uint8_t) {}
  bool RunPendingWork() { return false; }
  ErrorCode set_alt_result = ErrorCode::OK;
  size_t aborts = 0;
};

void TestEnumerationAndRuntime()
{
  {
    BootFixture f;
    FakeUsb dev(f.hw, {{&f.boot}});
    dev.Init(false);
    dev.Reset();
    const Bytes cfg = GetDescriptor(dev, f.hw, 2U, 0U, 255U);
    const Bytes fn(cfg.begin() + 18, cfg.end());
    TEST_ASSERT(GetDescriptor(dev, f.hw, 1U, 0U, 18U)[4] == 0xFEU && cfg.size() == 27U &&
                (fn == Bytes{9U, 0x21U, 0x03U, 0U, 0U, 0x00U, 0x01U, 0x10U, 0x01U}));
    RefusedAll(dev, f.hw,
               {Make(0xA1U, GETSTATUS, 0U, 0U, 6U), Make(0x81U, 6U, 0x2100U, 0U, 9U)});
    SetAddress(dev, f.hw);
    SetConfiguration(dev, f.hw, 1U);
    TEST_ASSERT(ControlIn(dev, f.hw, Make(0x81U, 6U, 0x2100U, 0U, 9U)) == fn &&
                GetState(dev, f.hw) == S(DFUState::DFU_IDLE));
    RefusedAll(dev, f.hw,
               {Make(0x81U, 6U, 0x2200U, 0U, 9U), Make(0x01U, 11U, 1U, 0U, 0U)});
  }
  {
    Hw hw;
    DfuRuntimeClass rt(&JumpToBootloader, nullptr, 20U), plain(nullptr);
    FakeUsb dev(hw, {{&rt}});
    Enumerate(dev, hw);
    TEST_ASSERT(GetDescriptor(dev, hw, 1U, 0U, 18U)[4] != 0xFEU &&
                GetStatus(dev, hw).state == S(DFUState::APP_IDLE));
    ControlNone(dev, hw, Make(0x21U, DETACH, 0U, 0U, 0U));
    TEST_ASSERT(GetStatus(dev, hw).state == S(DFUState::APP_DETACH));
    Refused(dev, hw, Make(0x21U, DETACH, 0U, 0U, 0U));
    SetConfiguration(dev, hw, 1U);
    TEST_ASSERT(GetState(dev, hw) == S(DFUState::APP_IDLE));
    RefusedAll(dev, hw,
               {Make(0xA1U, GETSTATUS, 0U, 2U, 6U), Make(0x21U, DETACH, 0U, 0U, 4U),
                Make(0x21U, 0x7FU, 0U, 0U, 0U), Make(0x21U, GETSTATUS, 0U, 0U, 6U),
                Make(0xA1U, GETSTATUS, 0U, 0U, 5U), Make(0xA1U, GETSTATE, 0U, 0U, 2U),
                Make(0x41U, DETACH, 0U, 0U, 0U), Make(0x21U, DNLOAD, 0U, 0U, 0U),
                Make(0x21U, DETACH, 0U, 0x0100U, 0U), Make(0x21U, CLRSTATUS, 0U, 0U, 1U),
                Make(0x21U, ABORT, 0U, 0U, 1U)});
    FakeUsb pdev(hw, {{&plain}});
    Enumerate(pdev, hw);
    Refused(pdev, hw, Make(0x21U, DETACH, 0U, 0U, 0U));
  }
}

void TestRuntimeJump()
{
  bool clean = false;
  for (unsigned attempt = 0; attempt < 20U && !clean; ++attempt)
  {
    boot_jumps = 0U;
    Hw hw;
    DfuRuntimeClass rt(&JumpToBootloader, nullptr, 20U);
    FakeUsb dev(hw, {{&rt}});
    Enumerate(dev, hw);
    ControlNone(dev, hw, Make(0x21U, DETACH, 0U, 0U, 0U), false);
    SleepMs(30U);
    rt.Process();
    TEST_ASSERT(boot_jumps == 0U);
    const auto begin = std::chrono::steady_clock::now();
    InDone(dev, hw.in0);
    rt.Process();
    clean = (std::chrono::steady_clock::now() - begin < std::chrono::milliseconds(10));
    if (clean)
    {
      TEST_ASSERT(boot_jumps == 0U && WaitForJump(rt) && boot_jumps == 1U);
    }
  }
  TEST_ASSERT(clean);

  boot_jumps = 0U;
  Hw hw;
  DfuRuntimeClass rt(&JumpToBootloader, nullptr, 5U);
  FakeUsb dev(hw, {{&rt}});
  Enumerate(dev, hw);
  ControlNone(dev, hw, Make(0x21U, DETACH, 0U, 0U, 0U), false);
  TEST_ASSERT(GetState(dev, hw) == S(DFUState::APP_IDLE));
  SleepMs(20U);
  rt.Process();
  ControlNone(dev, hw, Make(0x21U, DETACH, 0U, 0U, 0U));
  Reenumerate(dev, hw);
  SleepMs(20U);
  rt.Process();
  TEST_ASSERT(boot_jumps == 0U && GetState(dev, hw) == S(DFUState::APP_IDLE));
}

void TestDownloadAndPollWait()
{
  app_jumps = 0U;
  EnumBoot f;
  Hw& hw = f.hw;
  FakeUsb& dev = f.dev;
  auto expect_err = [&](const SetupPacket& p, DFUStatusCode c)
  {
    Refused(dev, hw, p);
    TEST_ASSERT(GetStatus(dev, hw).status == C(c));
    ClearStatus(dev, hw);
  };
  expect_err(Make(0xA1U, UPLOAD, 0U, 0U, 32U), DFUStatusCode::ERR_FIRMWARE);
  expect_err(Make(0x21U, DNLOAD, 0U, 0U, 0U), DFUStatusCode::ERR_STALLEDPKT);
  expect_err(Make(0x21U, DETACH, 0U, 0U, 0U), DFUStatusCode::ERR_STALLEDPKT);
  ControlNone(dev, hw, Make(0x01U, 11U, 0U, 0U, 0U));
  TEST_ASSERT(Dnload(dev, hw, 100U, Bytes(64U, 1U)) &&
              GetStatus(dev, hw).status == C(DFUStatusCode::ERR_ADDRESS));
  ClearStatus(dev, hw);

  const Bytes image = Pattern(612U, 0x11U, 13U);
  TEST_ASSERT(Dnload(dev, hw, 0U, Bytes(image.begin(), image.begin() + 256)) &&
              GetStatus(dev, hw).state == S(DFUState::DFU_DNBUSY) &&
              f.flash.writes == 0U);
  f.boot.Process();
  TEST_ASSERT(f.flash.writes == 1U &&
              GetStatus(dev, hw).state == S(DFUState::DFU_DNLOAD_IDLE));
  ControlNone(dev, hw, Make(0x21U, ABORT, 0U, 0U, 0U));

  TEST_ASSERT(DownloadImage(dev, hw, image, 256U, [&]() { f.boot.Process(); }).state ==
                  S(DFUState::DFU_MANIFEST_WAIT_RESET) &&
              f.boot.HasValidImage() && f.boot.ImageSize() == image.size() &&
              std::equal(image.begin(), image.end(), f.flash_mem.begin()) &&
              !f.boot.TryConsumeAppLaunch(0U));
  Reenumerate(dev, hw);
  Bytes back;
  for (uint16_t b = 0; b < 3U; ++b)
  {
    const Bytes got = Upload(dev, hw, b, 256U);
    back.insert(back.end(), got.begin(), got.end());
  }
  TEST_ASSERT(back == image && GetState(dev, hw) == S(DFUState::DFU_IDLE) &&
              Upload(dev, hw, 0U, 64U).size() == 64U);
  expect_err(Make(0xA1U, UPLOAD, 5U, 0U, 64U), DFUStatusCode::ERR_ADDRESS);
  ControlNone(dev, hw, Make(0x41U, RUN_APP, 0U, 0U, 0U));
  TEST_ASSERT(f.boot.TryConsumeAppLaunch(0U) && app_jumps == 1U);
  Refused(dev, hw, Make(0x21U, DNLOAD, 0U, 0U, 257U));
  ClearStatus(dev, hw);
  RefusedAll(dev, hw,
             {Make(0xA1U, GETSTATUS, 0U, 9U, 6U), Make(0x21U, CLRSTATUS, 0U, 0U, 0U),
              Make(0x21U, CLRSTATUS, 0U, 0U, 1U), Make(0x21U, ABORT, 0U, 0U, 1U)});
  ClearStatus(dev, hw);
  TEST_ASSERT(DfuBootloaderBackend(f.flash, 0, 2304, 2048, &JumpToApp).HasValidImage());
  f.flash_mem[100] ^= 0xFFU;
  TEST_ASSERT(!DfuBootloaderBackend(f.flash, 0, 2304, 2048, &JumpToApp).HasValidImage());
  // seal 越界保护 + DNBUSY/MANIFEST GETSTATUS 不 STALL / OOB seal & poll wait
  Bytes mem(4096U, 0U);
  RamFlash oob_flash(256U, 8U, {mem.data(), mem.size()});
  Boot oob_boot(oob_flash, 0U, 2060U, 2048U, &JumpToApp);
  Hw oob_hw;
  FakeUsb oob_dev(oob_hw, {{&oob_boot}});
  Enumerate(oob_dev, oob_hw);
  TEST_ASSERT(DownloadImage(oob_dev, oob_hw, Pattern(64U, 0x11U, 13U), 256U,
                            [&]() { oob_boot.Process(); })
                      .state == S(DFUState::DFU_ERROR) &&
              !oob_boot.HasValidImage());
  EnumBoot bf;
  TEST_ASSERT(Dnload(bf.dev, bf.hw, 0U, Bytes(256U, 0xA5U)) &&
              GetStatus(bf.dev, bf.hw).state == S(DFUState::DFU_DNBUSY) &&
              GetStatus(bf.dev, bf.hw).state == S(DFUState::DFU_DNBUSY));
  RefusedAll(bf.dev, bf.hw,
             {Make(0x01U, 11U, 0U, 0U, 0U), Make(0x41U, RUN_APP, 0U, 0U, 1U),
              Make(0x41U, RUN_APP, 0U, 0U, 0U)});
  Refused(bf.dev, bf.hw, Make(0x21U, DNLOAD, 0U, 0U, 16U));
  TEST_ASSERT(GetStatus(bf.dev, bf.hw).status == C(DFUStatusCode::ERR_STALLEDPKT));
}

void TestStatusStage()
{
  {
    EnumBoot f;
    TEST_ASSERT(Dnload(f.dev, f.hw, 0U, Bytes(256U, 0x3CU)));
    const Status st = GetStatus(f.dev, f.hw, 0U, false);
    f.boot.Process();
    TEST_ASSERT(f.flash.writes == 0U);
    SleepMs(st.poll);
    TEST_ASSERT(GetStatus(f.dev, f.hw).state == S(DFUState::DFU_DNBUSY));
    f.boot.Process();
    TEST_ASSERT(f.flash.writes == 1U);
  }
  {
    EnumBoot f;
    TEST_ASSERT(Dnload(f.dev, f.hw, 0U, Bytes(256U, 0x3CU)) &&
                GetStatus(f.dev, f.hw, 0U, false).state == S(DFUState::DFU_DNBUSY));
    Reenumerate(f.dev, f.hw);
    TEST_ASSERT(!f.boot.HasPendingWork());
    f.boot.Process();
    TEST_ASSERT(f.flash.writes == 0U && GetState(f.dev, f.hw) == S(DFUState::DFU_IDLE));
  }
  {
    app_jumps = 0U;
    EnumBoot f(true);
    TEST_ASSERT(
        Dnload(f.dev, f.hw, 0U, Pattern(100U, 0x42U, 13U)) &&
        PollUntilIdle(f.dev, f.hw, GetStatus(f.dev, f.hw), [&]() { f.boot.Process(); })
                .state == S(DFUState::DFU_DNLOAD_IDLE) &&
        Dnload(f.dev, f.hw, 1U, {}));
    const Status st = GetStatus(f.dev, f.hw);
    f.boot.Process();
    SleepMs(st.poll);
    const uint8_t wait_reset = S(DFUState::DFU_MANIFEST_WAIT_RESET);
    TEST_ASSERT(GetStatus(f.dev, f.hw, 0U, false).state == wait_reset &&
                GetState(f.dev, f.hw) == wait_reset && !f.boot.TryConsumeAppLaunch(0U) &&
                GetStatus(f.dev, f.hw, 0U, false).state == wait_reset &&
                !f.boot.TryConsumeAppLaunch(0U));
    StatusOut(f.dev, f.hw);
    Reenumerate(f.dev, f.hw);
    TEST_ASSERT(f.boot.TryConsumeAppLaunch(0U) && app_jumps == 1U);
    ControlNone(f.dev, f.hw, Make(0x41U, RUN_APP, 0U, 0U, 0U));
    ControlNone(f.dev, f.hw, Make(0x21U, ABORT, 0U, 0U, 0U));
    TEST_ASSERT(f.boot.TryConsumeAppLaunch(0U) && app_jumps == 2U);
    ControlNone(f.dev, f.hw, Make(0x41U, RUN_APP, 0U, 0U, 0U));
    TEST_ASSERT(Dnload(f.dev, f.hw, 0U, Bytes(16U, 0x01U)) &&
                !f.boot.TryConsumeAppLaunch(0U));
  }
  {
    EnumBoot f;
    TEST_ASSERT(
        !TryControlOut(f.dev, f.hw, Make(0x21U, DNLOAD, 0U, 0U, 128U), Bytes(70U, 1U)) &&
        GetStatus(f.dev, f.hw).status == C(DFUStatusCode::ERR_STALLEDPKT) &&
        !f.boot.HasPendingWork());
    ClearStatus(f.dev, f.hw);
    TEST_ASSERT(Dnload(f.dev, f.hw, 0U, Bytes(64U, 9U), false) &&
                GetState(f.dev, f.hw) == S(DFUState::DFU_IDLE) &&
                !f.boot.HasPendingWork());
  }
}

void TestBindUnbindWinUsbThreads()
{
  {
    boot_jumps = 0U;
    BootFixture f;
    DfuRuntimeClass rt(&JumpToBootloader, nullptr, 5U);
    FakeBackend backend;
    backend.set_alt_result = ErrorCode::FAILED;
    DFUClass<FakeBackend, 64U> failing(backend);
    FakeUsb dev(f.hw, {{&rt, &f.boot}, {&rt, &failing}});
    Enumerate(dev, f.hw);
    ControlNone(dev, f.hw, Make(0x21U, DETACH, 0U, 0U, 0U));
    Refused(dev, f.hw, Make(0x00U, 9U, 2U, 0U, 0U));
    TEST_ASSERT(backend.aborts == 1U && GetConfiguration(dev, f.hw) == 0U);
    SleepMs(20U);
    rt.Process();
    TEST_ASSERT(boot_jumps == 0U);
    SetConfiguration(dev, f.hw, 1U);
    TEST_ASSERT(GetState(dev, f.hw, 1U) == S(DFUState::DFU_IDLE));
  }
  for (bool manifest : {false, true})
  {
    EnumBoot f;
    TEST_ASSERT(Dnload(f.dev, f.hw, 0U, Bytes(manifest ? 100U : 256U, 6U)));
    if (manifest)
    {
      TEST_ASSERT(
          PollUntilIdle(f.dev, f.hw, GetStatus(f.dev, f.hw), [&]() { f.boot.Process(); })
                  .state == S(DFUState::DFU_DNLOAD_IDLE) &&
          Dnload(f.dev, f.hw, 1U, {}));
    }
    TEST_ASSERT(GetStatus(f.dev, f.hw).state ==
                S(manifest ? DFUState::DFU_MANIFEST : DFUState::DFU_DNBUSY));
    if (manifest)
    {
      TEST_ASSERT(GetStatus(f.dev, f.hw).state == S(DFUState::DFU_MANIFEST));
    }
    f.flash.hold = true;
    std::thread app([&]() { f.boot.Process(); });
    TEST_ASSERT(WaitUntil([&]() { return f.flash.held.load(); }));
    f.dev.Deinit(false);
    f.flash.hold = false;
    app.join();
    TEST_ASSERT(!f.boot.HasPendingWork() && !f.boot.HasValidImage());
  }
  {
    using WinUsb::GUID_MULTI_SZ_UTF16_BYTES;
    BootFixture f;
    DfuRuntimeClass rt(&JumpToBootloader, nullptr, 50U, "rt", "https://example.com/dfu");
    FakeUsb dev(f.hw, {{&f.boot, &rt}}, USBSpec::USB_2_1);
    dev.Init(false);
    dev.Reset();
    const Bytes bos = GetDescriptor(dev, f.hw, 15U, 0U, 255U);
    uint8_t vendor = 0U;
    for (size_t off = 5U; off < bos.size(); off += bos[off])
    {
      if (bos[off + 2] == 0x05U && bos[off] == 28U && bos[off + 4] == 0xDFU)
      {
        vendor = bos[off + 26];
      }
    }
    TEST_ASSERT(
        vendor != 0U && bos[4] == 3U &&
        ControlIn(dev, f.hw, Make(0xC0U, vendor, 0U, 7U, 0x400U)).size() ==
            74U + 2U * sizeof(WinUsb::DeviceInterfaceGuidsRegProperty<
                              GUID_MULTI_SZ_UTF16_BYTES>) &&
        sizeof(WinUsb::DeviceScopedWinUsbMsOs20DescSet<GUID_MULTI_SZ_UTF16_BYTES>) > 0U);
  }
  {
    app_jumps = 0U;
    EnumBoot f(true);
    std::atomic<bool> stop{false};
    std::thread app(
        [&]()
        {
          while (!stop.load(std::memory_order_acquire))
          {
            f.boot.Process();
            (void)f.boot.TryConsumeAppLaunch(0U);
            std::this_thread::yield();
          }
        });
    for (unsigned r = 0; r < 2U; ++r)
    {
      TEST_ASSERT(DownloadImage(f.dev, f.hw,
                                Pattern(400U, static_cast<uint8_t>(0x30U + r), 13U), 256U,
                                [] {})
                          .state == S(DFUState::DFU_MANIFEST_WAIT_RESET) &&
                  WaitUntil([&]() { return app_jumps.load() == r + 1U; }));
      Reenumerate(f.dev, f.hw);
    }
    stop = true;
    app.join();
    TEST_ASSERT(app_jumps == 2U);
  }
}

}  // namespace

void test_usb_dfu()
{
  TestEnumerationAndRuntime();
  TestRuntimeJump();
  TestDownloadAndPollWait();
  TestStatusStage();
  TestBindUnbindWinUsbThreads();
}
