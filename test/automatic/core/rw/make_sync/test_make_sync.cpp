// test_make_sync.cpp
// AsyncRequest, MakeSync, UART/SPI/I2C facades and WritePort::Stream tests.

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <string_view>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

#include "async_request.hpp"
#include "bus.hpp"
#include "gpio.hpp"
#include "i2c.hpp"
#include "libxr_assert.hpp"
#include "libxr_def.hpp"
#include "libxr_pipe.hpp"
#include "make_sync.hpp"
#include "read_port.hpp"
#include "spi.hpp"
#include "test_assert.hpp"
#include "uart.hpp"
#include "write_port.hpp"

#if defined(__has_feature)
#define LIBXR_TEST_ASAN __has_feature(address_sanitizer)
#define LIBXR_TEST_TSAN __has_feature(thread_sanitizer)
#else
#if defined(__SANITIZE_ADDRESS__)
#define LIBXR_TEST_ASAN 1
#else
#define LIBXR_TEST_ASAN 0
#endif
#if defined(__SANITIZE_THREAD__)
#define LIBXR_TEST_TSAN 1
#else
#define LIBXR_TEST_TSAN 0
#endif
#endif

#define LIBXR_TEST_HAS_MALLINFO2 0
#if defined(__GLIBC__) && defined(__GLIBC_PREREQ) && !LIBXR_TEST_ASAN && !LIBXR_TEST_TSAN
#if __GLIBC_PREREQ(2, 33)
#include <malloc.h>
#undef LIBXR_TEST_HAS_MALLINFO2
#define LIBXR_TEST_HAS_MALLINFO2 1
#endif
#endif

namespace
{
using namespace LibXR;
using namespace std::chrono_literals;

// Compile-time contract checks for the unified AsyncRequest / MakeSync API.
template <class Op, class T>
concept CanMakeSyncWith = requires(Op& op, T t) { MakeSync(op, t); };

static_assert(
    CanMakeSyncWith<decltype(std::declval<UART&>().Read), std::chrono::milliseconds>);
static_assert(
    CanMakeSyncWith<decltype(std::declval<UART&>().Write), std::chrono::milliseconds>);
static_assert(CanMakeSyncWith<decltype(std::declval<SPIDevice&>().Lock),
                              std::chrono::milliseconds>);
static_assert(CanMakeSyncWith<ReadPort, std::chrono::milliseconds>);
static_assert(CanMakeSyncWith<WritePort, std::chrono::milliseconds>);

static_assert(!CanMakeSyncWith<decltype(std::declval<UART&>().Read), int>,
              "MakeSync(uart.Read, 20) bare int MUST NOT compile");
static_assert(!CanMakeSyncWith<decltype(std::declval<UART&>().Write), int>,
              "MakeSync(uart.Write, 50) bare int MUST NOT compile");
static_assert(!CanMakeSyncWith<decltype(std::declval<SPIDevice&>().Lock), int>,
              "MakeSync(spi.Lock, 10) bare int MUST NOT compile");
static_assert(!CanMakeSyncWith<ReadPort, int>,
              "MakeSync(read_port, 20) bare int MUST NOT compile");
static_assert(!CanMakeSyncWith<WritePort, int>,
              "MakeSync(write_port, 50) bare int MUST NOT compile");

static_assert(std::is_trivially_copyable_v<AsyncRequest>);
static_assert(std::is_trivially_destructible_v<AsyncRequest>);
static_assert(sizeof(AsyncRequest) == 2U * sizeof(void*));
static_assert(sizeof(UART) == 3U * sizeof(void*));
static_assert(sizeof(Detail::SyncCore) == sizeof(Detail::SyncCoreBase) + sizeof(void*) ||
              alignof(Semaphore) < alignof(void*));
static_assert(sizeof(Detail::SyncLockCore) ==
                  sizeof(Detail::SyncCoreBase) + 2U * sizeof(void*) ||
              alignof(Semaphore) < alignof(void*));
#if UINTPTR_MAX == UINT32_MAX
static_assert(sizeof(Detail::SyncCore) == 16U || sizeof(Semaphore) != 4U);
static_assert(sizeof(Detail::SyncOrderedCore) == 16U || sizeof(Semaphore) != 4U);
static_assert(sizeof(Detail::SyncLockCore) == 20U || sizeof(Semaphore) != 4U);
#endif

template <class Wrapper, class... Args>
concept CanCallSync = requires(Wrapper& w, Args... args) { w(args...); };

template <class Wrapper, class... Args>
concept CanCallSyncWithTimeout = requires(Wrapper& w, Args... args) {
  w.WithTimeout(std::chrono::milliseconds{5}, args...);
};

template <class T>
concept HasPublicPortMember = requires(T& t) { t.port_; };

template <class T>
concept HasPublicNodeMember = requires(T& t) { t.node_; };

template <class T>
concept HasPublicRegisterExternalCancel =
    requires { T::RegisterExternalCancel(nullptr); };

using UartReadSync = decltype(MakeSync(std::declval<UART&>().Read));
using UartWriteSync = decltype(MakeSync(std::declval<UART&>().Write));
using SpiLockSync = decltype(MakeSync(std::declval<SPIDevice&>().Lock));
using SpiRwSync = decltype(MakeSync(std::declval<SPIDevice&>().ReadAndWrite));
using SpiTransferSync = decltype(MakeSync(std::declval<SPIDevice&>().Transfer));
using I2cMemReadSync = decltype(MakeSync(std::declval<I2CDevice&>().MemRead));

// Positive task-only MakeSync checks (including non-arithmetic optionals and
// SpiTransferOp mandatory bool).
static_assert(CanCallSync<UartReadSync, RawData>);
static_assert(CanCallSyncWithTimeout<UartReadSync, RawData>);
static_assert(CanCallSync<UartWriteSync, ConstRawData>);
static_assert(CanCallSyncWithTimeout<UartWriteSync, ConstRawData>);
static_assert(CanCallSync<SpiLockSync>);
static_assert(CanCallSyncWithTimeout<SpiLockSync>);
static_assert(CanCallSync<SpiRwSync, RawData, ConstRawData>);
static_assert(CanCallSync<SpiRwSync, RawData, ConstRawData, BusLock*>);
static_assert(CanCallSync<SpiRwSync, RawData, ConstRawData, std::nullptr_t>);
static_assert(CanCallSyncWithTimeout<SpiRwSync, RawData, ConstRawData, BusLock*>);
static_assert(CanCallSync<SpiTransferSync, bool, size_t>);
static_assert(CanCallSync<SpiTransferSync, bool, size_t, BusLock*>);
static_assert(CanCallSyncWithTimeout<SpiTransferSync, bool, size_t, BusLock*>);
static_assert(CanCallSync<I2cMemReadSync, uint16_t, RawData>);
static_assert(CanCallSync<I2cMemReadSync, uint16_t, RawData, I2C::MemAddrLength>);
static_assert(
    CanCallSync<I2cMemReadSync, uint16_t, RawData, I2C::MemAddrLength, BusLock*>);
static_assert(CanCallSyncWithTimeout<I2cMemReadSync, uint16_t, RawData,
                                     I2C::MemAddrLength, BusLock*>);

// Negative checks: MakeSync rejects in_isr (bool and int) on operator() and WithTimeout.
static_assert(!CanCallSync<UartReadSync, RawData, bool>);
static_assert(!CanCallSync<UartReadSync, RawData, int>);
static_assert(!CanCallSyncWithTimeout<UartReadSync, RawData, bool>);
static_assert(!CanCallSyncWithTimeout<UartReadSync, RawData, int>);
static_assert(!CanCallSync<UartWriteSync, ConstRawData, bool>);
static_assert(!CanCallSync<UartWriteSync, ConstRawData, int>);
static_assert(!CanCallSyncWithTimeout<UartWriteSync, ConstRawData, bool>);
static_assert(!CanCallSyncWithTimeout<UartWriteSync, ConstRawData, int>);
static_assert(!CanCallSync<SpiLockSync, bool>);
static_assert(!CanCallSync<SpiLockSync, int>);
static_assert(!CanCallSyncWithTimeout<SpiLockSync, bool>);
static_assert(!CanCallSyncWithTimeout<SpiLockSync, int>);
static_assert(!CanCallSync<SpiRwSync, RawData, ConstRawData, BusLock*, bool>);
static_assert(!CanCallSync<SpiRwSync, RawData, ConstRawData, BusLock*, int>);
static_assert(!CanCallSyncWithTimeout<SpiRwSync, RawData, ConstRawData, BusLock*, bool>);
static_assert(!CanCallSyncWithTimeout<SpiRwSync, RawData, ConstRawData, BusLock*, int>);
static_assert(
    !CanCallSync<I2cMemReadSync, uint16_t, RawData, I2C::MemAddrLength, BusLock*, bool>);
static_assert(
    !CanCallSync<I2cMemReadSync, uint16_t, RawData, I2C::MemAddrLength, BusLock*, int>);
static_assert(!CanCallSyncWithTimeout<I2cMemReadSync, uint16_t, RawData,
                                      I2C::MemAddrLength, BusLock*, bool>);
static_assert(!CanCallSyncWithTimeout<I2cMemReadSync, uint16_t, RawData,
                                      I2C::MemAddrLength, BusLock*, int>);

// Negative checks: pointers must not implicitly convert to bool in_isr, and extra or
// swapped optional args must be rejected by the per-op SyncOpts allowlist.
static_assert(!CanCallSync<UartReadSync, RawData, BusLock*>);
static_assert(!CanCallSync<UartReadSync, RawData, void*>);
static_assert(!CanCallSyncWithTimeout<UartReadSync, RawData, BusLock*>);
static_assert(!CanCallSync<UartWriteSync, ConstRawData, BusLock*>);
static_assert(!CanCallSync<UartWriteSync, ConstRawData, void*>);
static_assert(!CanCallSyncWithTimeout<UartWriteSync, ConstRawData, BusLock*>);
static_assert(!CanCallSync<SpiLockSync, BusLock*>);
static_assert(!CanCallSync<SpiLockSync, void*>);
static_assert(!CanCallSyncWithTimeout<SpiLockSync, BusLock*>);
static_assert(!CanCallSync<SpiRwSync, RawData, ConstRawData, void*>);
static_assert(!CanCallSync<SpiRwSync, RawData, ConstRawData, BusLock*, BusLock*>);
static_assert(!CanCallSync<SpiRwSync, RawData, ConstRawData, BusLock*, void*>);
static_assert(!CanCallSync<I2cMemReadSync, uint16_t, RawData, BusLock*>);
static_assert(!CanCallSync<I2cMemReadSync, uint16_t, RawData, I2C::MemAddrLength, void*>);
static_assert(!CanCallSync<I2cMemReadSync, uint16_t, RawData, I2C::MemAddrLength,
                           BusLock*, BusLock*>);

// Fixed ops must not be assignable and their port_/node_ members must remain private.
static_assert(!std::is_copy_assignable_v<decltype(std::declval<UART&>().Read)>);
static_assert(!std::is_copy_assignable_v<decltype(std::declval<UART&>().Write)>);
static_assert(!std::is_copy_assignable_v<decltype(std::declval<SPIDevice&>().Lock)>);
static_assert(!std::is_copy_assignable_v<decltype(std::declval<SPIDevice&>().Read)>);
static_assert(!std::is_copy_assignable_v<decltype(std::declval<SPIDevice&>().Write)>);
static_assert(
    !std::is_copy_assignable_v<decltype(std::declval<SPIDevice&>().ReadAndWrite)>);
static_assert(!std::is_copy_assignable_v<decltype(std::declval<SPIDevice&>().Transfer)>);
static_assert(!std::is_copy_assignable_v<decltype(std::declval<I2CDevice&>().Read)>);
static_assert(!std::is_copy_assignable_v<decltype(std::declval<I2CDevice&>().Write)>);
static_assert(!std::is_copy_assignable_v<decltype(std::declval<I2CDevice&>().WriteRead)>);
static_assert(!std::is_copy_assignable_v<decltype(std::declval<I2CDevice&>().MemRead)>);
static_assert(!std::is_copy_assignable_v<decltype(std::declval<I2CDevice&>().MemWrite)>);

static_assert(!HasPublicPortMember<decltype(std::declval<UART&>().Read)>);
static_assert(!HasPublicPortMember<decltype(std::declval<UART&>().Write)>);
static_assert(!HasPublicNodeMember<decltype(std::declval<SPIDevice&>().Lock)>);
static_assert(!HasPublicNodeMember<decltype(std::declval<SPIDevice&>().Read)>);
static_assert(!HasPublicNodeMember<decltype(std::declval<SPIDevice&>().Write)>);
static_assert(!HasPublicNodeMember<decltype(std::declval<SPIDevice&>().ReadAndWrite)>);
static_assert(!HasPublicNodeMember<decltype(std::declval<SPIDevice&>().Transfer)>);
static_assert(!HasPublicNodeMember<decltype(std::declval<I2CDevice&>().Read)>);
static_assert(!HasPublicNodeMember<decltype(std::declval<I2CDevice&>().Write)>);
static_assert(!HasPublicNodeMember<decltype(std::declval<I2CDevice&>().WriteRead)>);
static_assert(!HasPublicNodeMember<decltype(std::declval<I2CDevice&>().MemRead)>);
static_assert(!HasPublicNodeMember<decltype(std::declval<I2CDevice&>().MemWrite)>);

// AsyncRequest::RegisterExternalCancel must not be publicly accessible.
static_assert(!HasPublicRegisterExternalCancel<AsyncRequest>);

static_assert(std::is_same_v<decltype(MakeSync(std::declval<UART&>().Read)),
                             decltype(MakeSync(std::declval<ReadPort&>()))>);
static_assert(std::is_same_v<decltype(MakeSync(std::declval<UART&>().Write)),
                             decltype(MakeSync(std::declval<WritePort&>()))>);

#if LIBXR_TEST_ASAN
__attribute__((noinline, no_sanitize("address")))
#else
__attribute__((noinline))
#endif
uintptr_t ReadStackAddr() noexcept
{
  volatile uint8_t marker = 0U;
  volatile uintptr_t addr = reinterpret_cast<uintptr_t>(&marker);
  return addr;
}

uintptr_t AbsDiff(uintptr_t a, uintptr_t b) noexcept
{
  return a >= b ? (a - b) : (b - a);
}

// Snapshots net glibc heap usage around single-threaded hot paths when sanitizers are
// off. Transient alloc/free interception is owned by test_usb_dev_core.cpp in libxr_test
// (global operator new/delete cannot be redefined in two TUs).
size_t CurrentHeapBytes() noexcept
{
#if LIBXR_TEST_HAS_MALLINFO2
  return mallinfo2().uordblks;
#else
  return 0U;
#endif
}

struct MockUART final : public UART
{
  ReadPort rx;
  WritePort tx;
  std::mutex tx_mu;
  std::vector<uint8_t> tx_log;
  std::atomic<uint32_t> hold_tx{0U};
  std::atomic<int32_t> fail_tx_ec{static_cast<int32_t>(ErrorCode::OK)};
  std::atomic<uint32_t> tx_front_idx{0U};
  ErrorCode scripted_fail[8]{ErrorCode::OK, ErrorCode::OK, ErrorCode::OK, ErrorCode::OK,
                             ErrorCode::OK, ErrorCode::OK, ErrorCode::OK, ErrorCode::OK};
  bool use_scripted = false;

  MockUART(size_t rx_cap, size_t tx_q, size_t tx_cap)
      : UART(&rx, &tx), rx(rx_cap), tx(tx_q, tx_cap)
  {
    tx = &OnWriteKick;
  }

  ErrorCode SetConfig(Configuration, bool = false) override { return ErrorCode::OK; }

  void PushRx(const uint8_t* data, size_t n, bool in_isr = false)
  {
    auto q = rx.GetReadQueue(in_isr);
    TEST_ASSERT(q.PushBatch(data, n) == ErrorCode::OK);
    q.Publish();
  }

  size_t DrainTxOnce(size_t max_bytes, bool in_isr = false)
  {
    std::lock_guard<std::mutex> lock(tx_mu);
    if (hold_tx.load(std::memory_order_acquire) != 0U)
    {
      return 0U;
    }
    auto q = tx.GetWriteQueue(in_isr);
    if (q.Empty())
    {
      return 0U;
    }
    ErrorCode fail_ec =
        static_cast<ErrorCode>(fail_tx_ec.load(std::memory_order_acquire));
    if (use_scripted)
    {
      const uint32_t idx = tx_front_idx.load(std::memory_order_relaxed);
      if (idx < 8U)
      {
        fail_ec = scripted_fail[idx];
      }
    }
    if (fail_ec != ErrorCode::OK)
    {
      const size_t n = q.AvailableSize();
      q.FailFront(fail_ec);
      tx_front_idx.fetch_add(1U, std::memory_order_relaxed);
      return n;
    }
    const size_t before = q.AvailableSize();
    const size_t moved = q.PopWithWriter(
        max_bytes,
        [&](const uint8_t* p1, size_t s1, const uint8_t* p2, size_t s2) -> size_t
        {
          tx_log.insert(tx_log.end(), p1, p1 + s1);
          if (s2 > 0U)
          {
            tx_log.insert(tx_log.end(), p2, p2 + s2);
          }
          return s1 + s2;
        });
    if (moved == before)
    {
      tx_front_idx.fetch_add(1U, std::memory_order_relaxed);
    }
    return moved;
  }

  static void OnWriteKick(WritePort&, bool) {}
};

struct NullUART final : public UART
{
  NullUART() : UART(static_cast<ReadPort*>(nullptr), static_cast<WritePort*>(nullptr)) {}
  ErrorCode SetConfig(Configuration, bool = false) override { return ErrorCode::OK; }
};

struct MockGPIO final : public GPIO
{
  bool level = true;
  bool Read() override { return level; }
  void Write(bool value) override { level = value; }
  ErrorCode EnableInterrupt() override { return ErrorCode::OK; }
  ErrorCode DisableInterrupt() override { return ErrorCode::OK; }
  ErrorCode SetConfig(Configuration) override { return ErrorCode::OK; }
};

struct MockSPI final : public SPI
{
  std::atomic<uint32_t> inline_mode{0U};
  std::atomic<uint32_t> hold_active{0U};
  std::atomic<uint32_t> transfers{0U};
  std::atomic<uint32_t> spl_starts{0U};
  std::mutex mu;
  bool pending_active = false;
  Callback pending_cb{};
  RawData pending_rx{};
  ConstRawData pending_tx{};
  uint8_t xor_key = 0x5AU;

  MockSPI(RawData rx, RawData tx) : SPI(rx, tx) {}

  ErrorCode ReadAndWrite(RawData rx, ConstRawData tx, Callback cb, bool in_isr) override
  {
    transfers.fetch_add(1U, std::memory_order_release);
    if (tx.size_ >= 1U && static_cast<const uint8_t*>(tx.addr_)[0] == 0xBBU)
    {
      spl_starts.fetch_add(1U, std::memory_order_release);
    }
    if (inline_mode.load(std::memory_order_acquire) != 0U)
    {
      for (size_t i = 0U; i < rx.size_; ++i)
      {
        const uint8_t b = (i < tx.size_) ? static_cast<const uint8_t*>(tx.addr_)[i] : 0U;
        static_cast<uint8_t*>(rx.addr_)[i] = static_cast<uint8_t>(b ^ xor_key);
      }
      cb.Run(in_isr, ErrorCode::OK);
      return ErrorCode::OK;
    }
    std::lock_guard<std::mutex> lk(mu);
    if (pending_active)
    {
      return ErrorCode::BUSY;
    }
    pending_active = true;
    pending_cb = cb;
    pending_rx = rx;
    pending_tx = tx;
    return ErrorCode::OK;
  }

  ErrorCode Transfer(bool, size_t, Callback cb, bool in_isr) override
  {
    transfers.fetch_add(1U, std::memory_order_release);
    cb.Run(in_isr, ErrorCode::OK);
    return ErrorCode::OK;
  }

  void CompletePending(bool in_isr = true)
  {
    Callback cb{};
    RawData rx{};
    ConstRawData tx{};
    {
      std::lock_guard<std::mutex> lk(mu);
      if (!pending_active || hold_active.load(std::memory_order_acquire) != 0U)
      {
        return;
      }
      pending_active = false;
      cb = pending_cb;
      rx = pending_rx;
      tx = pending_tx;
    }
    for (size_t i = 0U; i < rx.size_; ++i)
    {
      const uint8_t b = (i < tx.size_) ? static_cast<const uint8_t*>(tx.addr_)[i] : 0U;
      static_cast<uint8_t*>(rx.addr_)[i] = static_cast<uint8_t>(b ^ xor_key);
    }
    cb.Run(in_isr, ErrorCode::OK);
  }

  bool HasPending()
  {
    std::lock_guard<std::mutex> lk(mu);
    return pending_active;
  }

  ErrorCode SetConfig(Configuration) override { return ErrorCode::OK; }
  uint32_t GetMaxBusSpeed() const override { return 42000000U; }
  Prescaler GetMaxPrescaler() const override { return Prescaler::DIV_256; }
};

struct MockI2C final : public I2C
{
  uint8_t regs8[256]{};
  uint8_t regs16[65536]{};
  uint8_t raw_buf[16]{};

  ErrorCode Read(uint16_t, RawData data, Callback cb, bool in_isr) override
  {
    for (size_t i = 0U; i < data.size_; ++i)
    {
      static_cast<uint8_t*>(data.addr_)[i] = raw_buf[i % sizeof(raw_buf)];
    }
    cb.Run(in_isr, ErrorCode::OK);
    return ErrorCode::OK;
  }

  ErrorCode Write(uint16_t, ConstRawData prefix, ConstRawData data, Callback cb,
                  bool in_isr) override
  {
    if (prefix.size_ == 0U)
    {
      for (size_t i = 0U; i < data.size_ && i < sizeof(raw_buf); ++i)
      {
        raw_buf[i] = static_cast<const uint8_t*>(data.addr_)[i];
      }
    }
    else if (prefix.size_ == 1U)
    {
      const uint8_t addr = static_cast<const uint8_t*>(prefix.addr_)[0];
      for (size_t i = 0U; i < data.size_; ++i)
      {
        regs8[(addr + i) & 0xFFU] = static_cast<const uint8_t*>(data.addr_)[i];
      }
    }
    else if (prefix.size_ == 2U)
    {
      const uint8_t* p = static_cast<const uint8_t*>(prefix.addr_);
      const uint16_t addr = static_cast<uint16_t>((uint16_t(p[0]) << 8U) | p[1]);
      for (size_t i = 0U; i < data.size_; ++i)
      {
        regs16[(addr + i) & 0xFFFFU] = static_cast<const uint8_t*>(data.addr_)[i];
      }
    }
    cb.Run(in_isr, ErrorCode::OK);
    return ErrorCode::OK;
  }

  ErrorCode WriteRead(uint16_t, ConstRawData w, RawData r, Callback cb,
                      bool in_isr) override
  {
    if (w.size_ == 1U)
    {
      const uint8_t addr = static_cast<const uint8_t*>(w.addr_)[0];
      for (size_t i = 0U; i < r.size_; ++i)
      {
        static_cast<uint8_t*>(r.addr_)[i] = regs8[(addr + i) & 0xFFU];
      }
    }
    else if (w.size_ == 2U)
    {
      const uint8_t* p = static_cast<const uint8_t*>(w.addr_);
      const uint16_t addr = static_cast<uint16_t>((uint16_t(p[0]) << 8U) | p[1]);
      for (size_t i = 0U; i < r.size_; ++i)
      {
        static_cast<uint8_t*>(r.addr_)[i] = regs16[(addr + i) & 0xFFFFU];
      }
    }
    cb.Run(in_isr, ErrorCode::OK);
    return ErrorCode::OK;
  }

  ErrorCode SetConfig(Configuration) override { return ErrorCode::OK; }
};

struct Dr16Data
{
  uint16_t ch_r_x, ch_r_y, ch_l_x, ch_l_y;
  uint8_t sw_l, sw_r;
};

bool ParseDr16(const uint8_t* raw, Dr16Data& out) noexcept
{
  out.ch_r_x = static_cast<uint16_t>((raw[0] | (raw[1] << 8)) & 0x07FFU);
  out.ch_r_y = static_cast<uint16_t>(((raw[1] >> 3) | (raw[2] << 5)) & 0x07FFU);
  out.ch_l_x =
      static_cast<uint16_t>(((raw[2] >> 6) | (raw[3] << 2) | (raw[4] << 10)) & 0x07FFU);
  out.ch_l_y = static_cast<uint16_t>(((raw[4] >> 1) | (raw[5] << 7)) & 0x07FFU);
  out.sw_r = static_cast<uint8_t>((raw[5] >> 4) & 0x03U);
  out.sw_l = static_cast<uint8_t>((raw[5] >> 6) & 0x03U);
  return !(out.ch_l_x < 364U || out.ch_l_x > 1684U || out.ch_l_y < 364U ||
           out.ch_l_y > 1684U || out.ch_r_x < 364U || out.ch_r_x > 1684U ||
           out.ch_r_y < 364U || out.ch_r_y > 1684U || out.sw_l == 0U || out.sw_r == 0U);
}

void EncodeDr16(uint8_t* raw, uint16_t rx, uint16_t ry, uint16_t lx, uint16_t ly,
                uint8_t swl, uint8_t swr) noexcept
{
  std::memset(raw, 0, 18U);
  raw[0] = static_cast<uint8_t>(rx & 0xFFU);
  raw[1] = static_cast<uint8_t>(((rx >> 8) & 0x07U) | ((ry << 3) & 0xF8U));
  raw[2] = static_cast<uint8_t>(((ry >> 5) & 0x3FU) | ((lx << 6) & 0xC0U));
  raw[3] = static_cast<uint8_t>((lx >> 2) & 0xFFU);
  raw[4] = static_cast<uint8_t>(((lx >> 10) & 0x01U) | ((ly << 1) & 0xFEU));
  raw[5] = static_cast<uint8_t>(((ly >> 7) & 0x0FU) | ((swr & 0x03U) << 4) |
                                ((swl & 0x03U) << 6));
}

// Scenario 1: UART facade port queries + null UART + 64 KiB bidirectional CDCToUart
//             + 10,000-deep Callback::CreateGuarded stack flattening.
void TestUartFacadeAndChainGuard()
{
  static constexpr size_t BUF_SZ = 64U;
  static constexpr size_t TOTAL = 65536U;
  static constexpr uint32_t CHAIN_DEPTH = 10000U;

  static NullUART null_uart;
  static auto null_read = MakeSync(null_uart.Read);
  static auto null_write = MakeSync(null_uart.Write);
  uint8_t null_byte = 0U;
  TEST_ASSERT(null_uart.Read.Port() == nullptr);
  TEST_ASSERT(null_uart.Write.Port() == nullptr);
  TEST_ASSERT(null_uart.Read({&null_byte, 1U}).SubmitResult() == ErrorCode::NOT_SUPPORT);
  TEST_ASSERT(null_uart.Write({&null_byte, 1U}) == ErrorCode::NOT_SUPPORT);
  TEST_ASSERT(null_read({&null_byte, 1U}) == ErrorCode::NOT_SUPPORT);
  TEST_ASSERT(null_write({&null_byte, 1U}) == ErrorCode::NOT_SUPPORT);

  static MockUART cdc(128U, 4U, 256U);
  static MockUART uart(128U, 4U, 256U);
  static uint8_t c2u_buf[BUF_SZ];
  static uint8_t u2c_buf[BUF_SZ];

  // Verify UART facade port query helpers and raw Port() accessors.
  TEST_ASSERT(cdc.Read.Port() == &cdc.rx);
  TEST_ASSERT(cdc.Write.Port() == &cdc.tx);
  TEST_ASSERT(cdc.Read->Capacity() == 128U);
  TEST_ASSERT(cdc.Read->Readable());
  TEST_ASSERT(cdc.Read->Size() == 0U);
  TEST_ASSERT(cdc.Write->Capacity() == 256U);
  TEST_ASSERT(cdc.Write->Writable());
  TEST_ASSERT(cdc.Write->Size() == 0U);
  {
    const uint8_t seed[3] = {0x11U, 0x22U, 0x33U};
    cdc.PushRx(seed, sizeof(seed), false);
    TEST_ASSERT(cdc.Read->Size() == sizeof(seed));
    TEST_ASSERT(cdc.Read->ClearQueuedData() == ErrorCode::OK);
    TEST_ASSERT(cdc.Read->Size() == 0U);
  }

  struct Bridge
  {
    MockUART* cdc;
    MockUART* uart;
    Callback<ErrorCode> cb_read_cdc;
    Callback<ErrorCode> cb_uart_write;
    Callback<ErrorCode> cb_uart_read;
    Callback<ErrorCode> cb_cdc_write;
  };
  static Bridge br{&cdc, &uart, {}, {}, {}, {}};

  br.cb_read_cdc = Callback<ErrorCode>::CreateGuarded(
      [](bool in_isr, Bridge* b, ErrorCode)
      {
        const size_t n = std::min(b->cdc->Read->Size(), BUF_SZ);
        TEST_ASSERT(b->cdc->Read({c2u_buf, n}, {}, in_isr).Ok());
        TEST_ASSERT(b->uart->Write({c2u_buf, n}, b->cb_uart_write, in_isr) ==
                    ErrorCode::OK);
      },
      &br);
  br.cb_uart_write = Callback<ErrorCode>::CreateGuarded(
      [](bool in_isr, Bridge* b, ErrorCode)
      { TEST_ASSERT(b->cdc->Read({nullptr, 0U}, b->cb_read_cdc, in_isr).Ok()); }, &br);
  br.cb_uart_read = Callback<ErrorCode>::CreateGuarded(
      [](bool in_isr, Bridge* b, ErrorCode)
      {
        const size_t n = std::min(b->uart->Read->Size(), BUF_SZ);
        TEST_ASSERT(b->uart->Read({u2c_buf, n}, {}, in_isr).Ok());
        TEST_ASSERT(b->cdc->Write({u2c_buf, n}, b->cb_cdc_write, in_isr) ==
                    ErrorCode::OK);
      },
      &br);
  br.cb_cdc_write = Callback<ErrorCode>::CreateGuarded(
      [](bool in_isr, Bridge* b, ErrorCode)
      { TEST_ASSERT(b->uart->Read({nullptr, 0U}, b->cb_uart_read, in_isr).Ok()); }, &br);

  cdc.tx_log.reserve(TOTAL);
  uart.tx_log.reserve(TOTAL);

  std::vector<uint8_t> c2u_src(TOTAL);
  std::vector<uint8_t> u2c_src(TOTAL);
  for (size_t i = 0U; i < TOTAL; ++i)
  {
    c2u_src[i] = static_cast<uint8_t>((i * 13U + 7U) & 0xFFU);
    u2c_src[i] = static_cast<uint8_t>((i * 29U + 3U) & 0xFFU);
  }

  TEST_ASSERT(cdc.Read({nullptr, 0U}, br.cb_read_cdc, false).Ok());
  TEST_ASSERT(uart.Read({nullptr, 0U}, br.cb_uart_read, false).Ok());

  std::atomic<uint32_t> feeders_done{0U};
  std::thread drain_uart(
      [&]()
      {
        for (;;)
        {
          const size_t moved = uart.DrainTxOnce(19U, true);
          if (uart.tx_log.size() == TOTAL)
          {
            return;
          }
          if (moved == 0U && feeders_done.load(std::memory_order_acquire) == 0U)
          {
            std::this_thread::yield();
          }
        }
      });
  std::thread drain_cdc(
      [&]()
      {
        for (;;)
        {
          const size_t moved = cdc.DrainTxOnce(23U, true);
          if (cdc.tx_log.size() == TOTAL)
          {
            return;
          }
          if (moved == 0U && feeders_done.load(std::memory_order_acquire) == 0U)
          {
            std::this_thread::yield();
          }
        }
      });

  auto push_stream = [&](MockUART& target, const std::vector<uint8_t>& src, size_t step)
  {
    size_t off = 0U;
    while (off < src.size())
    {
      const size_t avail = target.rx.EmptySize();
      const size_t n = std::min({step, avail, src.size() - off});
      if (n == 0U)
      {
        std::this_thread::yield();
        continue;
      }
      target.PushRx(src.data() + off, n, true);
      off += n;
    }
  };

  push_stream(cdc, c2u_src, 17U);
  push_stream(uart, u2c_src, 31U);
  feeders_done.store(1U, std::memory_order_release);
  drain_uart.join();
  drain_cdc.join();

  TEST_ASSERT(uart.tx_log == c2u_src);
  TEST_ASSERT(cdc.tx_log == u2c_src);

  // Callback::CreateGuarded 10,000-deep inline recursion flattening (direct + ReadPort).
  static ReadPort chain_port(16U);
  struct ChainCtx
  {
    ReadPort* port;
    uint8_t byte_buf;
    uint32_t count;
    uintptr_t sp_10;
    uintptr_t sp_9990;
    Callback<ErrorCode> cb;
  };
  static ChainCtx cctx{&chain_port, 0U, 0U, 0U, 0U, {}};
  cctx.cb = Callback<ErrorCode>::CreateGuarded(
      [](bool in_isr, ChainCtx* ctx, ErrorCode ec)
      {
        TEST_ASSERT(ec == ErrorCode::OK);
        const uint32_t d = ctx->count++;
        if (d == 10U)
        {
          ctx->sp_10 = ReadStackAddr();
        }
        else if (d == 9990U)
        {
          ctx->sp_9990 = ReadStackAddr();
        }
        if (ctx->count < CHAIN_DEPTH)
        {
          const uint8_t b = static_cast<uint8_t>(ctx->count & 0xFFU);
          auto q = ctx->port->GetReadQueue(in_isr);
          TEST_ASSERT(q.PushBatch(&b, 1U) == ErrorCode::OK);
          q.Publish();
          TEST_ASSERT((*ctx->port)(RawData{&ctx->byte_buf, 1U}, ctx->cb, in_isr).Ok());
        }
      },
      &cctx);

  struct DirectChainCtx
  {
    Callback<ErrorCode>* guard;
    uint32_t count;
    uintptr_t sp_10;
    uintptr_t sp_9990;
  };
  static Callback<ErrorCode> direct_guard;
  static DirectChainCtx dctx{&direct_guard, 0U, 0U, 0U};
  direct_guard = Callback<ErrorCode>::CreateGuarded(
      [](bool in_isr, DirectChainCtx* ctx, ErrorCode ec)
      {
        TEST_ASSERT(ec == ErrorCode::OK);
        const uint32_t d = ctx->count++;
        if (d == 10U)
        {
          ctx->sp_10 = ReadStackAddr();
        }
        else if (d == 9990U)
        {
          ctx->sp_9990 = ReadStackAddr();
        }
        if (ctx->count < CHAIN_DEPTH)
        {
          ctx->guard->Run(in_isr, ErrorCode::OK);
        }
      },
      &dctx);

  const size_t heap_before = CurrentHeapBytes();
  direct_guard.Run(false, ErrorCode::OK);
  TEST_ASSERT(dctx.count == CHAIN_DEPTH);
  TEST_ASSERT(AbsDiff(dctx.sp_9990, dctx.sp_10) == 0U);

  {
    const uint8_t b0 = 0U;
    auto q = chain_port.GetReadQueue(false);
    TEST_ASSERT(q.PushBatch(&b0, 1U) == ErrorCode::OK);
    q.Publish();
  }
  TEST_ASSERT(chain_port(RawData{&cctx.byte_buf, 1U}, cctx.cb, false).Ok());
  TEST_ASSERT(cctx.count == CHAIN_DEPTH);
  TEST_ASSERT(AbsDiff(cctx.sp_9990, cctx.sp_10) == 0U);
  TEST_ASSERT(CurrentHeapBytes() == heap_before);
}

// Scenario 2: MakeSync(uart.Read) infinite & chrono defaults, .WithTimeout override,
//             0ms valid, negative / >= UINT32_MAX ARG_ERR pre-submit, partial preserve.
void TestMakeSyncReadAndTimeouts()
{
  static constexpr uint32_t ROUNDS = 128U;
  static MockUART uart(128U, 2U, 64U);
  static auto dr16_inf = MakeSync(uart.Read);
  static auto dr16_read = MakeSync(uart.Read, 20ms);
  static auto dr16_neg = MakeSync(uart.Read, -1ms);
  static auto dr16_max = MakeSync(uart.Read, std::chrono::milliseconds(UINT32_MAX));
  static auto dr16_over =
      MakeSync(uart.Read, std::chrono::milliseconds(int64_t{UINT32_MAX} + 1));

  uint8_t good[18];
  EncodeDr16(good, 1024U, 1024U, 1024U, 1024U, 1U, 3U);
  uint8_t buf[18];
  Dr16Data parsed{};

  // ARG_ERR before submit: invalid timeout must not consume queued bytes or touch buf.
  std::memset(buf, 0xEE, sizeof(buf));
  uart.PushRx(good, 18U, true);
  TEST_ASSERT(dr16_neg({buf, 18}) == ErrorCode::ARG_ERR);
  TEST_ASSERT(dr16_max({buf, 18}) == ErrorCode::ARG_ERR);
  TEST_ASSERT(dr16_over({buf, 18}) == ErrorCode::ARG_ERR);
  TEST_ASSERT(dr16_read.WithTimeout(-1ms, {buf, 18}) == ErrorCode::ARG_ERR);
  TEST_ASSERT(dr16_read.WithTimeout(std::chrono::milliseconds(UINT32_MAX), {buf, 18}) ==
              ErrorCode::ARG_ERR);
  TEST_ASSERT(dr16_inf.WithTimeout(-5ms, {buf, 18}) == ErrorCode::ARG_ERR);
  TEST_ASSERT(dr16_inf.WithTimeout(std::chrono::milliseconds(UINT32_MAX), {buf, 18}) ==
              ErrorCode::ARG_ERR);
  TEST_ASSERT(uart.Read->Size() == 18U);
  for (uint8_t b : buf)
  {
    TEST_ASSERT(b == 0xEEU);
  }

  // 0ms is valid: succeeds immediately when 18B ready, TIMEOUT when empty.
  TEST_ASSERT(dr16_read.WithTimeout(0ms, {buf, 18}) == ErrorCode::OK);
  TEST_ASSERT(std::memcmp(buf, good, 18U) == 0);
  TEST_ASSERT(dr16_read.WithTimeout(0ms, {buf, 18}) == ErrorCode::TIMEOUT);
  TEST_ASSERT(dr16_inf.WithTimeout(0ms, {buf, 18}) == ErrorCode::TIMEOUT);

  // Infinite default blocks until producer pushes full frame.
  {
    std::thread p(
        [&]()
        {
          std::this_thread::sleep_for(std::chrono::milliseconds(3));
          uart.PushRx(good, 18U, true);
        });
    TEST_ASSERT(dr16_inf({buf, 18}) == ErrorCode::OK);
    p.join();
    TEST_ASSERT(std::memcmp(buf, good, 18U) == 0);
    TEST_ASSERT(ParseDr16(buf, parsed));
  }

  // WithTimeout overrides for one call only and restores 20ms default.
  {
    std::thread p(
        [&]()
        {
          std::this_thread::sleep_for(std::chrono::milliseconds(8));
          uart.PushRx(good, 18U, true);
        });
    TEST_ASSERT(dr16_read.WithTimeout(1ms, {buf, 18}) == ErrorCode::TIMEOUT);
    TEST_ASSERT(dr16_read({buf, 18}) == ErrorCode::OK);
    p.join();
    TEST_ASSERT(std::memcmp(buf, good, 18U) == 0);
  }

  // Partial arrival (17B) times out cleanly, preserves bytes and leaves buf untouched.
  std::memset(buf, 0xA5, sizeof(buf));
  uart.PushRx(good, 17U, true);
  TEST_ASSERT(dr16_read.WithTimeout(5ms, {buf, 18}) == ErrorCode::TIMEOUT);
  for (uint8_t b : buf)
  {
    TEST_ASSERT(b == 0xA5U);
  }
  TEST_ASSERT(uart.Read->Size() == 17U);
  uart.PushRx(good + 17U, 1U, true);
  TEST_ASSERT(dr16_read({buf, 18}) == ErrorCode::OK);
  TEST_ASSERT(std::memcmp(buf, good, 18U) == 0);
  TEST_ASSERT(ParseDr16(buf, parsed));

  // Multi-threaded 18th-byte vs timeout race (both OK and TIMEOUT observed).
  uint32_t ok_count = 0U;
  uint32_t tmo_count = 0U;
  for (uint32_t i = 0U; i < ROUNDS; ++i)
  {
    uart.PushRx(good, 17U, true);
    const bool delay_prod = (i % 2U) == 1U;
    std::thread p(
        [&]()
        {
          if (delay_prod)
          {
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
          }
          uart.PushRx(good + 17U, 1U, true);
        });
    const ErrorCode ec =
        delay_prod ? dr16_read.WithTimeout(0ms, {buf, 18}) : dr16_read({buf, 18});
    p.join();
    if (ec == ErrorCode::OK)
    {
      ++ok_count;
      TEST_ASSERT(std::memcmp(buf, good, 18U) == 0);
      TEST_ASSERT(ParseDr16(buf, parsed));
    }
    else
    {
      TEST_ASSERT(ec == ErrorCode::TIMEOUT);
      ++tmo_count;
      TEST_ASSERT(uart.Read->Size() >= 17U);
      TEST_ASSERT(dr16_read({buf, 18}) == ErrorCode::OK);
      TEST_ASSERT(std::memcmp(buf, good, 18U) == 0);
    }
  }
  TEST_ASSERT(ok_count > 0U && tmo_count > 0U);
  TEST_ASSERT(uart.Read->Size() == 0U);
}

// Scenario 3: 0-byte MakeSync(uart.Read, 50ms) arrival wakeup & race.
void TestZeroByteSyncRead()
{
  static constexpr uint32_t ROUNDS = 64U;
  static MockUART uart(128U, 2U, 64U);
  static auto wait_rx = MakeSync(uart.Read, 50ms);

  uint8_t frame[19];
  for (size_t i = 0U; i < sizeof(frame); ++i)
  {
    frame[i] = static_cast<uint8_t>(0x30U + i);
  }
  uint8_t out[32]{};

  TEST_ASSERT(wait_rx.WithTimeout(5ms, {nullptr, 0}) == ErrorCode::TIMEOUT);
  TEST_ASSERT(wait_rx.WithTimeout(5ms, {nullptr, 0}) == ErrorCode::TIMEOUT);

  std::thread p(
      [&]()
      {
        std::this_thread::sleep_for(std::chrono::milliseconds(3));
        uart.PushRx(frame, sizeof(frame), true);
      });
  TEST_ASSERT(wait_rx({nullptr, 0}) == ErrorCode::OK);
  p.join();
  TEST_ASSERT(uart.Read->Size() == sizeof(frame));
  TEST_ASSERT(wait_rx({out, sizeof(frame)}) == ErrorCode::OK);
  TEST_ASSERT(std::memcmp(out, frame, sizeof(frame)) == 0);

  uint32_t ok_count = 0U;
  uint32_t tmo_count = 0U;
  for (uint32_t i = 0U; i < ROUNDS; ++i)
  {
    const bool delay_prod = (i % 2U) == 1U;
    const uint8_t b = static_cast<uint8_t>(i & 0xFFU);
    std::thread prod(
        [&]()
        {
          if (delay_prod)
          {
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
          }
          uart.PushRx(&b, 1U, true);
        });
    const ErrorCode ec =
        delay_prod ? wait_rx.WithTimeout(0ms, {nullptr, 0}) : wait_rx({nullptr, 0});
    prod.join();
    TEST_ASSERT(ec != ErrorCode::BUSY);
    if (ec == ErrorCode::OK)
    {
      ++ok_count;
    }
    else
    {
      TEST_ASSERT(ec == ErrorCode::TIMEOUT);
      ++tmo_count;
      TEST_ASSERT(wait_rx({nullptr, 0}) == ErrorCode::OK);
    }
    TEST_ASSERT(uart.Read->Size() == 1U);
    uint8_t got = 0U;
    TEST_ASSERT(wait_rx({&got, 1}) == ErrorCode::OK);
    TEST_ASSERT(got == b);
  }
  TEST_ASSERT(ok_count > 0U && tmo_count > 0U);
}

// Scenario 4: Shared SPI/I2C devices, BusLockGuard, Migrate, Select/Deselect,
//             stuck-peer timeout, BUS-07/BUS-09 cancel rules, concurrent DMA worker.
void TestSharedBusAndLockGuard()
{
  static uint8_t spi_rx_buf[32], spi_tx_buf[32];
  static MockSPI spi(RawData{spi_rx_buf, sizeof(spi_rx_buf)},
                     RawData{spi_tx_buf, sizeof(spi_tx_buf)});
  static MockGPIO cs_bmi, cs_spl;
  static SPIDevice bmi = spi.RegisterDevice(&cs_bmi, false);
  static SPIDevice spl = spi.RegisterDevice(&cs_spl, false);
  static auto bmi_rd = MakeSync(bmi.Read, 20ms);
  static auto bmi_wr = MakeSync(bmi.Write, 20ms);
  static auto bmi_rw = MakeSync(bmi.ReadAndWrite, 20ms);
  static auto bmi_rw_inf = MakeSync(bmi.ReadAndWrite);
  static auto bmi_xfer = MakeSync(bmi.Transfer, 20ms);
  static auto spl_rw = MakeSync(spl.ReadAndWrite, 20ms);
  static auto bmi_lock = MakeSync(bmi.Lock, 10ms);
  static auto bmi_lock_inf = MakeSync(bmi.Lock);
  static auto spl_lock = MakeSync(spl.Lock, 10ms);

  static MockI2C i2c;
  static I2CDevice baro_i2c = i2c.RegisterDevice(0x77U);
  static auto i2c_raw_wr = MakeSync(baro_i2c.Write, 5ms);
  static auto i2c_raw_rd = MakeSync(baro_i2c.Read, 5ms);
  static auto i2c_wr_rd = MakeSync(baro_i2c.WriteRead, 5ms);
  static auto i2c_wr = MakeSync(baro_i2c.MemWrite, 5ms);
  static auto i2c_rd = MakeSync(baro_i2c.MemRead, 5ms);
  static auto i2c_rd_inf = MakeSync(baro_i2c.MemRead);

  TEST_ASSERT(&bmi.GetBus() == &spi);
  TEST_ASSERT(&baro_i2c.GetBus() == &i2c);

  struct AsyncRes
  {
    std::atomic<uint32_t> calls{0U};
    std::atomic<int32_t> ec{static_cast<int32_t>(ErrorCode::FAILED)};
    std::atomic<BusLock*> lock{nullptr};
  };
  static AsyncRes x_res{};
  static AsyncRes y_res{};
  static AsyncRes lock_res{};
  static AsyncRes y_lock_res{};
  static auto x_cb = Callback<ErrorCode>::Create(
      [](bool, AsyncRes* r, ErrorCode ec)
      {
        r->ec.store(static_cast<int32_t>(ec), std::memory_order_release);
        r->calls.fetch_add(1U, std::memory_order_release);
      },
      &x_res);
  static auto y_cb = Callback<ErrorCode>::Create(
      [](bool, AsyncRes* r, ErrorCode ec)
      {
        r->ec.store(static_cast<int32_t>(ec), std::memory_order_release);
        r->calls.fetch_add(1U, std::memory_order_release);
      },
      &y_res);
  static auto lock_cb = Callback<ErrorCode, BusLock*>::Create(
      [](bool, AsyncRes* r, ErrorCode ec, BusLock* lk)
      {
        r->ec.store(static_cast<int32_t>(ec), std::memory_order_release);
        r->lock.store(lk, std::memory_order_release);
        r->calls.fetch_add(1U, std::memory_order_release);
      },
      &lock_res);
  static auto y_lock_cb = Callback<ErrorCode, BusLock*>::Create(
      [](bool, AsyncRes* r, ErrorCode ec, BusLock* lk)
      {
        r->ec.store(static_cast<int32_t>(ec), std::memory_order_release);
        r->lock.store(lk, std::memory_order_release);
        r->calls.fetch_add(1U, std::memory_order_release);
      },
      &y_lock_res);

  // I2C Read/Write/WriteRead/MemWrite/MemRead (8-bit & 16-bit) with braced {buf, n}.
  uint8_t raw_w[3] = {0x12U, 0x34U, 0x56U};
  uint8_t raw_r[3]{};
  TEST_ASSERT(i2c_raw_wr({raw_w, 3}) == ErrorCode::OK);
  TEST_ASSERT(i2c_raw_rd({raw_r, 3}) == ErrorCode::OK);
  TEST_ASSERT(std::memcmp(raw_w, raw_r, 3U) == 0);

  uint8_t id8_w = 0x10U, id8_r = 0U, id8_inf = 0U;
  TEST_ASSERT(i2c_wr(0x0DU, {&id8_w, 1}) == ErrorCode::OK);
  TEST_ASSERT(i2c_rd(0x0DU, {&id8_r, 1}) == ErrorCode::OK);
  TEST_ASSERT(id8_r == 0x10U);
  TEST_ASSERT(i2c_rd_inf(0x0DU, {&id8_inf, 1}) == ErrorCode::OK);
  TEST_ASSERT(id8_inf == 0x10U);

  uint8_t reg_addr = 0x0DU, wr_rd_out = 0U;
  TEST_ASSERT(i2c_wr_rd({&reg_addr, 1}, {&wr_rd_out, 1}) == ErrorCode::OK);
  TEST_ASSERT(wr_rd_out == 0x10U);

  uint8_t id16_w[2] = {0xCAU, 0xFEU}, id16_r[2]{};
  TEST_ASSERT(i2c_wr(0x1234U, {id16_w, 2}, I2C::MemAddrLength::BYTE_16, nullptr) ==
              ErrorCode::OK);
  TEST_ASSERT(i2c_rd(0x1234U, {id16_r, 2}, I2C::MemAddrLength::BYTE_16, nullptr) ==
              ErrorCode::OK);
  TEST_ASSERT(id16_r[0] == 0xCAU && id16_r[1] == 0xFEU);

  // BusLockGuard ARG_ERR before submit on invalid timeout.
  {
    auto guard_bad = bmi_lock.WithTimeout(-1ms);
    TEST_ASSERT(guard_bad.Error() == ErrorCode::ARG_ERR &&
                guard_bad.GetLock() == nullptr);
    auto guard_max = bmi_lock.WithTimeout(std::chrono::milliseconds(UINT32_MAX));
    TEST_ASSERT(guard_max.Error() == ErrorCode::ARG_ERR &&
                guard_max.GetLock() == nullptr);
    auto guard_inf_bad = bmi_lock_inf.WithTimeout(-1ms);
    TEST_ASSERT(guard_inf_bad.Error() == ErrorCode::ARG_ERR &&
                guard_inf_bad.GetLock() == nullptr);
  }

  // Inline SPI ops, BusLockGuard move semantics, Select/Deselect, Migrate.
  spi.inline_mode.store(1U, std::memory_order_release);
  uint8_t tx[8] = {1, 2, 3, 4, 5, 6, 7, 8}, rx[8]{};
  for (int i = 0; i < 4; ++i)
  {
    TEST_ASSERT(bmi_rw({rx, 8}, {tx, 8}) == ErrorCode::OK);
    TEST_ASSERT(bmi_rw_inf({rx, 8}, {tx, 8}) == ErrorCode::OK);
    TEST_ASSERT(bmi_rd({rx, 8}) == ErrorCode::OK);
    TEST_ASSERT(bmi_wr({tx, 8}) == ErrorCode::OK);
    TEST_ASSERT(bmi_xfer(false, 4U) == ErrorCode::ARG_ERR);
    TEST_ASSERT(spl_rw({rx, 8}, {tx, 8}) == ErrorCode::OK);
  }
  {
    auto guard_src = bmi_lock();
    TEST_ASSERT(guard_src.Error() == ErrorCode::OK && guard_src.GetLock() != nullptr);
    auto guard = std::move(guard_src);
    TEST_ASSERT(guard_src.GetLock() == nullptr);
    TEST_ASSERT(guard.Error() == ErrorCode::OK && guard.GetLock() != nullptr);
    TEST_ASSERT(bmi.Select(guard.GetLock()) == ErrorCode::OK);
    TEST_ASSERT(cs_bmi.level == false);
    TEST_ASSERT(bmi_rw({rx, 8}, {tx, 8}, guard.GetLock()) == ErrorCode::OK);
    TEST_ASSERT(bmi_xfer(false, 4U, guard.GetLock()) == ErrorCode::OK);
    TEST_ASSERT(cs_bmi.level == false);
    TEST_ASSERT(bmi.Deselect(guard.GetLock()) == ErrorCode::OK);
    TEST_ASSERT(cs_bmi.level == true);
    TEST_ASSERT(guard.GetLock()->Migrate(spl) == ErrorCode::OK);
    TEST_ASSERT(bmi_rw({rx, 8}, {tx, 8}, guard.GetLock()) == ErrorCode::ARG_ERR);
    TEST_ASSERT(spl_rw({rx, 8}, {tx, 8}, guard.GetLock()) == ErrorCode::OK);
    for (size_t i = 0U; i < 8U; ++i)
    {
      TEST_ASSERT(rx[i] == static_cast<uint8_t>(tx[i] ^ 0x5AU));
    }
  }
  // Infinite lock works cleanly after moved guard destructed and released the lock.
  {
    auto guard_inf = bmi_lock_inf();
    TEST_ASSERT(guard_inf.Error() == ErrorCode::OK && guard_inf.GetLock() != nullptr);
    guard_inf.Unlock();
    TEST_ASSERT(guard_inf.GetLock() == nullptr);
  }

  // Stuck ACTIVE peer X: peer Y transfer & lock withdraw with TIMEOUT and 0 starts.
  spi.inline_mode.store(0U, std::memory_order_release);
  spi.hold_active.store(1U, std::memory_order_release);
  x_res.calls.store(0U);
  y_res.calls.store(0U);
  y_lock_res.calls.store(0U);
  spi.spl_starts.store(0U);

  uint8_t x_tx[4] = {0x11, 0x22, 0x33, 0x44};
  uint8_t x_rx[4]{};
  AsyncRequest x_req = bmi.ReadAndWrite({x_rx, 4}, {x_tx, 4}, x_cb, nullptr, false);
  TEST_ASSERT(x_req.Ok());
  TEST_ASSERT(spi.HasPending());

  uint8_t y_tx[4] = {0xBB, 0x66, 0x77, 0x88};
  uint8_t y_rx[4]{};
  TEST_ASSERT(spl_rw.WithTimeout(5ms, {y_rx, 4}, {y_tx, 4}) == ErrorCode::TIMEOUT);
  {
    auto guard_y = spl_lock.WithTimeout(5ms);
    TEST_ASSERT(guard_y.Error() == ErrorCode::TIMEOUT && guard_y.GetLock() == nullptr);
  }
  TEST_ASSERT(spi.spl_starts.load() == 0U);

  AsyncRequest y_req = spl.ReadAndWrite({y_rx, 4}, {y_tx, 4}, y_cb, nullptr, false);
  TEST_ASSERT(y_req.Ok());
  y_req.Cancel(CancelReason::TIMEOUT, false);
  TEST_ASSERT(y_res.calls.load(std::memory_order_acquire) == 1U);
  TEST_ASSERT(static_cast<ErrorCode>(y_res.ec.load(std::memory_order_acquire)) ==
              ErrorCode::TIMEOUT);

  AsyncRequest yl_req = spl.Lock(y_lock_cb, false);
  TEST_ASSERT(yl_req.Ok());
  yl_req.Cancel(CancelReason::TIMEOUT, false);
  TEST_ASSERT(y_lock_res.calls.load(std::memory_order_acquire) == 1U);
  TEST_ASSERT(static_cast<ErrorCode>(y_lock_res.ec.load(std::memory_order_acquire)) ==
              ErrorCode::TIMEOUT);
  TEST_ASSERT(y_lock_res.lock.load(std::memory_order_acquire) == nullptr);

  // BUS-07: Cancel on ACTIVE X is a no-op; releasing X delivers OK to X and 0 starts to
  // Y.
  x_req.Cancel(CancelReason::TIMEOUT, false);
  x_req.Cancel(CancelReason::ABORTED, true);
  TEST_ASSERT(x_res.calls.load(std::memory_order_acquire) == 0U);

  spi.hold_active.store(0U, std::memory_order_release);
  spi.CompletePending(true);
  TEST_ASSERT(x_res.calls.load(std::memory_order_acquire) == 1U);
  TEST_ASSERT(static_cast<ErrorCode>(x_res.ec.load(std::memory_order_acquire)) ==
              ErrorCode::OK);
  for (size_t i = 0U; i < 4U; ++i)
  {
    TEST_ASSERT(x_rx[i] == static_cast<uint8_t>(x_tx[i] ^ 0x5AU));
  }
  TEST_ASSERT(spi.spl_starts.load(std::memory_order_acquire) == 0U);
  TEST_ASSERT(y_res.calls.load(std::memory_order_acquire) == 1U);
  TEST_ASSERT(y_lock_res.calls.load(std::memory_order_acquire) == 1U);

  // BUS-09: Already-granted lock ignores Cancel; lock remains valid & held.
  lock_res.calls.store(0U);
  AsyncRequest lk_req = spl.Lock(lock_cb, false);
  TEST_ASSERT(lk_req.Ok());
  TEST_ASSERT(lock_res.calls.load(std::memory_order_acquire) == 1U);
  TEST_ASSERT(static_cast<ErrorCode>(lock_res.ec.load(std::memory_order_acquire)) ==
              ErrorCode::OK);
  BusLock* held = lock_res.lock.load(std::memory_order_acquire);
  TEST_ASSERT(held != nullptr);

  lk_req.Cancel(CancelReason::TIMEOUT, false);
  TEST_ASSERT(lock_res.calls.load(std::memory_order_acquire) == 1U);
  {
    auto guard_bmi = bmi_lock.WithTimeout(5ms);
    TEST_ASSERT(guard_bmi.Error() == ErrorCode::TIMEOUT &&
                guard_bmi.GetLock() == nullptr);
  }
  held->Unlock(false);

  // Concurrent DMA worker + two competing sensor threads.
  std::atomic<uint32_t> stop_dma{0U};
  std::thread dma_worker(
      [&]()
      {
        while (stop_dma.load(std::memory_order_acquire) == 0U)
        {
          spi.CompletePending(true);
          std::this_thread::yield();
        }
        spi.CompletePending(true);
      });

  std::thread t_bmi(
      [&]()
      {
        uint8_t btx[16], brx[16];
        for (int i = 0; i < 64; ++i)
        {
          std::memset(btx, static_cast<int>(i + 1), sizeof(btx));
          TEST_ASSERT(bmi_rw.WithTimeout(200ms, {brx, 16}, {btx, 16}) == ErrorCode::OK);
          for (size_t idx = 0U; idx < 16U; ++idx)
          {
            TEST_ASSERT(brx[idx] == static_cast<uint8_t>((i + 1) ^ 0x5AU));
          }
        }
      });

  std::thread t_spl(
      [&]()
      {
        uint8_t stx[12], srx[12];
        for (int i = 0; i < 64; ++i)
        {
          std::memset(stx, static_cast<int>(0x80 + i), sizeof(stx));
          auto guard = spl_lock.WithTimeout(200ms);
          TEST_ASSERT(guard.Error() == ErrorCode::OK && guard.GetLock() != nullptr);
          TEST_ASSERT(spl_rw.WithTimeout(200ms, {srx, 12}, {stx, 12}, guard.GetLock()) ==
                      ErrorCode::OK);
          for (size_t idx = 0U; idx < 12U; ++idx)
          {
            TEST_ASSERT(srx[idx] == static_cast<uint8_t>((0x80 + i) ^ 0x5AU));
          }
        }
      });

  t_bmi.join();
  t_spl.join();
  stop_dma.store(1U, std::memory_order_release);
  dma_worker.join();
}

// Scenario 5: MakeSync(uart.Write) detached timeout + WritePort::Stream + Pipe.
void TestMakeSyncWriteStreamAndPipe()
{
  static MockUART uart(64U, 4U, 64U);
  static MockUART q_full_uart(16U, 2U, 64U);
  static auto write_inf = MakeSync(uart.Write);
  static auto write = MakeSync(uart.Write, 50ms);
  static Pipe pipe(64U);
  static auto pipe_read = MakeSync(pipe.GetReadPort(), 20ms);
  static auto pipe_write = MakeSync(pipe.GetWritePort());
  static ReadPort& pipe_rp = pipe.GetReadPort();
  static WritePort& pipe_wp = pipe.GetWritePort();

  struct PipeReadRes
  {
    std::atomic<uint32_t> calls{0U};
    std::atomic<int32_t> ec{static_cast<int32_t>(ErrorCode::FAILED)};
  };
  static PipeReadRes pr{};
  static auto pr_cb = Callback<ErrorCode>::Create(
      [](bool, PipeReadRes* r, ErrorCode ec)
      {
        r->ec.store(static_cast<int32_t>(ec), std::memory_order_release);
        r->calls.fetch_add(1U, std::memory_order_release);
      },
      &pr);

  uart.tx_log.reserve(256U);
  q_full_uart.tx_log.reserve(64U);

  uint8_t msg_a[8] = {'A', 'A', 'A', 'A', 'A', 'A', 'A', 'A'};
  uint8_t msg_b[8] = {'B', 'B', 'B', 'B', 'B', 'B', 'B', 'B'};
  uint8_t msg_c[8] = {'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C'};

  // ARG_ERR before submit on invalid timeout.
  TEST_ASSERT(write.WithTimeout(-1ms, {msg_a, 8}) == ErrorCode::ARG_ERR);
  TEST_ASSERT(write.WithTimeout(std::chrono::milliseconds(UINT32_MAX), {msg_a, 8}) ==
              ErrorCode::ARG_ERR);
  TEST_ASSERT(write_inf.WithTimeout(-1ms, {msg_a, 8}) == ErrorCode::ARG_ERR);
  TEST_ASSERT(uart.Write->Size() == 0U);

  // Detached timeout A (FAILED) -> immediately submit B (OK) while A is in flight.
  uart.use_scripted = true;
  uart.tx_front_idx.store(0U, std::memory_order_release);
  uart.scripted_fail[0] = ErrorCode::FAILED;
  uart.scripted_fail[1] = ErrorCode::OK;
  uart.scripted_fail[2] = ErrorCode::OK;
  uart.scripted_fail[3] = ErrorCode::FAILED;
  uart.hold_tx.store(1U, std::memory_order_release);

  TEST_ASSERT(write.WithTimeout(5ms, {msg_a, 8}) == ErrorCode::TIMEOUT);
  TEST_ASSERT(uart.Write->Size() == 8U);

  // 0-byte bypass returns OK immediately even while detached write A is in flight.
  TEST_ASSERT(write({nullptr, 0}) == ErrorCode::OK);
  TEST_ASSERT(write_inf({nullptr, 0}) == ErrorCode::OK);

  std::thread drain_ab(
      [&]()
      {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        uart.hold_tx.store(0U, std::memory_order_release);
        while (uart.tx_front_idx.load(std::memory_order_acquire) < 2U)
        {
          uart.DrainTxOnce(64U, true);
          std::this_thread::yield();
        }
      });
  TEST_ASSERT(write({msg_b, 8}) == ErrorCode::OK);
  drain_ab.join();
  TEST_ASSERT(uart.tx_log.size() == 8U);
  TEST_ASSERT(std::memcmp(uart.tx_log.data(), msg_b, 8U) == 0);

  // Reverse check: detached timeout C succeeds OK, D gets D's own FAILED.
  uart.hold_tx.store(1U, std::memory_order_release);
  TEST_ASSERT(write.WithTimeout(5ms, {msg_c, 8}) == ErrorCode::TIMEOUT);
  std::thread drain_cd(
      [&]()
      {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        uart.hold_tx.store(0U, std::memory_order_release);
        while (uart.tx_front_idx.load(std::memory_order_acquire) < 4U)
        {
          uart.DrainTxOnce(64U, true);
          std::this_thread::yield();
        }
      });
  TEST_ASSERT(write_inf({msg_a, 8}) == ErrorCode::FAILED);
  drain_cd.join();
  TEST_ASSERT(uart.tx_log.size() == 16U);
  TEST_ASSERT(std::memcmp(uart.tx_log.data() + 8U, msg_c, 8U) == 0);
  uart.use_scripted = false;

  // Queue full returns FULL immediately without blocking.
  uart.hold_tx.store(1U, std::memory_order_release);
  uint8_t big[40];
  std::memset(big, 0x7E, sizeof(big));
  TEST_ASSERT(write.WithTimeout(5ms, {big, 40}) == ErrorCode::TIMEOUT);
  TEST_ASSERT(write({big, 40}) == ErrorCode::FULL);
  std::thread drain_after_full(
      [&]()
      {
        std::this_thread::sleep_for(std::chrono::milliseconds(3));
        uart.hold_tx.store(0U, std::memory_order_release);
        while (uart.Write->Size() > 0U)
        {
          uart.DrainTxOnce(64U, true);
          std::this_thread::yield();
        }
      });
  TEST_ASSERT(write({msg_b, 8}) == ErrorCode::OK);
  drain_after_full.join();

  // Direct MakeSync(WritePort&) + MakeSync(ReadPort&, 20ms) over Pipe.
  {
    const uint8_t direct_tx[4] = {'S', 'Y', 'N', 'C'};
    uint8_t direct_rx[4]{};
    TEST_ASSERT(pipe_write({direct_tx, 4}) == ErrorCode::OK);
    TEST_ASSERT(pipe_read({direct_rx, 4}) == ErrorCode::OK);
    TEST_ASSERT(std::memcmp(direct_rx, direct_tx, 4U) == 0);
  }

  // WritePort::Stream over Pipe: operator<<, Write(string_view), Commit(), callback.
  {
    const uint8_t p1[5] = {'H', 'E', 'L', 'L', 'O'};
    const uint8_t p2[4] = {'P', 'I', 'P', 'E'};
    uint8_t rbuf[5]{};

    WritePort::Stream st(pipe_wp);
    st << ConstRawData{p1, 5U};
    TEST_ASSERT(pipe_rp.Size() == 5U);
    TEST_ASSERT(pipe_read({rbuf, 5}) == ErrorCode::OK);
    TEST_ASSERT(std::memcmp(rbuf, p1, 5U) == 0);
    TEST_ASSERT(pipe_rp.Size() == 0U);

    uint8_t rbuf2[4]{};
    TEST_ASSERT(pipe_rp(RawData{rbuf2, 4U}, pr_cb, false).Ok());
    TEST_ASSERT(pr.calls.load() == 0U);
    TEST_ASSERT(st.Write(std::string_view{"PIPE", 4U}) == ErrorCode::OK);
    TEST_ASSERT(pr.calls.load() == 0U);
    TEST_ASSERT(st.Commit() == ErrorCode::OK);
    TEST_ASSERT(pr.calls.load() == 1U);
    TEST_ASSERT(static_cast<ErrorCode>(pr.ec.load()) == ErrorCode::OK);
    TEST_ASSERT(std::memcmp(rbuf2, p2, 4U) == 0);
  }

  // WritePort::Stream request queue FULL: no orphan bytes, auto-acquire after empty
  // Commit().
  {
    const uint8_t f1[2] = {'1', '2'};
    const uint8_t f2[2] = {'3', '4'};
    const uint8_t orphan[5] = {'X', 'X', 'X', 'X', 'X'};
    const uint8_t ok_msg[2] = {'O', 'K'};
    TEST_ASSERT(q_full_uart.Write({f1, 2}) == ErrorCode::OK);
    TEST_ASSERT(q_full_uart.Write({f2, 2}) == ErrorCode::OK);
    TEST_ASSERT(q_full_uart.Write->Size() == 4U);
    TEST_ASSERT(q_full_uart.tx.EmptySize() == 60U);

    {
      WritePort::Stream st_full(q_full_uart.tx);
      TEST_ASSERT(st_full.Acquire() == ErrorCode::FULL);
      TEST_ASSERT(st_full.Write({orphan, 5}) == ErrorCode::FULL);
      TEST_ASSERT(st_full.Commit() == ErrorCode::OK);
      TEST_ASSERT(st_full.EmptySize() == 0U);
      TEST_ASSERT(q_full_uart.Write->Size() == 4U);
    }

    TEST_ASSERT(q_full_uart.DrainTxOnce(64U, true) == 2U);
    TEST_ASSERT(q_full_uart.DrainTxOnce(64U, true) == 2U);
    TEST_ASSERT(q_full_uart.tx_log.size() == 4U);
    TEST_ASSERT(std::memcmp(q_full_uart.tx_log.data(), "1234", 4U) == 0);

    static std::atomic<uint32_t> stream_cb_calls{0U};
    static std::atomic<int32_t> stream_cb_ec{static_cast<int32_t>(ErrorCode::FAILED)};
    static auto stream_cb = Callback<ErrorCode>::Create(
        [](bool, void*, ErrorCode ec)
        {
          stream_cb_ec.store(static_cast<int32_t>(ec), std::memory_order_release);
          stream_cb_calls.fetch_add(1U, std::memory_order_release);
        },
        static_cast<void*>(nullptr));
    stream_cb_calls.store(0U);

    {
      WritePort::Stream st_ok(&q_full_uart.tx, stream_cb);
      TEST_ASSERT(st_ok.Commit() == ErrorCode::OK);
      TEST_ASSERT(stream_cb_calls.load() == 1U);
      TEST_ASSERT(static_cast<ErrorCode>(stream_cb_ec.load()) == ErrorCode::OK);
      stream_cb_calls.store(0U);
      TEST_ASSERT(st_ok.Write({ok_msg, 2}) == ErrorCode::OK);
      TEST_ASSERT(st_ok.Commit() == ErrorCode::OK);
    }
    TEST_ASSERT(q_full_uart.DrainTxOnce(64U, true) == 2U);
    TEST_ASSERT(stream_cb_calls.load() == 1U);
    TEST_ASSERT(static_cast<ErrorCode>(stream_cb_ec.load()) == ErrorCode::OK);
    TEST_ASSERT(q_full_uart.tx_log.size() == 6U);
    TEST_ASSERT(std::memcmp(q_full_uart.tx_log.data() + 4U, "OK", 2U) == 0);
  }
}

// Scenario 6: AsyncRequest value semantics, inert/live states, 4,096 copies,
//             65,536 inline resubmits, MT cancel race, and non-pending stress.
void TestAsyncRequestValueSemanticsAndStress()
{
  static constexpr uint32_t COPY_COUNT = 4096U;
  static constexpr uint32_t RESUBMIT_ITERS = 65536U;
  static constexpr uint32_t RACE_ROUNDS = 4000U;

  static ReadPort empty_rp(0U);
  static ReadPort err_rp(16U);
  static ReadPort fast_rp(8U);
  uint8_t dummy_buf[32]{};

  // Inert receipts: default EMPTY, explicit error, NOT_SUPPORT, SIZE_ERR, fast-path OK.
  {
    static std::atomic<uint32_t> cb_calls{0U};
    static std::atomic<int32_t> cb_ec{static_cast<int32_t>(ErrorCode::FAILED)};
    static auto cb = Callback<ErrorCode>::Create(
        [](bool, void*, ErrorCode ec)
        {
          cb_ec.store(static_cast<int32_t>(ec), std::memory_order_release);
          cb_calls.fetch_add(1U, std::memory_order_release);
        },
        static_cast<void*>(nullptr));
    cb_calls.store(0U);

    const size_t heap_before = CurrentHeapBytes();

    AsyncRequest def{};
    TEST_ASSERT(!def.Ok() && def.SubmitResult() == ErrorCode::EMPTY);
    def.Cancel();
    def.Cancel(false);
    def.Cancel(CancelReason::TIMEOUT, true);

    AsyncRequest explicit_err(ErrorCode::FAILED);
    TEST_ASSERT(!explicit_err.Ok() && explicit_err.SubmitResult() == ErrorCode::FAILED);
    explicit_err.Cancel(true);

    AsyncRequest ns = empty_rp(RawData{dummy_buf, 1U});
    TEST_ASSERT(!ns.Ok() && ns.SubmitResult() == ErrorCode::NOT_SUPPORT);
    ns.Cancel();

    AsyncRequest sz = err_rp(RawData{dummy_buf, 17U});
    TEST_ASSERT(!sz.Ok() && sz.SubmitResult() == ErrorCode::SIZE_ERR);
    sz.Cancel();

    {
      const uint8_t b = 0x99U;
      auto q = err_rp.GetReadQueue(false);
      TEST_ASSERT(q.PushBatch(&b, 1U) == ErrorCode::OK);
      q.Publish();
    }
    AsyncRequest fast = err_rp(RawData{dummy_buf, 1U});
    TEST_ASSERT(fast.Ok() && fast.SubmitResult() == ErrorCode::OK &&
                dummy_buf[0] == 0x99U);

    AsyncRequest live = err_rp(RawData{dummy_buf, 4U}, cb, false);
    TEST_ASSERT(live.Ok());
    fast.Cancel(CancelReason::TIMEOUT, false);
    TEST_ASSERT(cb_calls.load() == 0U);

    AsyncRequest busy = err_rp(RawData{dummy_buf, 4U});
    TEST_ASSERT(!busy.Ok() && busy.SubmitResult() == ErrorCode::BUSY);
    busy.Cancel();
    TEST_ASSERT(cb_calls.load() == 0U);

    // Copy, move, self-assign (via ref to avoid -Wself-assign-overloaded).
    AsyncRequest copied = live;
    AsyncRequest moved = std::move(copied);
    AsyncRequest& self_ref = moved;
    moved = self_ref;
    TEST_ASSERT(moved.Ok());

    // 4,096 copies sharing one ticket; cancel via middle copy + repeated cancels.
    static std::array<AsyncRequest, COPY_COUNT> copies;
    copies.fill(live);
    copies[COPY_COUNT / 2U].Cancel(CancelReason::ABORTED, false);
    TEST_ASSERT(cb_calls.load() == 1U &&
                static_cast<ErrorCode>(cb_ec.load()) == ErrorCode::ABORTED);
    copies[0].Cancel(CancelReason::TIMEOUT, false);
    copies[COPY_COUNT - 1U].Cancel(CancelReason::ABORTED, true);
    copies[1].Cancel(false);
    for (uint32_t i = 0U; i < COPY_COUNT; ++i)
    {
      copies[i].Cancel(CancelReason::TIMEOUT, false);
    }
    TEST_ASSERT(cb_calls.load() == 1U);

    TEST_ASSERT(CurrentHeapBytes() == heap_before);
  }

  // 65,536 inline callback resubmits with separate callback handle slot.
  static ReadPort resubmit_rp(16U);
  struct ResubmitCtx
  {
    ReadPort* port;
    uint8_t byte_buf;
    AsyncRequest cb_req;
    uint32_t ok_count;
    uint32_t abort_count;
    uint32_t false_cancels;
    uintptr_t sp_10;
    uintptr_t sp_65500;
    Callback<ErrorCode> cb;
  };
  static ResubmitCtx rs_ctx{&resubmit_rp, 0U, {}, 0U, 0U, 0U, 0U, 0U, {}};
  rs_ctx.cb = Callback<ErrorCode>::CreateGuarded(
      [](bool in_isr, ResubmitCtx* ctx, ErrorCode ec)
      {
        const uint32_t idx = ctx->ok_count;
        if (ec != ErrorCode::OK)
        {
          if (idx == RESUBMIT_ITERS - 1U && ec == ErrorCode::ABORTED)
          {
            ++ctx->abort_count;
            return;
          }
          ++ctx->false_cancels;
          return;
        }
        ++ctx->ok_count;
        if (ctx->ok_count == 10U)
        {
          ctx->sp_10 = ReadStackAddr();
        }
        else if (ctx->ok_count == 65500U)
        {
          ctx->sp_65500 = ReadStackAddr();
        }
        const AsyncRequest stale = ctx->cb_req;
        if (ctx->ok_count < RESUBMIT_ITERS - 1U)
        {
          const uint8_t b = static_cast<uint8_t>(ctx->ok_count & 0xFFU);
          auto q = ctx->port->GetReadQueue(in_isr);
          TEST_ASSERT(q.PushBatch(&b, 1U) == ErrorCode::OK);
          q.Publish();
        }
        const AsyncRequest next =
            (*ctx->port)(RawData{&ctx->byte_buf, 1U}, ctx->cb, in_isr);
        TEST_ASSERT(next.Ok());
        ctx->cb_req = next;
        stale.Cancel(CancelReason::ABORTED, in_isr);
        stale.Cancel(CancelReason::TIMEOUT, !in_isr);
      },
      &rs_ctx);

  {
    const size_t heap_before = CurrentHeapBytes();
    const uint8_t b0 = 0x42U;
    auto q = resubmit_rp.GetReadQueue(false);
    TEST_ASSERT(q.PushBatch(&b0, 1U) == ErrorCode::OK);
    q.Publish();
    const AsyncRequest outer_req =
        resubmit_rp(RawData{&rs_ctx.byte_buf, 1U}, rs_ctx.cb, false);
    TEST_ASSERT(outer_req.Ok());
    TEST_ASSERT(rs_ctx.ok_count == RESUBMIT_ITERS - 1U);
    TEST_ASSERT(rs_ctx.false_cancels == 0U);
    TEST_ASSERT(AbsDiff(rs_ctx.sp_65500, rs_ctx.sp_10) == 0U);
    rs_ctx.cb_req.Cancel(CancelReason::ABORTED, false);
    TEST_ASSERT(rs_ctx.abort_count == 1U);
    TEST_ASSERT(rs_ctx.false_cancels == 0U);
    TEST_ASSERT(CurrentHeapBytes() == heap_before);
  }

  // Multi-threaded last-byte completion vs Cancel(ABORTED) / Cancel(TIMEOUT) race.
  static ReadPort race_rp(16U);
  struct RaceCtx
  {
    ReadPort* port;
    uint8_t byte_buf;
    std::atomic<uint32_t> a_calls{0U};
    std::atomic<uint32_t> b_calls{0U};
    std::atomic<uint32_t> a_ok{0U};
    std::atomic<uint32_t> a_abort{0U};
    std::atomic<uint32_t> a_tmo{0U};
    std::atomic<uint32_t> b_ok{0U};
    std::atomic<uint32_t> b_false_cancel{0U};
    std::atomic<uint64_t> bytes_produced{0U};
    std::atomic<uint64_t> bytes_consumed{0U};
    AsyncRequest req_b{};
    Callback<ErrorCode> cb_a;
    Callback<ErrorCode> cb_b;
  };
  static RaceCtx rctx{};
  rctx.port = &race_rp;
  rctx.cb_b = Callback<ErrorCode>::Create(
      [](bool, RaceCtx* ctx, ErrorCode ec)
      {
        ctx->b_calls.fetch_add(1U, std::memory_order_relaxed);
        if (ec == ErrorCode::OK)
        {
          ctx->b_ok.fetch_add(1U, std::memory_order_relaxed);
          ctx->bytes_consumed.fetch_add(1U, std::memory_order_relaxed);
        }
        else
        {
          ctx->b_false_cancel.fetch_add(1U, std::memory_order_relaxed);
        }
      },
      &rctx);
  rctx.cb_a = Callback<ErrorCode>::Create(
      [](bool in_isr, RaceCtx* ctx, ErrorCode ec)
      {
        ctx->a_calls.fetch_add(1U, std::memory_order_relaxed);
        if (ec == ErrorCode::OK)
        {
          ctx->a_ok.fetch_add(1U, std::memory_order_relaxed);
          ctx->bytes_consumed.fetch_add(1U, std::memory_order_relaxed);
        }
        else if (ec == ErrorCode::ABORTED)
        {
          ctx->a_abort.fetch_add(1U, std::memory_order_relaxed);
        }
        else if (ec == ErrorCode::TIMEOUT)
        {
          ctx->a_tmo.fetch_add(1U, std::memory_order_relaxed);
        }
        const AsyncRequest nb =
            (*ctx->port)(RawData{&ctx->byte_buf, 1U}, ctx->cb_b, in_isr);
        TEST_ASSERT(nb.Ok());
        ctx->req_b = nb;
      },
      &rctx);

  std::atomic<uint32_t> go_seq{0U};
  std::atomic<uint32_t> done_prod{0U};
  std::atomic<uint32_t> done_cancel{0U};
  std::atomic<uint32_t> stop_workers{0U};
  std::atomic<uint32_t> cur_mode{0U};
  AsyncRequest cur_req_a{};
  std::atomic<uint32_t> req_ready_seq{0U};

  std::thread prod_th(
      [&]()
      {
        uint32_t seen = 0U;
        for (;;)
        {
          while (go_seq.load(std::memory_order_acquire) == seen)
          {
            if (stop_workers.load(std::memory_order_acquire) != 0U)
            {
              return;
            }
          }
          ++seen;
          const uint8_t b = static_cast<uint8_t>(seen & 0xFFU);
          auto q = rctx.port->GetReadQueue(true);
          TEST_ASSERT(q.PushBatch(&b, 1U) == ErrorCode::OK);
          rctx.bytes_produced.fetch_add(1U, std::memory_order_relaxed);
          q.Publish();
          done_prod.store(seen, std::memory_order_release);
        }
      });

  std::thread cancel_th(
      [&]()
      {
        uint32_t seen = 0U;
        for (;;)
        {
          while (go_seq.load(std::memory_order_acquire) == seen)
          {
            if (stop_workers.load(std::memory_order_acquire) != 0U)
            {
              return;
            }
          }
          ++seen;
          while (req_ready_seq.load(std::memory_order_acquire) != seen)
          {
          }
          const AsyncRequest snap_a = cur_req_a;
          const uint32_t mode = cur_mode.load(std::memory_order_acquire);
          if (mode == 0U)
          {
            snap_a.Cancel(CancelReason::TIMEOUT, false);
          }
          else if (mode == 1U)
          {
            snap_a.Cancel(CancelReason::ABORTED, false);
          }
          else
          {
            snap_a.Cancel(CancelReason::TIMEOUT, false);
            snap_a.Cancel(CancelReason::ABORTED, false);
          }
          done_cancel.store(seen, std::memory_order_release);
        }
      });

  uint32_t seq = 0U;
  for (uint32_t r = 0U; r < RACE_ROUNDS; ++r)
  {
    const uint32_t prev_a_calls = rctx.a_calls.load(std::memory_order_relaxed);
    const uint32_t prev_b_calls = rctx.b_calls.load(std::memory_order_relaxed);
    const uint32_t prev_a_ok = rctx.a_ok.load(std::memory_order_relaxed);

    cur_req_a = (*rctx.port)(RawData{&rctx.byte_buf, 1U}, rctx.cb_a, false);
    TEST_ASSERT(cur_req_a.Ok());

    ++seq;
    cur_mode.store(r % 3U, std::memory_order_release);
    req_ready_seq.store(seq, std::memory_order_release);
    go_seq.store(seq, std::memory_order_release);

    while (done_prod.load(std::memory_order_acquire) != seq ||
           done_cancel.load(std::memory_order_acquire) != seq)
    {
    }

    TEST_ASSERT(rctx.a_calls.load(std::memory_order_relaxed) == prev_a_calls + 1U);

    if (rctx.a_ok.load(std::memory_order_relaxed) == prev_a_ok + 1U)
    {
      TEST_ASSERT(rctx.b_calls.load(std::memory_order_relaxed) == prev_b_calls);
      const uint8_t extra = static_cast<uint8_t>((r + 7U) & 0xFFU);
      auto q = rctx.port->GetReadQueue(true);
      TEST_ASSERT(q.PushBatch(&extra, 1U) == ErrorCode::OK);
      rctx.bytes_produced.fetch_add(1U, std::memory_order_relaxed);
      q.Publish();
    }

    TEST_ASSERT(rctx.b_calls.load(std::memory_order_relaxed) == prev_b_calls + 1U);
    TEST_ASSERT(rctx.b_false_cancel.load(std::memory_order_relaxed) == 0U);
    TEST_ASSERT(rctx.port->Size() == 0U);
    TEST_ASSERT(rctx.bytes_consumed.load(std::memory_order_relaxed) ==
                rctx.bytes_produced.load(std::memory_order_relaxed));
  }

  stop_workers.store(1U, std::memory_order_release);
  prod_th.join();
  cancel_th.join();

  TEST_ASSERT(rctx.a_calls.load() == RACE_ROUNDS);
  TEST_ASSERT(rctx.b_calls.load() == RACE_ROUNDS);
  TEST_ASSERT(rctx.b_ok.load() == RACE_ROUNDS);
  TEST_ASSERT(rctx.b_false_cancel.load() == 0U);
  TEST_ASSERT(rctx.bytes_consumed.load() == rctx.bytes_produced.load());

  // Non-pending fast-path + rejected ops leave pending cancellation healthy (no hooks).
  {
    static std::atomic<uint32_t> tail_calls{0U};
    static std::atomic<int32_t> tail_ec{static_cast<int32_t>(ErrorCode::FAILED)};
    static auto tail_cb = Callback<ErrorCode>::Create(
        [](bool, void*, ErrorCode ec)
        {
          tail_ec.store(static_cast<int32_t>(ec), std::memory_order_release);
          tail_calls.fetch_add(1U, std::memory_order_release);
        },
        static_cast<void*>(nullptr));
    tail_calls.store(0U);

    const size_t heap_before = CurrentHeapBytes();
    uint8_t byte_in = 0xABU;
    uint8_t byte_out = 0U;

    AsyncRequest r1 = fast_rp(RawData{&byte_out, 1U}, {}, false);
    TEST_ASSERT(r1.Ok());
    r1.Cancel(CancelReason::ABORTED, false);

    for (uint32_t i = 0U; i < 100000U; ++i)
    {
      auto q = fast_rp.GetReadQueue(true);
      TEST_ASSERT(q.PushBatch(&byte_in, 1U) == ErrorCode::OK);
      q.Publish();
      AsyncRequest fast = fast_rp(RawData{&byte_out, 1U}, {}, false);
      TEST_ASSERT(fast.Ok());
      TEST_ASSERT(byte_out == byte_in);
    }
    for (uint32_t i = 0U; i < 1000U; ++i)
    {
      TEST_ASSERT(fast_rp.ClearQueuedData(false) == ErrorCode::OK);
      AsyncRequest bad = fast_rp(RawData{&byte_out, 16U}, {}, false);
      TEST_ASSERT(!bad.Ok() && bad.SubmitResult() == ErrorCode::SIZE_ERR);
    }

    AsyncRequest r2 = fast_rp(RawData{&byte_out, 1U}, tail_cb, false);
    TEST_ASSERT(r2.Ok());
    r2.Cancel(CancelReason::TIMEOUT, false);
    TEST_ASSERT(tail_calls.load() == 1U &&
                static_cast<ErrorCode>(tail_ec.load()) == ErrorCode::TIMEOUT);

    TEST_ASSERT(CurrentHeapBytes() == heap_before);
  }
}

void TestTransientLocalMakeSyncZeroHeap()
{
  static uint8_t rx_buf[16];
  static uint8_t tx_buf[16];
  static MockSPI spi(RawData{rx_buf, sizeof(rx_buf)}, RawData{tx_buf, sizeof(tx_buf)});
  static MockGPIO cs;
  static SPIDevice dev = spi.RegisterDevice(&cs, false);
  spi.inline_mode.store(1U, std::memory_order_release);

  static Pipe pipe(64);
  ReadPort& rp = pipe.GetReadPort();
  WritePort& wp = pipe.GetWritePort();

  auto run_one = [&](uint8_t byte)
  {
    {
      auto ws = MakeSync(wp, 50ms);
      TEST_ASSERT(ws(ConstRawData{&byte, 1U}) == ErrorCode::OK);
    }
    {
      uint8_t got = 0U;
      auto rs = MakeSync(rp, 50ms);
      TEST_ASSERT(rs(RawData{&got, 1U}) == ErrorCode::OK);
      TEST_ASSERT(got == byte);
    }
    {
      auto ls = MakeSync(dev.Lock, 50ms);
      auto guard = ls();
      TEST_ASSERT(guard.Error() == ErrorCode::OK);
      TEST_ASSERT(guard.GetLock() != nullptr);
    }
    {
      uint8_t rx = 0U;
      auto rws = MakeSync(dev.ReadAndWrite, 50ms);
      TEST_ASSERT(rws(RawData{&rx, 1U}, ConstRawData{&byte, 1U}) == ErrorCode::OK);
      TEST_ASSERT(rx == static_cast<uint8_t>(byte ^ spi.xor_key));
    }
  };

  // Warm up lazy internal paths before snapshotting net heap usage.
  run_one(0x5AU);
  const size_t heap_before = CurrentHeapBytes();
  for (uint32_t i = 0U; i < 2048U; ++i)
  {
    run_one(static_cast<uint8_t>(i & 0xFFU));
  }
  TEST_ASSERT(CurrentHeapBytes() == heap_before);
}

void TestSyncTypeAliases()
{
  struct SensorMemberHolder
  {
    explicit SensorMemberHolder(SPI& spi, GPIO& cs, I2C& i2c, UART& uart, Pipe& pipe)
        : spi_dev(spi.RegisterDevice(&cs, false)),
          i2c_dev(i2c.RegisterDevice(0x0EU)),
          spi_rw(MakeSync(spi_dev.ReadAndWrite)),
          spi_rw_timed(MakeSync(spi_dev.ReadAndWrite, 50ms)),
          spi_lock(MakeSync(spi_dev.Lock, 50ms)),
          i2c_mem_write(MakeSync(i2c_dev.MemWrite, 50ms)),
          i2c_mem_read(MakeSync(i2c_dev.MemRead, 50ms)),
          uart_read(MakeSync(uart.Read)),
          uart_write(MakeSync(uart.Write, 50ms)),
          pipe_read(MakeSync(pipe.GetReadPort())),
          pipe_write(MakeSync(pipe.GetWritePort(), 50ms))
    {
    }

    SPIDevice spi_dev;
    I2CDevice i2c_dev;
    Sync<&SPIDevice::ReadAndWrite> spi_rw;
    SyncTimed<&SPIDevice::ReadAndWrite> spi_rw_timed;
    SyncTimed<&SPIDevice::Lock> spi_lock;
    SyncTimed<&I2CDevice::MemWrite> i2c_mem_write;
    SyncTimed<&I2CDevice::MemRead> i2c_mem_read;
    Sync<&UART::Read> uart_read;
    SyncTimed<&UART::Write> uart_write;
    SyncOf<ReadPort> pipe_read;
    SyncTimedOf<WritePort> pipe_write;
  };

  static uint8_t spi_rx[16]{};
  static uint8_t spi_tx[16]{};
  static MockSPI spi({spi_rx, sizeof(spi_rx)}, {spi_tx, sizeof(spi_tx)});
  static MockGPIO cs;
  static MockI2C i2c;
  spi.inline_mode.store(1U, std::memory_order_release);

  static MockUART uart(32, 4, 32);
  uart.tx = [](WritePort&, bool in_isr)
  {
    while (uart.DrainTxOnce(32U, in_isr) != 0U)
    {
    }
  };
  static Pipe pipe(32);

  static SensorMemberHolder holder(spi, cs, i2c, uart, pipe);

  const uint8_t tx = 0x3CU;
  uint8_t rx = 0U;
  TEST_ASSERT(holder.spi_rw(RawData{&rx, 1U}, ConstRawData{&tx, 1U}) == ErrorCode::OK);
  TEST_ASSERT(rx == static_cast<uint8_t>(tx ^ spi.xor_key));

  rx = 0U;
  TEST_ASSERT(holder.spi_rw_timed(RawData{&rx, 1U}, ConstRawData{&tx, 1U}) ==
              ErrorCode::OK);
  TEST_ASSERT(rx == static_cast<uint8_t>(tx ^ spi.xor_key));

  {
    auto guard = holder.spi_lock();
    TEST_ASSERT(guard.Error() == ErrorCode::OK);
  }

  TEST_ASSERT(holder.i2c_mem_write(0x41U, ConstRawData{&tx, 1U}) == ErrorCode::OK);
  uint8_t reg_val = 0U;
  TEST_ASSERT(holder.i2c_mem_read(0x41U, RawData{&reg_val, 1U}) == ErrorCode::OK);
  TEST_ASSERT(reg_val == tx);

  TEST_ASSERT(holder.uart_write(ConstRawData{&tx, 1U}) == ErrorCode::OK);
  uart.PushRx(&tx, 1U);
  uint8_t uart_rx = 0U;
  TEST_ASSERT(holder.uart_read(RawData{&uart_rx, 1U}) == ErrorCode::OK);
  TEST_ASSERT(uart_rx == tx);

  TEST_ASSERT(holder.pipe_write(ConstRawData{&tx, 1U}) == ErrorCode::OK);
  uint8_t pipe_rx = 0U;
  TEST_ASSERT(holder.pipe_read(RawData{&pipe_rx, 1U}) == ErrorCode::OK);
  TEST_ASSERT(pipe_rx == tx);
}
}  // namespace

void test_make_sync()
{
  TestUartFacadeAndChainGuard();
  TestMakeSyncReadAndTimeouts();
  TestZeroByteSyncRead();
  TestSharedBusAndLockGuard();
  TestMakeSyncWriteStreamAndPipe();
  TestAsyncRequestValueSemanticsAndStress();
  TestTransientLocalMakeSyncZeroHeap();
  TestSyncTypeAliases();
}
