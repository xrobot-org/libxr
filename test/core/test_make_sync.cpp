// test_make_sync.cpp
// MakeSync, UART/SPI/I2C/Port adapters, WritePort::Stream, and AsyncRequest tests.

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
#include <vector>

#include "async_request.hpp"
#include "bus.hpp"
#include "gpio.hpp"
#include "i2c.hpp"
#include "libxr_assert.hpp"
#include "libxr_def.hpp"
#include "libxr_pipe.hpp"
#include "libxr_rw.hpp"
#include "make_sync.hpp"
#include "read_port.hpp"
#include "rw_test_common.hpp"
#include "spi.hpp"
#include "test_assert.hpp"
#include "uart.hpp"
#include "write_port.hpp"

#if defined(__has_feature)
#define LIBXR_TEST_ASAN __has_feature(address_sanitizer)
#define LIBXR_TEST_TSAN __has_feature(thread_sanitizer)
#else
#ifdef __SANITIZE_ADDRESS__
#define LIBXR_TEST_ASAN 1
#else
#define LIBXR_TEST_ASAN 0
#endif
#ifdef __SANITIZE_THREAD__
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

template <class Op, class T>
concept CanMakeSyncWith = requires(Op& op, T t) { MakeSync(op, t); };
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
template <class Wrapper, class... Args>
consteval bool RejectsIsrAndVoidPtr()
{
  return !CanCallSync<Wrapper, Args..., bool> && !CanCallSync<Wrapper, Args..., int> &&
         !CanCallSyncWithTimeout<Wrapper, Args..., bool> &&
         !CanCallSyncWithTimeout<Wrapper, Args..., int> &&
         !CanCallSync<Wrapper, Args..., void*>;
}
template <class Op>
consteval bool IsLockedFixedOp()
{
  return !std::is_copy_assignable_v<Op> && !HasPublicNodeMember<Op>;
}

using UartReadSync = decltype(MakeSync(std::declval<UART&>().Read));
using UartWriteSync = decltype(MakeSync(std::declval<UART&>().Write));
using SpiLockSync = decltype(MakeSync(std::declval<SPIDevice&>().Lock));
using SpiRwSync = decltype(MakeSync(std::declval<SPIDevice&>().ReadAndWrite));
using SpiTransferSync = decltype(MakeSync(std::declval<SPIDevice&>().Transfer));
using I2cMemReadSync = decltype(MakeSync(std::declval<I2CDevice&>().MemRead));

static_assert(
    CanMakeSyncWith<decltype(std::declval<UART&>().Read), std::chrono::milliseconds> &&
    CanMakeSyncWith<decltype(std::declval<UART&>().Write), std::chrono::milliseconds> &&
    CanMakeSyncWith<decltype(std::declval<SPIDevice&>().Lock),
                    std::chrono::milliseconds> &&
    CanMakeSyncWith<ReadPort, std::chrono::milliseconds> &&
    CanMakeSyncWith<WritePort, std::chrono::milliseconds> &&
    !CanMakeSyncWith<decltype(std::declval<UART&>().Read), int> &&
    !CanMakeSyncWith<decltype(std::declval<UART&>().Write), int> &&
    !CanMakeSyncWith<decltype(std::declval<SPIDevice&>().Lock), int> &&
    !CanMakeSyncWith<ReadPort, int> && !CanMakeSyncWith<WritePort, int>);
static_assert(std::is_trivially_copyable_v<AsyncRequest> &&
              std::is_trivially_destructible_v<AsyncRequest> &&
              sizeof(AsyncRequest) == 2U * sizeof(void*) &&
              sizeof(UART) == 3U * sizeof(void*));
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
static_assert(
    CanCallSync<UartReadSync, RawData> && CanCallSyncWithTimeout<UartReadSync, RawData> &&
    CanCallSync<UartWriteSync, ConstRawData> &&
    CanCallSyncWithTimeout<UartWriteSync, ConstRawData> && CanCallSync<SpiLockSync> &&
    CanCallSyncWithTimeout<SpiLockSync> &&
    CanCallSync<SpiRwSync, RawData, ConstRawData> &&
    CanCallSync<SpiRwSync, RawData, ConstRawData, BusLock*> &&
    CanCallSync<SpiRwSync, RawData, ConstRawData, std::nullptr_t> &&
    CanCallSyncWithTimeout<SpiRwSync, RawData, ConstRawData, BusLock*> &&
    CanCallSync<SpiTransferSync, bool, size_t> &&
    CanCallSync<SpiTransferSync, bool, size_t, BusLock*> &&
    CanCallSyncWithTimeout<SpiTransferSync, bool, size_t, BusLock*> &&
    CanCallSync<I2cMemReadSync, uint16_t, RawData> &&
    CanCallSync<I2cMemReadSync, uint16_t, RawData, I2C::MemAddrLength> &&
    CanCallSync<I2cMemReadSync, uint16_t, RawData, I2C::MemAddrLength, BusLock*> &&
    CanCallSyncWithTimeout<I2cMemReadSync, uint16_t, RawData, I2C::MemAddrLength,
                           BusLock*>);
static_assert(RejectsIsrAndVoidPtr<UartReadSync, RawData>() &&
              RejectsIsrAndVoidPtr<UartWriteSync, ConstRawData>() &&
              RejectsIsrAndVoidPtr<SpiLockSync>() &&
              RejectsIsrAndVoidPtr<SpiRwSync, RawData, ConstRawData, BusLock*>() &&
              RejectsIsrAndVoidPtr<I2cMemReadSync, uint16_t, RawData, I2C::MemAddrLength,
                                   BusLock*>());
static_assert(!CanCallSync<UartReadSync, RawData, BusLock*> &&
              !CanCallSyncWithTimeout<UartReadSync, RawData, BusLock*> &&
              !CanCallSync<UartWriteSync, ConstRawData, BusLock*> &&
              !CanCallSyncWithTimeout<UartWriteSync, ConstRawData, BusLock*> &&
              !CanCallSync<SpiLockSync, BusLock*> &&
              !CanCallSyncWithTimeout<SpiLockSync, BusLock*> &&
              !CanCallSync<SpiRwSync, RawData, ConstRawData, BusLock*, BusLock*> &&
              !CanCallSync<I2cMemReadSync, uint16_t, RawData, BusLock*> &&
              !CanCallSync<I2cMemReadSync, uint16_t, RawData, I2C::MemAddrLength,
                           BusLock*, BusLock*>);
static_assert(!std::is_copy_assignable_v<decltype(std::declval<UART&>().Read)> &&
              !std::is_copy_assignable_v<decltype(std::declval<UART&>().Write)> &&
              !HasPublicPortMember<decltype(std::declval<UART&>().Read)> &&
              !HasPublicPortMember<decltype(std::declval<UART&>().Write)> &&
              IsLockedFixedOp<decltype(std::declval<SPIDevice&>().Lock)>() &&
              IsLockedFixedOp<decltype(std::declval<SPIDevice&>().Read)>() &&
              IsLockedFixedOp<decltype(std::declval<SPIDevice&>().Write)>() &&
              IsLockedFixedOp<decltype(std::declval<SPIDevice&>().ReadAndWrite)>() &&
              IsLockedFixedOp<decltype(std::declval<SPIDevice&>().Transfer)>() &&
              IsLockedFixedOp<decltype(std::declval<I2CDevice&>().Read)>() &&
              IsLockedFixedOp<decltype(std::declval<I2CDevice&>().Write)>() &&
              IsLockedFixedOp<decltype(std::declval<I2CDevice&>().WriteRead)>() &&
              IsLockedFixedOp<decltype(std::declval<I2CDevice&>().MemRead)>() &&
              IsLockedFixedOp<decltype(std::declval<I2CDevice&>().MemWrite)>());
static_assert(!HasPublicRegisterExternalCancel<AsyncRequest> &&
              std::is_same_v<decltype(MakeSync(std::declval<UART&>().Read)),
                             decltype(MakeSync(std::declval<ReadPort&>()))> &&
              std::is_same_v<decltype(MakeSync(std::declval<UART&>().Write)),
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
  std::atomic<uint32_t> hold_tx{0U}, tx_front_idx{0U};
  ErrorCode scripted_fail[4]{ErrorCode::OK, ErrorCode::OK, ErrorCode::OK, ErrorCode::OK};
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
    const uint32_t idx = tx_front_idx.load(std::memory_order_relaxed);
    const ErrorCode fail_ec =
        (use_scripted && idx < 4U) ? scripted_fail[idx] : ErrorCode::OK;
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

struct StubGPIO final : public GPIO
{
  bool Read() override { return true; }
  void Write(bool) override {}
  ErrorCode EnableInterrupt() override { return ErrorCode::OK; }
  ErrorCode DisableInterrupt() override { return ErrorCode::OK; }
  ErrorCode SetConfig(Configuration) override { return ErrorCode::OK; }
};

struct InlineSPI final : public SPI
{
  uint8_t xor_key = 0x5AU;
  InlineSPI(RawData rx, RawData tx) : SPI(rx, tx) {}
  ErrorCode ReadAndWrite(RawData rx, ConstRawData tx, Callback cb, bool in_isr) override
  {
    for (size_t i = 0U; i < rx.size_; ++i)
    {
      const uint8_t b = (i < tx.size_) ? static_cast<const uint8_t*>(tx.addr_)[i] : 0U;
      static_cast<uint8_t*>(rx.addr_)[i] = static_cast<uint8_t>(b ^ xor_key);
    }
    cb.Run(in_isr, ErrorCode::OK);
    return ErrorCode::OK;
  }
  ErrorCode Transfer(bool, size_t, Callback cb, bool in_isr) override
  {
    cb.Run(in_isr, ErrorCode::OK);
    return ErrorCode::OK;
  }
  ErrorCode SetConfig(Configuration) override { return ErrorCode::OK; }
  uint32_t GetMaxBusSpeed() const override { return 42000000U; }
  Prescaler GetMaxPrescaler() const override { return Prescaler::DIV_256; }
};

struct InlineI2C final : public I2C
{
  uint8_t regs8[256]{};
  ErrorCode Read(uint16_t, RawData, Callback cb, bool in_isr) override
  {
    cb.Run(in_isr, ErrorCode::OK);
    return ErrorCode::OK;
  }
  ErrorCode Write(uint16_t, ConstRawData prefix, ConstRawData data, Callback cb,
                  bool in_isr) override
  {
    if (prefix.size_ == 1U && data.size_ > 0U)
    {
      regs8[*static_cast<const uint8_t*>(prefix.addr_)] =
          *static_cast<const uint8_t*>(data.addr_);
    }
    cb.Run(in_isr, ErrorCode::OK);
    return ErrorCode::OK;
  }
  ErrorCode WriteRead(uint16_t, ConstRawData w, RawData r, Callback cb,
                      bool in_isr) override
  {
    if (w.size_ == 1U && r.size_ > 0U)
    {
      *static_cast<uint8_t*>(r.addr_) = regs8[*static_cast<const uint8_t*>(w.addr_)];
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

void TestUartFacadeAndChainGuard()
{
  static constexpr size_t BUF_SZ = 64U, TOTAL = 16384U;
  static constexpr uint32_t CHAIN_DEPTH = 10000U;

  static NullUART null_uart;
  uint8_t null_byte = 0U;
  TEST_ASSERT(null_uart.Read.Port() == nullptr && null_uart.Write.Port() == nullptr &&
              null_uart.Read({&null_byte, 1U}).SubmitResult() == ErrorCode::NOT_SUPPORT &&
              null_uart.Write({&null_byte, 1U}) == ErrorCode::NOT_SUPPORT &&
              MakeSync(null_uart.Read)({&null_byte, 1U}) == ErrorCode::NOT_SUPPORT &&
              MakeSync(null_uart.Write)({&null_byte, 1U}) == ErrorCode::NOT_SUPPORT);

  static MockUART cdc(128U, 4U, 256U), uart(128U, 4U, 256U);
  static uint8_t c2u_buf[BUF_SZ], u2c_buf[BUF_SZ];
  TEST_ASSERT(cdc.Read.Port() == &cdc.rx && cdc.Write.Port() == &cdc.tx &&
              cdc.Read->Capacity() == 128U && cdc.Read->Readable() &&
              cdc.Read->Size() == 0U && cdc.Write->Capacity() == 256U &&
              cdc.Write->Writable() && cdc.Write->Size() == 0U);
  const uint8_t seed[3] = {0x11U, 0x22U, 0x33U};
  cdc.PushRx(seed, sizeof(seed), false);
  TEST_ASSERT(cdc.Read->Size() == sizeof(seed) &&
              cdc.Read->ClearQueuedData() == ErrorCode::OK && cdc.Read->Size() == 0U);

  struct Bridge
  {
    MockUART *cdc, *uart;
    Callback<ErrorCode> r_cdc, w_uart, r_uart, w_cdc;
  };
  static Bridge br{&cdc, &uart, {}, {}, {}, {}};
  br.r_cdc = Callback<ErrorCode>::CreateGuarded(
      [](bool isr, Bridge* b, ErrorCode)
      {
        const size_t n = std::min(b->cdc->Read->Size(), BUF_SZ);
        TEST_ASSERT(b->cdc->Read({c2u_buf, n}, {}, isr).Ok() &&
                    b->uart->Write({c2u_buf, n}, b->w_uart, isr) == ErrorCode::OK);
      },
      &br);
  br.w_uart = Callback<ErrorCode>::CreateGuarded(
      [](bool isr, Bridge* b, ErrorCode)
      { TEST_ASSERT(b->cdc->Read({nullptr, 0U}, b->r_cdc, isr).Ok()); }, &br);
  br.r_uart = Callback<ErrorCode>::CreateGuarded(
      [](bool isr, Bridge* b, ErrorCode)
      {
        const size_t n = std::min(b->uart->Read->Size(), BUF_SZ);
        TEST_ASSERT(b->uart->Read({u2c_buf, n}, {}, isr).Ok() &&
                    b->cdc->Write({u2c_buf, n}, b->w_cdc, isr) == ErrorCode::OK);
      },
      &br);
  br.w_cdc = Callback<ErrorCode>::CreateGuarded(
      [](bool isr, Bridge* b, ErrorCode)
      { TEST_ASSERT(b->uart->Read({nullptr, 0U}, b->r_uart, isr).Ok()); }, &br);

  std::vector<uint8_t> c2u_src(TOTAL), u2c_src(TOTAL);
  for (size_t i = 0U; i < TOTAL; ++i)
  {
    c2u_src[i] = static_cast<uint8_t>((i * 13U + 7U) & 0xFFU);
    u2c_src[i] = static_cast<uint8_t>((i * 29U + 3U) & 0xFFU);
  }
  TEST_ASSERT(cdc.Read({nullptr, 0U}, br.r_cdc, false).Ok() &&
              uart.Read({nullptr, 0U}, br.r_uart, false).Ok());
  std::atomic<uint32_t> feeders_done{0U};
  auto drain = [&](MockUART& dev, size_t chunk)
  {
    return std::thread(
        [&dev, &feeders_done, chunk]()
        {
          while (dev.tx_log.size() < TOTAL)
          {
            if (dev.DrainTxOnce(chunk, true) == 0U &&
                feeders_done.load(std::memory_order_acquire) == 0U)
            {
              std::this_thread::yield();
            }
          }
        });
  };
  std::thread drain_uart = drain(uart, 19U), drain_cdc = drain(cdc, 23U);
  auto push_stream = [&](MockUART& target, const std::vector<uint8_t>& src, size_t step)
  {
    for (size_t off = 0U; off < src.size();)
    {
      const size_t n = std::min({step, target.rx.EmptySize(), src.size() - off});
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
  TEST_ASSERT(uart.tx_log == c2u_src && cdc.tx_log == u2c_src);

  // Callback::CreateGuarded 10,000-deep recursion flattening + stale-cancel + 0 heap.
  static ReadPort chain_port(16U);
  struct ChainCtx
  {
    ReadPort* port;
    uint8_t byte_buf;
    AsyncRequest cb_req;
    uint32_t ok_count, abort_count, false_cancels;
    uintptr_t sp_10, sp_9990;
    Callback<ErrorCode> cb;
  };
  static ChainCtx cctx{&chain_port, 0U, {}, 0U, 0U, 0U, 0U, 0U, {}};
  cctx.cb = Callback<ErrorCode>::CreateGuarded(
      [](bool in_isr, ChainCtx* ctx, ErrorCode ec)
      {
        if (ec != ErrorCode::OK)
        {
          if (ctx->ok_count == CHAIN_DEPTH - 1U && ec == ErrorCode::ABORTED)
          {
            ++ctx->abort_count;
          }
          else
          {
            ++ctx->false_cancels;
          }
          return;
        }
        ++ctx->ok_count;
        if (ctx->ok_count == 10U)
        {
          ctx->sp_10 = ReadStackAddr();
        }
        else if (ctx->ok_count == 9990U)
        {
          ctx->sp_9990 = ReadStackAddr();
        }
        const AsyncRequest stale = ctx->cb_req;
        if (ctx->ok_count < CHAIN_DEPTH - 1U)
        {
          const uint8_t b = static_cast<uint8_t>(ctx->ok_count & 0xFFU);
          auto q = ctx->port->GetReadQueue(in_isr);
          TEST_ASSERT(q.PushBatch(&b, 1U) == ErrorCode::OK);
          q.Publish();
        }
        ctx->cb_req = (*ctx->port)(RawData{&ctx->byte_buf, 1U}, ctx->cb, in_isr);
        TEST_ASSERT(ctx->cb_req.Ok());
        stale.Cancel(CancelReason::ABORTED, in_isr);
        stale.Cancel(CancelReason::TIMEOUT, !in_isr);
      },
      &cctx);
  const size_t heap_before = CurrentHeapBytes();
  const uint8_t b0 = 0x42U;
  auto q = chain_port.GetReadQueue(false);
  TEST_ASSERT(q.PushBatch(&b0, 1U) == ErrorCode::OK);
  q.Publish();
  TEST_ASSERT(chain_port(RawData{&cctx.byte_buf, 1U}, cctx.cb, false).Ok());
  TEST_ASSERT(cctx.ok_count == CHAIN_DEPTH - 1U && cctx.false_cancels == 0U &&
              AbsDiff(cctx.sp_9990, cctx.sp_10) == 0U);
  cctx.cb_req.Cancel(CancelReason::ABORTED, false);
  TEST_ASSERT(cctx.abort_count == 1U && cctx.false_cancels == 0U &&
              CurrentHeapBytes() == heap_before);
}

void TestMakeSyncReadAndTimeouts()
{
  static MockUART uart(128U, 2U, 64U);
  static auto dr16_inf = MakeSync(uart.Read);
  static auto dr16_read = MakeSync(uart.Read, 20ms), dr16_neg = MakeSync(uart.Read, -1ms),
              dr16_max = MakeSync(uart.Read, std::chrono::milliseconds(UINT32_MAX)),
              dr16_over =
                  MakeSync(uart.Read, std::chrono::milliseconds(int64_t{UINT32_MAX} + 1));

  uint8_t good[18], buf[18];
  EncodeDr16(good, 1024U, 1024U, 1024U, 1024U, 1U, 3U);
  Dr16Data parsed{};
  std::memset(buf, 0xEE, sizeof(buf));
  uart.PushRx(good, 18U, true);
  TEST_ASSERT(dr16_neg({buf, 18}) == ErrorCode::ARG_ERR &&
              dr16_max({buf, 18}) == ErrorCode::ARG_ERR &&
              dr16_over({buf, 18}) == ErrorCode::ARG_ERR);
  for (const auto bad : {-1ms, -5ms, std::chrono::milliseconds(UINT32_MAX)})
  {
    TEST_ASSERT(dr16_read.WithTimeout(bad, {buf, 18}) == ErrorCode::ARG_ERR &&
                dr16_inf.WithTimeout(bad, {buf, 18}) == ErrorCode::ARG_ERR);
  }
  TEST_ASSERT(uart.Read->Size() == 18U &&
              std::all_of(buf, buf + 18, [](uint8_t v) { return v == 0xEEU; }) &&
              dr16_read.WithTimeout(0ms, {buf, 18}) == ErrorCode::OK &&
              std::memcmp(buf, good, 18U) == 0 &&
              dr16_read.WithTimeout(0ms, {buf, 18}) == ErrorCode::TIMEOUT &&
              dr16_inf.WithTimeout(0ms, {buf, 18}) == ErrorCode::TIMEOUT);

  for (bool two_step : {false, true})
  {
    std::thread p(
        [&]()
        {
          std::this_thread::sleep_for(two_step ? 8ms : 3ms);
          uart.PushRx(good, 18U, true);
        });
    if (two_step)
    {
      TEST_ASSERT(dr16_read.WithTimeout(1ms, {buf, 18}) == ErrorCode::TIMEOUT &&
                  dr16_read({buf, 18}) == ErrorCode::OK);
    }
    else
    {
      TEST_ASSERT(dr16_inf({buf, 18}) == ErrorCode::OK && ParseDr16(buf, parsed));
    }
    p.join();
    TEST_ASSERT(std::memcmp(buf, good, 18U) == 0);
  }

  std::memset(buf, 0xA5, sizeof(buf));
  uart.PushRx(good, 17U, true);
  TEST_ASSERT(dr16_read.WithTimeout(5ms, {buf, 18}) == ErrorCode::TIMEOUT &&
              std::all_of(buf, buf + 18, [](uint8_t v) { return v == 0xA5U; }) &&
              uart.Read->Size() == 17U);
  uart.PushRx(good + 17U, 1U, true);
  TEST_ASSERT(dr16_read({buf, 18}) == ErrorCode::OK && std::memcmp(buf, good, 18U) == 0 &&
              ParseDr16(buf, parsed));

  uint32_t ok_count = 0U, tmo_count = 0U;
  for (uint32_t i = 0U; i < 64U; ++i)
  {
    uart.PushRx(good, 17U, true);
    const bool delay = (i % 2U) == 1U;
    std::thread p(
        [&]()
        {
          if (delay)
          {
            std::this_thread::sleep_for(2ms);
          }
          uart.PushRx(good + 17U, 1U, true);
        });
    const ErrorCode ec =
        delay ? dr16_read.WithTimeout(0ms, {buf, 18}) : dr16_read({buf, 18});
    p.join();
    if (ec == ErrorCode::OK)
    {
      ++ok_count;
      TEST_ASSERT(std::memcmp(buf, good, 18U) == 0 && ParseDr16(buf, parsed));
    }
    else
    {
      TEST_ASSERT(ec == ErrorCode::TIMEOUT && uart.Read->Size() >= 17U &&
                  dr16_read({buf, 18}) == ErrorCode::OK &&
                  std::memcmp(buf, good, 18U) == 0);
      ++tmo_count;
    }
  }
  TEST_ASSERT(ok_count > 0U && tmo_count > 0U && uart.Read->Size() == 0U);

  static auto wait_rx = MakeSync(uart.Read, 50ms);
  TEST_ASSERT(wait_rx.WithTimeout(5ms, {nullptr, 0}) == ErrorCode::TIMEOUT);
  uint32_t z_ok = 0U, z_tmo = 0U;
  for (uint32_t i = 0U; i < 64U; ++i)
  {
    const bool delay = (i % 2U) == 1U;
    const uint8_t b = static_cast<uint8_t>(i & 0xFFU);
    std::thread prod(
        [&]()
        {
          if (delay)
          {
            std::this_thread::sleep_for(2ms);
          }
          uart.PushRx(&b, 1U, true);
        });
    const ErrorCode ec =
        delay ? wait_rx.WithTimeout(0ms, {nullptr, 0}) : wait_rx({nullptr, 0});
    prod.join();
    TEST_ASSERT(ec != ErrorCode::BUSY);
    if (ec == ErrorCode::OK)
    {
      ++z_ok;
    }
    else
    {
      TEST_ASSERT(ec == ErrorCode::TIMEOUT && wait_rx({nullptr, 0}) == ErrorCode::OK);
      ++z_tmo;
    }
    uint8_t got = 0U;
    TEST_ASSERT(uart.Read->Size() == 1U && wait_rx({&got, 1}) == ErrorCode::OK &&
                got == b);
  }
  TEST_ASSERT(z_ok > 0U && z_tmo > 0U);
}

void TestMakeSyncWriteStreamAndPipe()
{
  static MockUART uart(64U, 4U, 64U);
  static auto write_inf = MakeSync(uart.Write);
  static auto write = MakeSync(uart.Write, 50ms);
  static Pipe pipe(64U);
  static auto pipe_read = MakeSync(pipe.GetReadPort(), 20ms);
  static auto pipe_write = MakeSync(pipe.GetWritePort());

  uart.tx_log.reserve(128U);
  uint8_t msg_a[8] = {'A', 'A', 'A', 'A', 'A', 'A', 'A', 'A'};
  uint8_t msg_b[8] = {'B', 'B', 'B', 'B', 'B', 'B', 'B', 'B'};
  uint8_t msg_c[8] = {'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C'};

  TEST_ASSERT(write.WithTimeout(-1ms, {msg_a, 8}) == ErrorCode::ARG_ERR &&
              write.WithTimeout(std::chrono::milliseconds(UINT32_MAX), {msg_a, 8}) ==
                  ErrorCode::ARG_ERR &&
              write_inf.WithTimeout(-1ms, {msg_a, 8}) == ErrorCode::ARG_ERR &&
              uart.Write->Size() == 0U);

  uart.use_scripted = true;
  uart.tx_front_idx.store(0U, std::memory_order_release);
  uart.scripted_fail[0] = ErrorCode::FAILED;
  uart.scripted_fail[1] = ErrorCode::OK;
  uart.scripted_fail[2] = ErrorCode::OK;
  uart.scripted_fail[3] = ErrorCode::FAILED;

  auto drain_until = [&](uint32_t target_idx)
  {
    return std::thread(
        [&, target_idx]()
        {
          std::this_thread::sleep_for(5ms);
          uart.hold_tx.store(0U, std::memory_order_release);
          while (uart.tx_front_idx.load(std::memory_order_acquire) < target_idx)
          {
            uart.DrainTxOnce(64U, true);
            std::this_thread::yield();
          }
        });
  };

  uart.hold_tx.store(1U, std::memory_order_release);
  TEST_ASSERT(write.WithTimeout(5ms, {msg_a, 8}) == ErrorCode::TIMEOUT &&
              uart.Write->Size() == 8U && write({nullptr, 0}) == ErrorCode::OK &&
              write_inf({nullptr, 0}) == ErrorCode::OK);
  {
    std::thread d = drain_until(2U);
    TEST_ASSERT(write({msg_b, 8}) == ErrorCode::OK);
    d.join();
  }
  TEST_ASSERT(uart.tx_log.size() == 8U &&
              std::memcmp(uart.tx_log.data(), msg_b, 8U) == 0);

  uart.hold_tx.store(1U, std::memory_order_release);
  TEST_ASSERT(write.WithTimeout(5ms, {msg_c, 8}) == ErrorCode::TIMEOUT);
  {
    std::thread d = drain_until(4U);
    TEST_ASSERT(write_inf({msg_a, 8}) == ErrorCode::FAILED);
    d.join();
  }
  TEST_ASSERT(uart.tx_log.size() == 16U &&
              std::memcmp(uart.tx_log.data() + 8U, msg_c, 8U) == 0);
  uart.use_scripted = false;

  uart.hold_tx.store(1U, std::memory_order_release);
  uint8_t big[40];
  std::memset(big, 0x7E, sizeof(big));
  TEST_ASSERT(write.WithTimeout(5ms, {big, 40}) == ErrorCode::TIMEOUT &&
              write({big, 40}) == ErrorCode::FULL);
  {
    std::thread d(
        [&]()
        {
          std::this_thread::sleep_for(3ms);
          uart.hold_tx.store(0U, std::memory_order_release);
          while (uart.Write->Size() > 0U)
          {
            uart.DrainTxOnce(64U, true);
            std::this_thread::yield();
          }
        });
    TEST_ASSERT(write({msg_b, 8}) == ErrorCode::OK);
    d.join();
  }
  const uint8_t sync_tx[4] = {'S', 'Y', 'N', 'C'}, p1[5] = {'H', 'E', 'L', 'L', 'O'};
  uint8_t sync_rx[4]{}, rbuf[5]{};
  TEST_ASSERT(pipe_write({sync_tx, 4}) == ErrorCode::OK &&
              pipe_read({sync_rx, 4}) == ErrorCode::OK &&
              std::memcmp(sync_rx, sync_tx, 4U) == 0);
  WritePort::Stream st(pipe.GetWritePort());
  st << ConstRawData{p1, 5U};
  TEST_ASSERT(pipe.GetReadPort().Size() == 5U && pipe_read({rbuf, 5}) == ErrorCode::OK &&
              std::memcmp(rbuf, p1, 5U) == 0);
}

void TestZeroHeapAndAliases()
{
  static uint8_t rx_buf[16], tx_buf[16];
  static InlineSPI spi(RawData{rx_buf, sizeof(rx_buf)}, RawData{tx_buf, sizeof(tx_buf)});
  static StubGPIO cs;
  static InlineI2C i2c;
  static MockUART uart(32U, 4U, 32U);
  uart.tx = [](WritePort&, bool in_isr)
  {
    while (uart.DrainTxOnce(32U, in_isr) != 0U)
    {
    }
  };
  static Pipe pipe(64U);
  struct AliasHolder
  {
    SPIDevice spi_dev;
    I2CDevice i2c_dev;
    Sync<&SPIDevice::ReadAndWrite> spi_rw{MakeSync(spi_dev.ReadAndWrite)};
    SyncTimed<&SPIDevice::ReadAndWrite> spi_rw_timed{
        MakeSync(spi_dev.ReadAndWrite, 50ms)};
    SyncTimed<&SPIDevice::Lock> spi_lock{MakeSync(spi_dev.Lock, 50ms)};
    SyncTimed<&I2CDevice::MemWrite> i2c_mem_write{MakeSync(i2c_dev.MemWrite, 50ms)};
    SyncTimed<&I2CDevice::MemRead> i2c_mem_read{MakeSync(i2c_dev.MemRead, 50ms)};
    Sync<&UART::Read> uart_read;
    SyncTimed<&UART::Write> uart_write;
    SyncOf<ReadPort> pipe_read;
    SyncTimedOf<WritePort> pipe_write;
    AliasHolder(SPI& s, GPIO& g, I2C& i, UART& u, Pipe& p)
        : spi_dev(s.RegisterDevice(&g, false)),
          i2c_dev(i.RegisterDevice(0x0EU)),
          uart_read(MakeSync(u.Read)),
          uart_write(MakeSync(u.Write, 50ms)),
          pipe_read(MakeSync(p.GetReadPort())),
          pipe_write(MakeSync(p.GetWritePort(), 50ms))
    {
    }
  };
  static AliasHolder holder(spi, cs, i2c, uart, pipe);

  auto run_transient = [&](uint8_t byte)
  {
    uint8_t got = 0U, rx = 0U;
    {
      auto g = MakeSync(holder.spi_dev.Lock, 50ms)();
      TEST_ASSERT(g.Error() == ErrorCode::OK && g.GetLock() != nullptr);
    }
    TEST_ASSERT(MakeSync(pipe.GetWritePort(), 50ms)(ConstRawData{&byte, 1U}) ==
                    ErrorCode::OK &&
                MakeSync(pipe.GetReadPort(), 50ms)(RawData{&got, 1U}) == ErrorCode::OK &&
                got == byte &&
                MakeSync(holder.spi_dev.ReadAndWrite, 50ms)(
                    RawData{&rx, 1U}, ConstRawData{&byte, 1U}) == ErrorCode::OK &&
                rx == static_cast<uint8_t>(byte ^ spi.xor_key));
  };
  run_transient(0x5AU);
  const size_t heap_before = CurrentHeapBytes();
  for (uint32_t i = 0U; i < 2048U; ++i)
  {
    run_transient(static_cast<uint8_t>(i & 0xFFU));
  }
  TEST_ASSERT(CurrentHeapBytes() == heap_before);

  const uint8_t tx = 0x3CU;
  uint8_t rx = 0U, reg_val = 0U, uart_rx = 0U, pipe_rx = 0U;
  TEST_ASSERT(holder.spi_rw(RawData{&rx, 1U}, ConstRawData{&tx, 1U}) == ErrorCode::OK &&
              rx == static_cast<uint8_t>(tx ^ spi.xor_key));
  rx = 0U;
  TEST_ASSERT(holder.spi_rw_timed(RawData{&rx, 1U}, ConstRawData{&tx, 1U}) ==
                  ErrorCode::OK &&
              rx == static_cast<uint8_t>(tx ^ spi.xor_key));
  {
    auto guard_src = holder.spi_lock();
    auto guard = std::move(guard_src);
    TEST_ASSERT(guard_src.GetLock() == nullptr && guard.Error() == ErrorCode::OK &&
                guard.GetLock() != nullptr);
  }
  TEST_ASSERT(holder.i2c_mem_write(0x41U, ConstRawData{&tx, 1U}) == ErrorCode::OK &&
              holder.i2c_mem_read(0x41U, RawData{&reg_val, 1U}) == ErrorCode::OK &&
              reg_val == tx && holder.uart_write(ConstRawData{&tx, 1U}) == ErrorCode::OK);
  uart.PushRx(&tx, 1U);
  TEST_ASSERT(holder.uart_read(RawData{&uart_rx, 1U}) == ErrorCode::OK && uart_rx == tx &&
              holder.pipe_write(ConstRawData{&tx, 1U}) == ErrorCode::OK &&
              holder.pipe_read(RawData{&pipe_rx, 1U}) == ErrorCode::OK && pipe_rx == tx);
}
}  // namespace

void test_make_sync()
{
  TestUartFacadeAndChainGuard();
  TestMakeSyncReadAndTimeouts();
  TestMakeSyncWriteStreamAndPipe();
  TestZeroHeapAndAliases();
}
