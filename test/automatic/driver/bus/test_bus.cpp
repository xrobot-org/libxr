/**
 * @file test_bus.cpp
 * @brief 共享总线请求、排队取消、权限与重入 / Shared-bus admission, cancellation,
 * ownership and reentry.
 */
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <thread>
#include <vector>

#include "async_request.hpp"
#include "i2c.hpp"
#include "make_sync.hpp"
#include "spi.hpp"
#include "test_assert.hpp"

using namespace LibXR;
namespace
{
using namespace std::chrono_literals;

enum class DoneState : uint32_t
{
  READY = 0U,
  RUNNING = 1U,
  DONE = 2U,
  ERROR = 3U
};

struct AsyncStatus
{
  std::atomic<uint32_t> state{static_cast<uint32_t>(DoneState::READY)};
  std::atomic<unsigned> calls{0U};
  ErrorCode ec = ErrorCode::EMPTY;
  bool isr = false;

  void Reset()
  {
    state.store(static_cast<uint32_t>(DoneState::READY), std::memory_order_relaxed);
    calls.store(0U, std::memory_order_relaxed);
    ec = ErrorCode::EMPTY;
    isr = false;
  }

  void MarkRunning()
  {
    state.store(static_cast<uint32_t>(DoneState::RUNNING), std::memory_order_release);
  }

  DoneState State() const
  {
    return static_cast<DoneState>(state.load(std::memory_order_acquire));
  }

  Callback<ErrorCode> MakeCallback()
  {
    return Callback<ErrorCode>::Create(
        [](bool in_isr, AsyncStatus* s, ErrorCode result)
        {
          s->ec = result;
          s->isr = in_isr;
          s->calls.fetch_add(1U, std::memory_order_release);
          s->state.store(
              static_cast<uint32_t>(result == ErrorCode::OK ? DoneState::DONE
                                                            : DoneState::ERROR),
              std::memory_order_release);
        },
        this);
  }
};

struct LockStatus
{
  std::atomic<unsigned> calls{0U};
  ErrorCode ec = ErrorCode::EMPTY;
  BusLock* permission = nullptr;
  bool isr = false;

  void Reset()
  {
    calls.store(0U, std::memory_order_relaxed);
    ec = ErrorCode::EMPTY;
    permission = nullptr;
    isr = false;
  }

  Callback<ErrorCode, BusLock*> MakeCallback()
  {
    return Callback<ErrorCode, BusLock*>::Create(
        [](bool in_isr, LockStatus* s, ErrorCode result, BusLock* lock)
        {
          s->ec = result;
          s->permission = lock;
          s->isr = in_isr;
          s->calls.fetch_add(1U, std::memory_order_release);
        },
        this);
  }
};

struct FakeGPIO : GPIO
{
  bool value = true;
  std::vector<bool> edges;
  bool Read() override { return value; }
  void Write(bool v) override
  {
    value = v;
    edges.push_back(v);
  }
  ErrorCode EnableInterrupt() override { return ErrorCode::OK; }
  ErrorCode DisableInterrupt() override { return ErrorCode::OK; }
  ErrorCode SetConfig(Configuration) override { return ErrorCode::OK; }
};

struct FakeSPIStorage
{
  std::array<uint8_t, 64> rx_storage{}, tx_storage{};
};

struct FakeSPI : private FakeSPIStorage, public SPI
{
  explicit FakeSPI()
      : SPI({rx_storage.data(), rx_storage.size()},
            {tx_storage.data(), tx_storage.size()})
  {
  }
  FakeSPI(RawData rx_buf, RawData tx_buf) : SPI(rx_buf, tx_buf) {}
  Callback pending;
  RawData rx;
  ConstRawData tx;
  bool deferred = true;
  ErrorCode start_result = ErrorCode::OK;
  ErrorCode completion_result = ErrorCode::OK;
  std::atomic<unsigned> starts{0};
  unsigned depth = 0, max_depth = 0;
  std::vector<uint8_t> order;
  ErrorCode SetConfig(Configuration cfg) override
  {
    if (auto ec = ValidateConfig(cfg); ec != ErrorCode::OK)
    {
      return ec;
    }
    GetConfig() = cfg;
    return ErrorCode::OK;
  }
  uint32_t GetMaxBusSpeed() const override { return 64000000; }
  Prescaler GetMaxPrescaler() const override { return Prescaler::DIV_256; }
  ErrorCode ReadAndWrite(RawData r, ConstRawData t, Callback cb, bool isr) override
  {
    ++depth;
    if (depth > max_depth)
    {
      max_depth = depth;
    }
    if (start_result != ErrorCode::OK)
    {
      --depth;
      return start_result;
    }
    TEST_ASSERT(pending.Empty());
    rx = r;
    tx = t;
    pending = cb;
    order.push_back(t.size_ ? *static_cast<const uint8_t*>(t.addr_) : 0);
    starts.fetch_add(1, std::memory_order_release);
    if (!deferred)
    {
      Finish(completion_result, isr);
    }
    --depth;
    return ErrorCode::OK;
  }
  ErrorCode Transfer(bool second, size_t size, Callback cb, bool isr) override
  {
    auto r = GetRxBuffer(second);
    auto t = GetTxBuffer(second);
    TEST_ASSERT(size <= r.size_ && size <= t.size_);
    return ReadAndWrite({r.addr_, size}, {t.addr_, size}, cb, isr);
  }
  void Finish(ErrorCode ec = ErrorCode::OK, bool isr = true)
  {
    TEST_ASSERT(!pending.Empty());
    if (ec == ErrorCode::OK && rx.size_)
    {
      auto* out = static_cast<uint8_t*>(rx.addr_);
      for (size_t i = 0; i < rx.size_; ++i)
      {
        out[i] = i < tx.size_ ? static_cast<const uint8_t*>(tx.addr_)[i] : 0x5a;
      }
    }
    auto cb = pending;
    pending = {};
    rx = {};
    tx = {};
    cb.Run(isr, ec);
  }
};

struct FakeI2C : I2C
{
  uint16_t address = 0;
  std::vector<uint8_t> last_prefix, last_tx;
  unsigned kind = 0;
  unsigned calls = 0;
  bool deferred = false;
  Callback pending_cb;
  RawData pending_rx;
  bool has_pending = false;

  ErrorCode SetConfig(Configuration) override { return ErrorCode::OK; }
  ErrorCode Read(uint16_t a, RawData data, Callback cb, bool isr) override
  {
    ++calls;
    address = a;
    kind = 0;
    last_prefix.clear();
    last_tx.clear();
    if (data.size_ > 0 && !data.addr_)
    {
      return ErrorCode::ARG_ERR;
    }
    if (deferred)
    {
      pending_cb = cb;
      pending_rx = data;
      has_pending = true;
      return ErrorCode::OK;
    }
    if (data.size_ > 0)
    {
      std::memset(data.addr_, 0x61, data.size_);
    }
    cb.Run(isr, ErrorCode::OK);
    return ErrorCode::OK;
  }
  ErrorCode Write(uint16_t a, ConstRawData prefix, ConstRawData data, Callback cb,
                  bool isr) override
  {
    ++calls;
    address = a;
    kind = 1;
    if ((prefix.size_ > 0 && !prefix.addr_) || (data.size_ > 0 && !data.addr_))
    {
      return ErrorCode::ARG_ERR;
    }
    last_prefix.clear();
    last_tx.clear();
    if (prefix.size_ > 0)
    {
      const auto* p = static_cast<const uint8_t*>(prefix.addr_);
      last_prefix.assign(p, p + prefix.size_);
    }
    if (data.size_ > 0)
    {
      const auto* d = static_cast<const uint8_t*>(data.addr_);
      last_tx.assign(d, d + data.size_);
    }
    if (deferred)
    {
      pending_cb = cb;
      pending_rx = {};
      has_pending = true;
      return ErrorCode::OK;
    }
    cb.Run(isr, ErrorCode::OK);
    return ErrorCode::OK;
  }
  ErrorCode WriteRead(uint16_t a, ConstRawData write_data, RawData read_data, Callback cb,
                      bool isr) override
  {
    ++calls;
    address = a;
    kind = 2;
    if ((write_data.size_ > 0 && !write_data.addr_) ||
        (read_data.size_ > 0 && !read_data.addr_))
    {
      return ErrorCode::ARG_ERR;
    }
    last_prefix.clear();
    last_tx.clear();
    if (write_data.size_ > 0)
    {
      const auto* w = static_cast<const uint8_t*>(write_data.addr_);
      last_tx.assign(w, w + write_data.size_);
    }
    if (deferred)
    {
      pending_cb = cb;
      pending_rx = read_data;
      has_pending = true;
      return ErrorCode::OK;
    }
    if (read_data.size_ > 0)
    {
      std::memset(read_data.addr_, 0x62, read_data.size_);
    }
    cb.Run(isr, ErrorCode::OK);
    return ErrorCode::OK;
  }
  void Finish()
  {
    if (!has_pending)
    {
      return;
    }
    if (pending_rx.size_ > 0)
    {
      std::memset(pending_rx.addr_, 0x63, pending_rx.size_);
    }
    auto cb = pending_cb;
    pending_cb = {};
    pending_rx = {};
    has_pending = false;
    cb.Run(true, ErrorCode::OK);
  }
};

void TestRoundRobinAndReentry()
{
  FakeSPI bus;
  auto a = bus.RegisterDevice(), b = bus.RegisterDevice(), c = bus.RegisterDevice();
  uint8_t av = 1, bv = 2, cv = 3, rx = 0;
  AsyncStatus bs, cs;
  bs.MarkRunning();
  cs.MarkRunning();
  struct Context
  {
    SPIDevice* a = nullptr;
    uint8_t* tx = nullptr;
    uint8_t* rx = nullptr;
    Callback<ErrorCode> cb;
    unsigned calls = 0;
  } ctx{&a, &av, &rx, {}, 0};
  ctx.cb = Callback<ErrorCode>::Create(
      [](bool, Context* c, ErrorCode ec)
      {
        TEST_ASSERT(ec == ErrorCode::OK);
        if (++c->calls == 1)
        {
          TEST_ASSERT(c->a->ReadAndWrite(*c->rx, *c->tx, c->cb).Ok());
        }
      },
      &ctx);
  TEST_ASSERT(a.ReadAndWrite(rx, av, ctx.cb).Ok());
  TEST_ASSERT(a.ReadAndWrite(rx, av, ctx.cb).SubmitResult() == ErrorCode::BUSY);
  TEST_ASSERT(c.Write(cv, cs.MakeCallback()).Ok());
  TEST_ASSERT(b.Write(bv, bs.MakeCallback()).Ok());
  TEST_ASSERT(bs.State() == DoneState::RUNNING && cs.State() == DoneState::RUNNING);
  bus.Finish();
  bus.Finish();
  bus.Finish();
  bus.Finish();
  TEST_ASSERT((bus.order == std::vector<uint8_t>{1, 3, 2, 1}));
  TEST_ASSERT(ctx.calls == 2 && rx == 1 && bs.State() == DoneState::DONE &&
              cs.State() == DoneState::DONE);
}

void TestInlineAndErrors()
{
  FakeSPI bus;
  FakeGPIO gpio;
  auto dev = bus.RegisterDevice(&gpio);
  uint8_t data = 7;
  struct Context
  {
    SPIDevice* d = nullptr;
    uint8_t* data = nullptr;
    Callback<ErrorCode> cb;
    unsigned count = 0;
  } ctx{&dev, &data, {}, 0};
  ctx.cb = Callback<ErrorCode>::Create(
      [](bool, Context* c, ErrorCode ec)
      {
        TEST_ASSERT(ec == ErrorCode::OK);
        if (++c->count < 2000)
        {
          TEST_ASSERT(c->d->Write(*c->data, c->cb).Ok());
        }
      },
      &ctx);
  bus.deferred = false;
  TEST_ASSERT(dev.Write(data, ctx.cb).Ok());
  TEST_ASSERT(ctx.count == 2000 && bus.max_depth == 1 && gpio.value);

  AsyncStatus poll;
  auto poll_cb = poll.MakeCallback();
  bus.start_result = ErrorCode::FAILED;
  TEST_ASSERT(dev.Write(data, poll_cb).Ok());
  TEST_ASSERT(poll.State() == DoneState::ERROR && poll.ec == ErrorCode::FAILED &&
              gpio.value);

  poll.Reset();
  bus.start_result = ErrorCode::OK;
  bus.completion_result = ErrorCode::FAILED;
  TEST_ASSERT(dev.Write(data, poll_cb).Ok());
  TEST_ASSERT(poll.State() == DoneState::ERROR && poll.ec == ErrorCode::FAILED &&
              gpio.value);

  poll.Reset();
  bus.completion_result = ErrorCode::OK;
  TEST_ASSERT(dev.Write(data, poll_cb).Ok() && poll.State() == DoneState::DONE &&
              poll.ec == ErrorCode::OK);
}

void TestPendingTimeoutAndActiveWait()
{
  FakeSPI bus;
  auto a = bus.RegisterDevice(), b = bus.RegisterDevice();
  uint8_t x = 1, y = 2, rx = 0;
  TEST_ASSERT(a.Write(x).Ok());
  auto sync_write = MakeSync(b.Write, 2ms);
  TEST_ASSERT(sync_write(y) == ErrorCode::TIMEOUT);
  bus.Finish();
  TEST_ASSERT(bus.starts.load() == 1 && bus.pending.Empty());

  auto sync_rw = MakeSync(b.ReadAndWrite, 2ms);
  std::atomic<bool> returned{false};
  ErrorCode result = ErrorCode::FAILED;
  std::thread caller(
      [&]
      {
        result = sync_rw(rx, y);
        returned.store(true, std::memory_order_release);
      });
  while (bus.starts.load(std::memory_order_acquire) != 2)
  {
    std::this_thread::yield();
  }
  std::this_thread::sleep_for(10ms);
  TEST_ASSERT(!returned.load(std::memory_order_acquire));
  bus.Finish();
  caller.join();
  TEST_ASSERT(result == ErrorCode::OK && rx == 2);

  // P1-2 regression: ACTIVE transfer with a finite timeout that finishes with ABORTED
  // must return ABORTED (never rewritten to TIMEOUT).
  {
    auto sync_rw_abort = MakeSync(b.ReadAndWrite, 5ms);
    std::atomic<uint32_t> abort_returned{0U};
    ErrorCode abort_result = ErrorCode::FAILED;
    std::thread abort_caller(
        [&]
        {
          abort_result = sync_rw_abort(rx, y);
          abort_returned.store(1U, std::memory_order_release);
        });
    while (bus.starts.load(std::memory_order_acquire) != 3)
    {
      std::this_thread::yield();
    }
    std::this_thread::sleep_for(15ms);
    TEST_ASSERT(abort_returned.load(std::memory_order_acquire) == 0U);
    bus.Finish(ErrorCode::ABORTED);
    abort_caller.join();
    TEST_ASSERT(abort_result == ErrorCode::ABORTED);
  }

  // P1-1 regression: finite timeout budget is deducted across a submit-to-wait delay.
  // When submit takes longer than timeout_ms while peer A holds the bus, MakeSync must
  // withdraw immediately on 0 ms remaining budget so B never starts when A finishes
  // later.
  {
    struct DelayedPendingSubmitOp
    {
      using SyncArgs = OpInputs<ConstRawData>;
      SPIDevice* peer = nullptr;
      std::chrono::milliseconds submit_delay{0};
      std::atomic<uint32_t>* returning_flag = nullptr;

      AsyncRequest operator()(ConstRawData data, Callback<ErrorCode> cb,
                              bool in_isr = false) const
      {
        const AsyncRequest req = peer->Write(data, cb, nullptr, in_isr);
        std::this_thread::sleep_for(submit_delay);
        if (returning_flag != nullptr)
        {
          returning_flag->store(1U, std::memory_order_release);
        }
        return req;
      }
    };

    const unsigned starts_before = bus.starts.load(std::memory_order_acquire);
    TEST_ASSERT(a.Write(x).Ok());
    TEST_ASSERT(bus.starts.load(std::memory_order_acquire) == starts_before + 1U);

    constexpr auto TIMEOUT_BUDGET = 60ms;
    constexpr auto SUBMIT_DELAY = 80ms;
    constexpr auto PEER_RELEASE_DELAY = 35ms;
    std::atomic<uint32_t> returning{0U};
    DelayedPendingSubmitOp delayed_op{&b, SUBMIT_DELAY, &returning};
    auto sync_delayed = MakeSync(delayed_op, TIMEOUT_BUDGET);

    std::thread peer_finisher(
        [&]
        {
          while (returning.load(std::memory_order_acquire) == 0U)
          {
            std::this_thread::yield();
          }
          std::this_thread::sleep_for(PEER_RELEASE_DELAY);
          bus.Finish();
          // Regression guard: if B unexpectedly started, finish it so the test fails
          // cleanly on TEST_ASSERT instead of hanging forever.
          for (int i = 0; i < 20; ++i)
          {
            if (bus.starts.load(std::memory_order_acquire) > starts_before + 1U &&
                !bus.pending.Empty())
            {
              bus.Finish();
              break;
            }
            std::this_thread::sleep_for(1ms);
          }
        });

    const ErrorCode delayed_ec = sync_delayed(ConstRawData{&y, sizeof(y)});
    peer_finisher.join();
    TEST_ASSERT(delayed_ec == ErrorCode::TIMEOUT);
    TEST_ASSERT(bus.starts.load(std::memory_order_acquire) == starts_before + 1U);
    TEST_ASSERT(bus.pending.Empty());
  }
}

void TestLockMigrationAndSlots()
{
  FakeSPI bus;
  FakeGPIO gpio;
  auto a = bus.RegisterDevice(&gpio), b = bus.RegisterDevice(), c = bus.RegisterDevice();
  auto cfg = bus.GetConfig();
  cfg.double_buffer = true;
  TEST_ASSERT(bus.SetConfig(cfg) == ErrorCode::OK);
  LockStatus acquired;
  TEST_ASSERT(a.Lock(acquired.MakeCallback()).Ok() && acquired.ec == ErrorCode::OK &&
              acquired.permission != nullptr);
  BusLock* permission = acquired.permission;
  TEST_ASSERT(a.Lock(acquired.MakeCallback()).SubmitResult() == ErrorCode::BUSY);
  TEST_ASSERT(a.Select(nullptr) == ErrorCode::ARG_ERR);
  TEST_ASSERT(a.Deselect(nullptr) == ErrorCode::ARG_ERR);
  TEST_ASSERT(a.Select(permission) == ErrorCode::OK && !gpio.value);
  TEST_ASSERT(permission->Migrate(b) == ErrorCode::BUSY);
  TEST_ASSERT(a.Deselect(permission) == ErrorCode::OK && gpio.value);
  TEST_ASSERT(b.Select(permission) == ErrorCode::NOT_SUPPORT);
  TEST_ASSERT(b.Deselect(permission) == ErrorCode::NOT_SUPPORT);
  uint8_t value = 3;
  TEST_ASSERT(c.Write(value).Ok());
  TEST_ASSERT(permission->Migrate(c) == ErrorCode::BUSY);
  auto tx0 = bus.GetTxBuffer(false);
  auto tx1 = bus.GetTxBuffer(true);
  TEST_ASSERT(tx0.addr_ != tx1.addr_ && tx0.size_ == 32 && tx1.size_ == 32);
  *static_cast<uint8_t*>(tx0.addr_) = 11;
  TEST_ASSERT(a.Transfer(false, 1, {}, permission).Ok() && !gpio.value);
  *static_cast<uint8_t*>(tx1.addr_) = 22;
  TEST_ASSERT(permission->Migrate(b) == ErrorCode::BUSY);
  bus.Finish();
  TEST_ASSERT(gpio.value);
  TEST_ASSERT(*static_cast<uint8_t*>(bus.GetRxBuffer(false).addr_) == 11);
  TEST_ASSERT(a.Transfer(true, 1, {}, permission).Ok());
  bus.Finish();
  TEST_ASSERT(*static_cast<uint8_t*>(bus.GetRxBuffer(true).addr_) == 22);
  TEST_ASSERT(permission->Migrate(b) == ErrorCode::OK);
  TEST_ASSERT(a.Write(value, {}, permission).SubmitResult() == ErrorCode::ARG_ERR);
  TEST_ASSERT(b.Write(value, {}, permission).Ok());
  permission->Unlock(true);  // defer handoff until physical completion
  TEST_ASSERT(bus.order.size() == 3);
  bus.Finish();
  TEST_ASSERT(bus.order.size() == 4);
  bus.Finish();
  TEST_ASSERT(bus.pending.Empty());
  auto guard = MakeSync(a.Lock, 10ms)();
  TEST_ASSERT(guard.Error() == ErrorCode::OK);
  guard.Unlock();
}

void TestLockCallbackChain()
{
  FakeSPI bus;
  auto a = bus.RegisterDevice(), b = bus.RegisterDevice();
  uint8_t data = 1;
  struct Context
  {
    SPIDevice* a = nullptr;
    SPIDevice* b = nullptr;
    BusLock* lock = nullptr;
    Callback<ErrorCode> first;
    Callback<ErrorCode> last;
    uint8_t* data = nullptr;
    unsigned calls = 0;
  } ctx{&a, &b, nullptr, {}, {}, &data, 0};
  ctx.last = Callback<ErrorCode>::Create(
      [](bool isr, Context* c, ErrorCode ec)
      {
        TEST_ASSERT(ec == ErrorCode::OK);
        ++c->calls;
        c->lock->Unlock(isr);
      },
      &ctx);
  ctx.first = Callback<ErrorCode>::Create(
      [](bool isr, Context* c, ErrorCode ec)
      {
        TEST_ASSERT(ec == ErrorCode::OK);
        ++c->calls;
        TEST_ASSERT(c->lock->Migrate(*c->b) == ErrorCode::OK);
        TEST_ASSERT(c->b->Write(*c->data, c->last, c->lock, isr).Ok());
      },
      &ctx);
  auto acquired = Callback<ErrorCode, BusLock*>::Create(
      [](bool isr, Context* c, ErrorCode ec, BusLock* lock)
      {
        TEST_ASSERT(ec == ErrorCode::OK && lock != nullptr);
        c->lock = lock;
        TEST_ASSERT(c->a->Write(*c->data, c->first, lock, isr).Ok());
      },
      &ctx);
  TEST_ASSERT(a.Lock(acquired, true).Ok());
  bus.Finish();
  bus.Finish();
  TEST_ASSERT(ctx.calls == 2);
  auto guard = MakeSync(b.Lock, 10ms)();
  TEST_ASSERT(guard.Error() == ErrorCode::OK);
}

void TestLockedOrdinaryRequestTimeout()
{
  FakeSPI bus;
  auto a = bus.RegisterDevice();
  auto guard = MakeSync(a.Lock, 10ms)();
  TEST_ASSERT(guard.Error() == ErrorCode::OK);
  uint8_t data = 0;
  // Same anchor without permission remains ordinary work; it must still be cancelable.
  TEST_ASSERT(MakeSync(a.Write, 1ms)(data) == ErrorCode::TIMEOUT);
  TEST_ASSERT(bus.starts.load() == 0);
}

void TestI2CAddressAndMemory()
{
  FakeI2C bus;
  auto a = bus.RegisterDevice(0x68), b = bus.RegisterDevice(0x1e);
  auto a_read = MakeSync(a.Read, 10ms);
  auto a_write = MakeSync(a.Write, 10ms);
  auto a_write_read = MakeSync(a.WriteRead, 10ms);
  auto a_mem_read = MakeSync(a.MemRead, 10ms);
  auto a_mem_write = MakeSync(a.MemWrite, 10ms);
  auto b_write = MakeSync(b.Write, 10ms);
  auto b_write_read = MakeSync(b.WriteRead, 10ms);
  auto b_mem_read = MakeSync(b.MemRead, 10ms);

  uint8_t data[4]{0xAA, 0xBB, 0xCC, 0xDD};
  uint8_t tx_cmd[3]{0x9F, 0x01, 0x02};
  TEST_ASSERT(a_read(data) == ErrorCode::OK && bus.address == 0x68 && data[0] == 0x61);
  TEST_ASSERT(b_write(ConstRawData{tx_cmd, sizeof(tx_cmd)}) == ErrorCode::OK &&
              bus.kind == 1 && bus.last_prefix.empty() &&
              (bus.last_tx == std::vector<uint8_t>{0x9F, 0x01, 0x02}));
  TEST_ASSERT(b_write_read(ConstRawData{tx_cmd, sizeof(tx_cmd)}, data) == ErrorCode::OK &&
              bus.kind == 2 && bus.address == 0x1e && data[0] == 0x62 &&
              (bus.last_tx == std::vector<uint8_t>{0x9F, 0x01, 0x02}));
  TEST_ASSERT(b_mem_read(0x1234, data, I2C::MemAddrLength::BYTE_16) == ErrorCode::OK);
  TEST_ASSERT(bus.address == 0x1e && bus.kind == 2 &&
              (bus.last_tx == std::vector<uint8_t>{0x12, 0x34}));
  TEST_ASSERT(a_mem_write(0x23, ConstRawData{data, 2}) == ErrorCode::OK &&
              bus.kind == 1 && (bus.last_prefix == std::vector<uint8_t>{0x23}) &&
              (bus.last_tx == std::vector<uint8_t>{0x62, 0x62}));
  TEST_ASSERT(a_mem_read(0x0100, data, I2C::MemAddrLength::BYTE_8) == ErrorCode::ARG_ERR);
  TEST_ASSERT(a_mem_write(0x0100, ConstRawData{data, 2}, I2C::MemAddrLength::BYTE_8) ==
              ErrorCode::ARG_ERR);

  // Verify deferred async lifetime: node mem_addr_buf_ stays valid until ISR Finish(),
  // and concurrent reuse on the same I2CDevice returns BUSY without overwriting it.
  bus.deferred = true;
  AsyncStatus async_status;
  async_status.MarkRunning();
  TEST_ASSERT(
      a.MemRead(0xAB, data, async_status.MakeCallback(), I2C::MemAddrLength::BYTE_8)
          .Ok() &&
      async_status.State() == DoneState::RUNNING &&
      (bus.last_tx == std::vector<uint8_t>{0xAB}));
  TEST_ASSERT(a.MemWrite(0xCD, ConstRawData{tx_cmd, 1}).SubmitResult() ==
              ErrorCode::BUSY);
  bus.Finish();
  TEST_ASSERT(async_status.State() == DoneState::DONE && data[0] == 0x63 &&
              (bus.last_tx == std::vector<uint8_t>{0xAB}));

  // Verify I2C::WriteData convenience helper calls Write with empty prefix.
  AsyncStatus wd_status;
  wd_status.MarkRunning();
  TEST_ASSERT(bus.WriteData(0x42, ConstRawData{tx_cmd, 2}, wd_status.MakeCallback()) ==
                  ErrorCode::OK &&
              bus.has_pending && bus.last_prefix.empty() &&
              (bus.last_tx == std::vector<uint8_t>{0x9F, 0x01}));
  bus.Finish();
  TEST_ASSERT(wd_status.State() == DoneState::DONE);

  // Verify single-sided and zero-length WriteRead / Read / Write / MemWrite with nullptr.
  bus.deferred = false;
  const unsigned before_zero = bus.calls;
  TEST_ASSERT(a_read({nullptr, 0}) == ErrorCode::OK && bus.calls == before_zero);
  TEST_ASSERT(a_write({nullptr, 0}) == ErrorCode::OK && bus.calls == before_zero);
  TEST_ASSERT(a_write_read({nullptr, 0}, {nullptr, 0}) == ErrorCode::OK &&
              bus.calls == before_zero);
  TEST_ASSERT(a_write_read({nullptr, 0}, {data, 2}) == ErrorCode::OK &&
              bus.calls == before_zero + 1 && bus.kind == 0 && data[0] == 0x61);
  TEST_ASSERT(a_write_read({tx_cmd, 2}, {nullptr, 0}) == ErrorCode::OK &&
              bus.calls == before_zero + 2 && bus.kind == 1 &&
              (bus.last_tx == std::vector<uint8_t>{0x9F, 0x01}));
  TEST_ASSERT(a_mem_write(0x55, {nullptr, 0}) == ErrorCode::OK && bus.kind == 1 &&
              (bus.last_prefix == std::vector<uint8_t>{0x55}) && bus.last_tx.empty());
  TEST_ASSERT(a_mem_read(0x56, {nullptr, 0}) == ErrorCode::OK && bus.kind == 1 &&
              (bus.last_prefix == std::vector<uint8_t>{0x56}) && bus.last_tx.empty());
}

void TestConcurrentPublication()
{
  FakeSPI bus;
  bus.deferred = false;
  auto a = bus.RegisterDevice(), b = bus.RegisterDevice(), c = bus.RegisterDevice(),
       d = bus.RegisterDevice();
  std::array<SPIDevice*, 4> devices{&a, &b, &c, &d};
  std::array<std::thread, 4> threads;
  for (size_t i = 0; i < threads.size(); ++i)
  {
    threads[i] = std::thread(
        [&, i]
        {
          auto sync_rw = MakeSync(devices[i]->ReadAndWrite);
          uint8_t tx = static_cast<uint8_t>(i + 1), rx = 0;
          for (unsigned j = 0; j < 1000; ++j)
          {
            TEST_ASSERT(sync_rw(rx, tx) == ErrorCode::OK);
            TEST_ASSERT(rx == tx);
          }
        });
  }
  for (auto& t : threads)
  {
    t.join();
  }
  TEST_ASSERT(bus.starts.load() == 4000 && bus.max_depth == 1);
}

void TestLockAdmissionAndErrorHandoff()
{
  FakeSPI bus;
  FakeGPIO high_select;
  auto a = bus.RegisterDevice(&high_select, true);
  auto b = bus.RegisterDevice();
  auto c = bus.RegisterDevice();
  uint8_t data = 1;
  TEST_ASSERT(a.Write(data).Ok());
  TEST_ASSERT(high_select.value);
  auto busy = MakeSync(a.Lock, 0ms)();
  TEST_ASSERT(busy.Error() == ErrorCode::BUSY);
  auto timed_out = MakeSync(b.Lock, 0ms)();
  TEST_ASSERT(timed_out.Error() == ErrorCode::TIMEOUT);

  LockStatus ctx;
  TEST_ASSERT(c.Lock(ctx.MakeCallback()).Ok());
  TEST_ASSERT(c.Lock(ctx.MakeCallback()).SubmitResult() == ErrorCode::BUSY);
  bus.Finish(ErrorCode::FAILED, true);
  TEST_ASSERT(!high_select.value && ctx.calls.load() == 1U && ctx.ec == ErrorCode::OK &&
              ctx.permission != nullptr && ctx.isr);
  // Granting a lock frees its acquisition slot, but the bus remains reserved.
  TEST_ASSERT(a.Write(data).Ok());
  TEST_ASSERT(bus.pending.Empty());
  FakeSPI other_bus;
  auto other = other_bus.RegisterDevice();
  TEST_ASSERT(ctx.permission->Migrate(other) == ErrorCode::ARG_ERR);
  TEST_ASSERT(ctx.permission->Migrate(a) == ErrorCode::BUSY);
  TEST_ASSERT(ctx.permission->Migrate(b) == ErrorCode::OK);
  TEST_ASSERT(b.Write(data, {}, ctx.permission).Ok());
  bus.Finish(ErrorCode::FAILED);
  ctx.permission->Unlock(true);
  TEST_ASSERT(!bus.pending.Empty());
  bus.Finish();
  TEST_ASSERT(!high_select.value);
}

void TestAdmissionDoesNotTouchRejectedRequest()
{
  FakeSPI bus;
  auto a = bus.RegisterDevice();
  uint8_t data = 5;
  AsyncStatus first_status, rejected_status;
  first_status.MarkRunning();
  auto rejected_cb = rejected_status.MakeCallback();

  TEST_ASSERT(a.Write(data, first_status.MakeCallback()).Ok());
  auto busy_req = a.Write(data, rejected_cb);
  TEST_ASSERT(!busy_req.Ok() && busy_req.SubmitResult() == ErrorCode::BUSY);
  TEST_ASSERT(rejected_status.State() == DoneState::READY &&
              rejected_status.calls.load() == 0U);
  busy_req.Cancel();
  bus.Finish();
  TEST_ASSERT(first_status.State() == DoneState::DONE);

  auto arg_req = a.Read({nullptr, 1}, rejected_cb);
  TEST_ASSERT(!arg_req.Ok() && arg_req.SubmitResult() == ErrorCode::ARG_ERR);
  TEST_ASSERT(rejected_status.State() == DoneState::READY &&
              rejected_status.calls.load() == 0U);
  arg_req.Cancel();

  auto null_lock_req = a.Transfer(false, 1, rejected_cb, nullptr);
  TEST_ASSERT(!null_lock_req.Ok() && null_lock_req.SubmitResult() == ErrorCode::ARG_ERR);
  TEST_ASSERT(rejected_status.calls.load() == 0U);

  auto guard = MakeSync(a.Lock, 0ms)();
  TEST_ASSERT(guard.Error() == ErrorCode::OK);
  auto size_req = a.Transfer(false, 65, rejected_cb, guard.GetLock());
  TEST_ASSERT(!size_req.Ok() && size_req.SubmitResult() == ErrorCode::SIZE_ERR);
  TEST_ASSERT(rejected_status.State() == DoneState::READY &&
              rejected_status.calls.load() == 0U);
  guard.Unlock();

  bus.deferred = false;
  TEST_ASSERT(MakeSync(a.Write, 0ms)(data) == ErrorCode::OK);
}

void TestRawBufferAndManualSelect()
{
  FakeSPI bus;
  FakeGPIO cs;
  FakeGPIO other_cs;
  auto dev = bus.RegisterDevice(&cs);
  auto other = bus.RegisterDevice(&other_cs);
  auto guard = MakeSync(dev.Lock, 10ms)();
  TEST_ASSERT(guard.Error() == ErrorCode::OK);
  auto* lock = guard.GetLock();
  TEST_ASSERT(lock != nullptr);
  auto cfg = bus.GetConfig();
  cfg.double_buffer = true;
  TEST_ASSERT(bus.SetConfig(cfg) == ErrorCode::OK);
  auto tx = bus.GetTxBuffer(true);
  auto rx = bus.GetRxBuffer(true);
  static_cast<uint8_t*>(tx.addr_)[0] = 0xa7;
  unsigned calls = 0;
  auto cb = Callback<ErrorCode>::Create(
      [](bool, unsigned* calls, ErrorCode ec)
      {
        TEST_ASSERT(ec == ErrorCode::OK);
        ++*calls;
      },
      &calls);
  TEST_ASSERT(dev.Select(nullptr) == ErrorCode::ARG_ERR);
  TEST_ASSERT(dev.Deselect(nullptr) == ErrorCode::ARG_ERR);
  TEST_ASSERT(dev.Select(lock) == ErrorCode::OK && !cs.value);
  TEST_ASSERT(bus.Transfer(true, 1, cb, false) == ErrorCode::OK);
  bus.Finish();
  TEST_ASSERT(calls == 1 && !cs.value);  // Raw transfer never changes device CS.
  TEST_ASSERT(*static_cast<uint8_t*>(rx.addr_) == 0xa7);
  TEST_ASSERT(dev.Deselect(lock) == ErrorCode::OK && cs.value);

  // Managed multi-transfer manual CS: Write + Read keep CS continuously low.
  cs.edges.clear();
  uint8_t w = 0x55;
  uint8_t r = 0x00;
  AsyncStatus w_status, r_status;
  w_status.MarkRunning();
  r_status.MarkRunning();
  TEST_ASSERT(dev.Select(lock) == ErrorCode::OK && cs.edges.size() == 1 && !cs.value);
  TEST_ASSERT(dev.Write(w, w_status.MakeCallback(), lock).Ok() && cs.edges.size() == 1);
  TEST_ASSERT(dev.Select(lock) == ErrorCode::BUSY);
  TEST_ASSERT(dev.Deselect(lock) == ErrorCode::BUSY);
  TEST_ASSERT(lock->Migrate(other) == ErrorCode::BUSY);
  bus.Finish();
  TEST_ASSERT(w_status.State() == DoneState::DONE && cs.edges.size() == 1 && !cs.value);
  TEST_ASSERT(lock->Migrate(other) == ErrorCode::BUSY);
  TEST_ASSERT(dev.Read(r, r_status.MakeCallback(), lock).Ok() && cs.edges.size() == 1);
  bus.Finish();
  TEST_ASSERT(r_status.State() == DoneState::DONE && r == 0x5a && cs.edges.size() == 1 &&
              !cs.value);
  TEST_ASSERT(dev.Deselect(lock) == ErrorCode::OK && cs.edges.size() == 2 && cs.value);
  TEST_ASSERT((cs.edges == std::vector<bool>{false, true}));
  TEST_ASSERT(lock->Migrate(other) == ErrorCode::OK);
  guard.Unlock();

  // Auto-release CS on Unlock() while idle or with an active transfer in flight.
  auto g1 = MakeSync(dev.Lock, 10ms)();
  TEST_ASSERT(g1.Error() == ErrorCode::OK);
  TEST_ASSERT(dev.Select(g1.GetLock()) == ErrorCode::OK && !cs.value);
  g1.Unlock();
  TEST_ASSERT(cs.value);

  auto g2 = MakeSync(dev.Lock, 10ms)();
  TEST_ASSERT(g2.Error() == ErrorCode::OK);
  AsyncStatus active_status, other_status;
  active_status.MarkRunning();
  other_status.MarkRunning();
  uint8_t other_byte = 0x7e;
  other_cs.edges.clear();
  const unsigned base_starts = bus.starts.load(std::memory_order_acquire);
  TEST_ASSERT(dev.Select(g2.GetLock()) == ErrorCode::OK && !cs.value);
  TEST_ASSERT(dev.Write(w, active_status.MakeCallback(), g2.GetLock()).Ok());
  g2.Unlock();
  // Concurrent submission after Unlock() forces Service() while active transfer is
  // still in flight; CS must stay asserted until physical completion.
  TEST_ASSERT(other.Write(other_byte, other_status.MakeCallback()).Ok());
  TEST_ASSERT(bus.starts.load(std::memory_order_acquire) == base_starts + 1U &&
              !cs.value && other_cs.value);
  bus.Finish();  // Active dev finishes -> Unlock releases CS -> queued other runs.
  TEST_ASSERT(active_status.State() == DoneState::DONE && cs.value);
  TEST_ASSERT(bus.starts.load(std::memory_order_acquire) == base_starts + 2U &&
              !other_cs.value);
  bus.Finish();
  TEST_ASSERT(other_status.State() == DoneState::DONE && other_cs.value);
  // Out-of-contract negative check: verify stale BusLock* rejection once bus is free.
  TEST_ASSERT(dev.Select(lock) == ErrorCode::ARG_ERR);
}

void TestRepeatedCancelAndSlotReuse()
{
  FakeSPI bus;
  auto active = bus.RegisterDevice();
  auto pending = bus.RegisterDevice();
  uint8_t data = 1;
  auto sync_write = MakeSync(pending.Write, 0ms);
  TEST_ASSERT(active.Write(data).Ok());
  for (unsigned i = 0; i < 2000; ++i)
  {
    // Every call reuses the same wrapper and core; canceled requests must leave
    // neither a callback nor a permit capable of satisfying a future request.
    TEST_ASSERT(sync_write(data) == ErrorCode::TIMEOUT);
  }
  bus.Finish();
  TEST_ASSERT(bus.starts.load() == 1);
  bus.deferred = false;
  for (unsigned i = 0; i < 100; ++i)
  {
    TEST_ASSERT(sync_write(data) == ErrorCode::OK);
  }
}

void TestConcurrentLockScopes()
{
  FakeSPI bus;
  bus.deferred = false;
  auto a = bus.RegisterDevice(), b = bus.RegisterDevice();
  auto c = bus.RegisterDevice(), d = bus.RegisterDevice();
  std::array<SPIDevice*, 4> devices{&a, &b, &c, &d};
  std::array<std::thread, 4> threads;
  for (size_t i = 0; i < threads.size(); ++i)
  {
    threads[i] = std::thread(
        [&, i]
        {
          auto sync_lock = MakeSync(devices[i]->Lock);
          auto sync_rw = MakeSync(devices[i]->ReadAndWrite);
          uint8_t tx = static_cast<uint8_t>(i + 9), rx = 0;
          for (unsigned j = 0; j < 500; ++j)
          {
            auto guard = sync_lock();
            TEST_ASSERT(guard.Error() == ErrorCode::OK);
            TEST_ASSERT(sync_rw(rx, tx, guard.GetLock()) == ErrorCode::OK);
            TEST_ASSERT(rx == tx);
          }
        });
  }
  for (auto& thread : threads)
  {
    thread.join();
  }
  TEST_ASSERT(bus.starts.load() == 2000 && bus.max_depth == 1);
}

void TestMigrateLeavesOrdinarySourceRequestPending()
{
  FakeSPI bus;
  auto a = bus.RegisterDevice(), b = bus.RegisterDevice();
  auto guard = MakeSync(a.Lock, 10ms)();
  TEST_ASSERT(guard.Error() == ErrorCode::OK);
  uint8_t old_data = 1, owned_data = 2;
  AsyncStatus status;
  status.MarkRunning();
  TEST_ASSERT(a.Write(old_data, status.MakeCallback()).Ok());
  // Another caller's normal request may wait on the old anchor. It does not
  // prevent the holder moving to an idle target and must not be overwritten.
  TEST_ASSERT(guard.GetLock()->Migrate(b) == ErrorCode::OK);
  TEST_ASSERT(b.Write(owned_data, {}, guard.GetLock()).Ok());
  bus.Finish();
  TEST_ASSERT(status.State() == DoneState::RUNNING);
  guard.Unlock();
  bus.Finish();
  TEST_ASSERT(status.State() == DoneState::DONE && status.ec == ErrorCode::OK);
  TEST_ASSERT((bus.order == std::vector<uint8_t>{2, 1}));
}

void TestEmptyCallbackAndLockValidation()
{
  FakeSPI bus;
  FakeGPIO cs_a, cs_b;
  auto a = bus.RegisterDevice(&cs_a);
  auto b = bus.RegisterDevice(&cs_b);
  uint8_t tx = 0x33;

  // Empty lock callback must reject without claiming slot or starting bus.
  TEST_ASSERT(a.Lock({}).SubmitResult() == ErrorCode::ARG_ERR);
  TEST_ASSERT(bus.starts.load() == 0 && cs_a.value);

  // Empty transfer callback runs full transfer, restores CS, releases slot, advances RR.
  AsyncStatus b_status;
  b_status.MarkRunning();
  TEST_ASSERT(a.Write(tx).Ok());
  TEST_ASSERT(!cs_a.value && bus.starts.load() == 1);
  TEST_ASSERT(b.Write(tx, b_status.MakeCallback()).Ok());
  bus.Finish();
  TEST_ASSERT(cs_a.value && !cs_b.value && bus.starts.load() == 2);
  bus.Finish();
  TEST_ASSERT(cs_b.value && b_status.State() == DoneState::DONE);

  // Reusing device after empty-callback request succeeds cleanly.
  TEST_ASSERT(a.Write(tx).Ok());
  bus.Finish();
  TEST_ASSERT(cs_a.value && bus.starts.load() == 3);
}

void TestAsyncRequestCancelPending()
{
  FakeSPI bus;
  FakeGPIO cs_a, cs_b;
  auto a = bus.RegisterDevice(&cs_a);
  auto b = bus.RegisterDevice(&cs_b);
  auto c = bus.RegisterDevice();
  uint8_t tx_a = 0x11, tx_b = 0x22;

  // Default receipt is inert EMPTY; Cancel() is a safe no-op.
  AsyncRequest empty_req{};
  TEST_ASSERT(!empty_req.Ok() && empty_req.SubmitResult() == ErrorCode::EMPTY);
  empty_req.Cancel(CancelReason::ABORTED);
  empty_req.Cancel(CancelReason::TIMEOUT, true);

  // Start an active request on a; cancelling an ACTIVE request must be a no-op.
  AsyncStatus st_a;
  st_a.MarkRunning();
  auto req_a = a.Write(tx_a, st_a.MakeCallback());
  TEST_ASSERT(req_a.Ok() && bus.starts.load() == 1 && !cs_a.value);
  req_a.Cancel(CancelReason::ABORTED);
  req_a.Cancel(CancelReason::TIMEOUT, true);
  TEST_ASSERT(st_a.State() == DoneState::RUNNING && st_a.calls.load() == 0U);

  // Cancel PENDING transfer with ABORTED.
  AsyncStatus st_b;
  st_b.MarkRunning();
  auto req_b = b.Write(tx_b, st_b.MakeCallback());
  TEST_ASSERT(req_b.Ok() && bus.starts.load() == 1 && cs_b.value);
  req_b.Cancel(CancelReason::ABORTED);
  TEST_ASSERT(st_b.calls.load() == 1U && st_b.ec == ErrorCode::ABORTED && !st_b.isr &&
              cs_b.value);
  // Repeating cancel on an already-cancelled request must be a no-op.
  req_b.Cancel(CancelReason::TIMEOUT, true);
  TEST_ASSERT(st_b.calls.load() == 1U && st_b.ec == ErrorCode::ABORTED);

  // Slot b is immediately reusable; cancel PENDING transfer with TIMEOUT + in_isr.
  st_b.Reset();
  st_b.MarkRunning();
  auto req_b2 = b.Write(tx_b, st_b.MakeCallback());
  TEST_ASSERT(req_b2.Ok());
  req_b2.Cancel(CancelReason::TIMEOUT, true);
  TEST_ASSERT(st_b.calls.load() == 1U && st_b.ec == ErrorCode::TIMEOUT && st_b.isr &&
              cs_b.value);

  // Convenience overload Cancel(bool in_isr) defaults to ABORTED.
  st_b.Reset();
  st_b.MarkRunning();
  auto req_b3 = b.Write(tx_b, st_b.MakeCallback());
  TEST_ASSERT(req_b3.Ok());
  req_b3.Cancel(true);
  TEST_ASSERT(st_b.calls.load() == 1U && st_b.ec == ErrorCode::ABORTED && st_b.isr);

  // Cancel PENDING lock requests with ABORTED and TIMEOUT.
  LockStatus lk_c;
  auto lock_req1 = c.Lock(lk_c.MakeCallback());
  TEST_ASSERT(lock_req1.Ok());
  lock_req1.Cancel(CancelReason::TIMEOUT);
  TEST_ASSERT(lk_c.calls.load() == 1U && lk_c.ec == ErrorCode::TIMEOUT &&
              lk_c.permission == nullptr);

  lk_c.Reset();
  auto lock_req2 = c.Lock(lk_c.MakeCallback());
  TEST_ASSERT(lock_req2.Ok());
  lock_req2.Cancel(CancelReason::ABORTED, true);
  TEST_ASSERT(lk_c.calls.load() == 1U && lk_c.ec == ErrorCode::ABORTED &&
              lk_c.permission == nullptr && lk_c.isr);

  // Submit a third lock request and let a finish; c must receive the lock cleanly.
  lk_c.Reset();
  auto lock_req3 = c.Lock(lk_c.MakeCallback());
  TEST_ASSERT(lock_req3.Ok());
  bus.Finish();
  TEST_ASSERT(st_a.State() == DoneState::DONE && st_a.ec == ErrorCode::OK && cs_a.value);
  TEST_ASSERT(bus.starts.load() == 1);
  TEST_ASSERT(lk_c.calls.load() == 1U && lk_c.ec == ErrorCode::OK &&
              lk_c.permission != nullptr);
  lk_c.permission->Unlock();

  // Inline completion returns a receipt where Cancel() is a safe no-op.
  bus.deferred = false;
  AsyncStatus st_inline;
  auto inline_req = a.Write(tx_a, st_inline.MakeCallback());
  TEST_ASSERT(inline_req.Ok() && st_inline.calls.load() == 1U &&
              st_inline.ec == ErrorCode::OK);
  inline_req.Cancel(CancelReason::ABORTED);
  TEST_ASSERT(st_inline.calls.load() == 1U && st_inline.ec == ErrorCode::OK);
}

void TestStaleTicketNoCancelOfNewerRequest()
{
  FakeSPI bus;
  auto a = bus.RegisterDevice();
  auto b = bus.RegisterDevice();
  uint8_t tx_a = 1, tx1 = 2, tx2 = 3;

  // 1. Cancel-then-reuse: stale req1 must not cancel PENDING req2 on the same node.
  TEST_ASSERT(a.Write(tx_a).Ok());
  AsyncStatus st1, st2;
  st1.MarkRunning();
  auto req1 = b.Write(tx1, st1.MakeCallback());
  TEST_ASSERT(req1.Ok());
  req1.Cancel(CancelReason::ABORTED);
  TEST_ASSERT(st1.calls.load() == 1U && st1.ec == ErrorCode::ABORTED);

  st2.MarkRunning();
  auto req2 = b.Write(tx2, st2.MakeCallback());
  TEST_ASSERT(req2.Ok());
  req1.Cancel(CancelReason::TIMEOUT);
  TEST_ASSERT(st1.calls.load() == 1U);
  TEST_ASSERT(st2.calls.load() == 0U && st2.State() == DoneState::RUNNING);

  bus.Finish();  // a finishes, b req2 starts
  TEST_ASSERT(bus.starts.load() == 2);
  bus.Finish();  // b req2 finishes
  TEST_ASSERT(st2.calls.load() == 1U && st2.ec == ErrorCode::OK);

  // 2. Complete-then-reuse: stale completed req2 must not cancel newer PENDING req3.
  TEST_ASSERT(a.Write(tx_a).Ok());
  AsyncStatus st3;
  st3.MarkRunning();
  auto req3 = b.Write(tx2, st3.MakeCallback());
  TEST_ASSERT(req3.Ok());
  req2.Cancel(CancelReason::ABORTED);
  TEST_ASSERT(st2.calls.load() == 1U && st2.ec == ErrorCode::OK);
  TEST_ASSERT(st3.calls.load() == 0U && st3.State() == DoneState::RUNNING);
  bus.Finish();
  bus.Finish();
  TEST_ASSERT(st3.calls.load() == 1U && st3.ec == ErrorCode::OK);

  // 3. Cross-kind reuse (Lock -> Transfer) on same node: stale lock ticket is inert.
  TEST_ASSERT(a.Write(tx_a).Ok());
  LockStatus lk_st;
  auto stale_lock = b.Lock(lk_st.MakeCallback());
  TEST_ASSERT(stale_lock.Ok());
  stale_lock.Cancel(CancelReason::ABORTED);
  TEST_ASSERT(lk_st.calls.load() == 1U && lk_st.ec == ErrorCode::ABORTED);

  AsyncStatus st4;
  st4.MarkRunning();
  auto req4 = b.Write(tx1, st4.MakeCallback());
  TEST_ASSERT(req4.Ok());
  stale_lock.Cancel(CancelReason::TIMEOUT);
  TEST_ASSERT(lk_st.calls.load() == 1U && st4.calls.load() == 0U);
  bus.Finish();
  bus.Finish();
  TEST_ASSERT(st4.calls.load() == 1U && st4.ec == ErrorCode::OK);

  // 4. Repeated stale-ticket sweep: keep every older ticket and fire it after new submit.
  TEST_ASSERT(a.Write(tx_a).Ok());
  std::vector<AsyncRequest> stale_tickets;
  stale_tickets.reserve(64);
  for (unsigned i = 0; i < 64; ++i)
  {
    AsyncStatus prev_st;
    prev_st.MarkRunning();
    auto req = b.Write(tx1, prev_st.MakeCallback());
    TEST_ASSERT(req.Ok());
    for (const auto& old : stale_tickets)
    {
      old.Cancel(CancelReason::TIMEOUT);
    }
    TEST_ASSERT(prev_st.calls.load() == 0U && prev_st.State() == DoneState::RUNNING);
    req.Cancel(CancelReason::ABORTED);
    TEST_ASSERT(prev_st.calls.load() == 1U && prev_st.ec == ErrorCode::ABORTED);
    stale_tickets.push_back(req);
  }
  bus.Finish();
}

void TestInvalidTimeoutBeforeSubmit()
{
  const std::array<std::chrono::milliseconds, 4> invalid_timeouts{
      -1ms, -100ms, std::chrono::milliseconds{UINT32_MAX},
      std::chrono::milliseconds{static_cast<int64_t>(UINT32_MAX) + 1}};

  // SPI ops (default invalid policy + WithTimeout override) must fail before submit.
  FakeSPI spi_bus;
  FakeGPIO cs;
  auto spi_a = spi_bus.RegisterDevice(&cs);
  auto spi_b = spi_bus.RegisterDevice();
  uint8_t tx = 0x42, rx = 0;

  for (const auto bad : invalid_timeouts)
  {
    TEST_ASSERT(MakeSync(spi_a.Read, bad)(rx) == ErrorCode::ARG_ERR);
    TEST_ASSERT(MakeSync(spi_a.Write, bad)(tx) == ErrorCode::ARG_ERR);
    TEST_ASSERT(MakeSync(spi_a.ReadAndWrite, bad)(rx, tx) == ErrorCode::ARG_ERR);
    TEST_ASSERT(MakeSync(spi_a.Read).WithTimeout(bad, rx) == ErrorCode::ARG_ERR);
    TEST_ASSERT(MakeSync(spi_a.Write).WithTimeout(bad, tx) == ErrorCode::ARG_ERR);
    TEST_ASSERT(MakeSync(spi_a.ReadAndWrite).WithTimeout(bad, rx, tx) ==
                ErrorCode::ARG_ERR);
    TEST_ASSERT(MakeSync(spi_a.Transfer, bad)(false, 1) == ErrorCode::ARG_ERR);
    TEST_ASSERT(MakeSync(spi_a.Transfer).WithTimeout(bad, false, 1) ==
                ErrorCode::ARG_ERR);
    auto g1 = MakeSync(spi_a.Lock, bad)();
    TEST_ASSERT(g1.Error() == ErrorCode::ARG_ERR && g1.GetLock() == nullptr);
    auto g2 = MakeSync(spi_a.Lock).WithTimeout(bad);
    TEST_ASSERT(g2.Error() == ErrorCode::ARG_ERR && g2.GetLock() == nullptr);
  }
  TEST_ASSERT(spi_bus.starts.load() == 0 && cs.value);

  // Even when Transfer size is invalid (SIZE_ERR), invalid timeout rejects first.
  auto check_guard = MakeSync(spi_a.Lock, 0ms)();
  TEST_ASSERT(check_guard.Error() == ErrorCode::OK);
  TEST_ASSERT(MakeSync(spi_a.Transfer, -1ms)(false, 65, check_guard.GetLock()) ==
              ErrorCode::ARG_ERR);
  TEST_ASSERT(MakeSync(spi_a.Transfer)
                  .WithTimeout(std::chrono::milliseconds{UINT32_MAX}, false, 65,
                               check_guard.GetLock()) == ErrorCode::ARG_ERR);
  check_guard.Unlock();

  // Even while another device holds the bus, invalid timeout returns ARG_ERR (not
  // TIMEOUT).
  TEST_ASSERT(spi_b.Write(tx).Ok());
  TEST_ASSERT(MakeSync(spi_a.Write, -1ms)(tx) == ErrorCode::ARG_ERR);
  TEST_ASSERT(
      MakeSync(spi_a.Write).WithTimeout(std::chrono::milliseconds{UINT32_MAX}, tx) ==
      ErrorCode::ARG_ERR);
  TEST_ASSERT(MakeSync(spi_a.Lock, -1ms)().Error() == ErrorCode::ARG_ERR);
  // Valid 0ms timeout actually submits and reports TIMEOUT against the busy bus.
  TEST_ASSERT(MakeSync(spi_a.Write, 0ms)(tx) == ErrorCode::TIMEOUT);
  spi_bus.Finish();

  // Even when the same device slot is BUSY, invalid timeout returns ARG_ERR (not BUSY).
  TEST_ASSERT(spi_a.Write(tx).Ok());
  TEST_ASSERT(MakeSync(spi_a.Write, -1ms)(tx) == ErrorCode::ARG_ERR);
  TEST_ASSERT(
      MakeSync(spi_a.Lock).WithTimeout(std::chrono::milliseconds{UINT32_MAX}).Error() ==
      ErrorCode::ARG_ERR);
  spi_bus.Finish();

  // I2C ops (default invalid policy + WithTimeout override) must fail before submit.
  FakeI2C i2c_bus;
  auto i2c_dev = i2c_bus.RegisterDevice(0x68);
  uint8_t buf[2]{0x10, 0x20};
  for (const auto bad : invalid_timeouts)
  {
    TEST_ASSERT(MakeSync(i2c_dev.Read, bad)(buf) == ErrorCode::ARG_ERR);
    TEST_ASSERT(MakeSync(i2c_dev.Write, bad)(buf) == ErrorCode::ARG_ERR);
    TEST_ASSERT(MakeSync(i2c_dev.WriteRead, bad)(buf, buf) == ErrorCode::ARG_ERR);
    TEST_ASSERT(MakeSync(i2c_dev.MemRead, bad)(0x01, buf) == ErrorCode::ARG_ERR);
    TEST_ASSERT(MakeSync(i2c_dev.MemWrite, bad)(0x01, buf) == ErrorCode::ARG_ERR);
    TEST_ASSERT(MakeSync(i2c_dev.Read).WithTimeout(bad, buf) == ErrorCode::ARG_ERR);
    TEST_ASSERT(MakeSync(i2c_dev.Write).WithTimeout(bad, buf) == ErrorCode::ARG_ERR);
    TEST_ASSERT(MakeSync(i2c_dev.WriteRead).WithTimeout(bad, buf, buf) ==
                ErrorCode::ARG_ERR);
    TEST_ASSERT(MakeSync(i2c_dev.MemRead).WithTimeout(bad, 0x01, buf) ==
                ErrorCode::ARG_ERR);
    TEST_ASSERT(MakeSync(i2c_dev.MemWrite).WithTimeout(bad, 0x01, buf) ==
                ErrorCode::ARG_ERR);
  }
  TEST_ASSERT(i2c_bus.calls == 0);
}

void TestDoubleBufferConfigValidation()
{
  std::array<uint8_t, 65> odd_rx{};
  std::array<uint8_t, 64> even_tx{};
  FakeSPI odd_rx_spi({odd_rx.data(), odd_rx.size()}, {even_tx.data(), even_tx.size()});

  SPI::Configuration cfg{};
  cfg.double_buffer = false;
  TEST_ASSERT(odd_rx_spi.SetConfig(cfg) == ErrorCode::OK);

  cfg.double_buffer = true;
  TEST_ASSERT(odd_rx_spi.SetConfig(cfg) == ErrorCode::SIZE_ERR);
  TEST_ASSERT(!odd_rx_spi.IsDoubleBuffer());

  std::array<uint8_t, 64> even_rx{};
  std::array<uint8_t, 63> odd_tx{};
  FakeSPI odd_tx_spi({even_rx.data(), even_rx.size()}, {odd_tx.data(), odd_tx.size()});
  TEST_ASSERT(odd_tx_spi.SetConfig(cfg) == ErrorCode::SIZE_ERR);
  TEST_ASSERT(!odd_tx_spi.IsDoubleBuffer());

  FakeSPI even_spi({even_rx.data(), even_rx.size()}, {even_tx.data(), even_tx.size()});
  TEST_ASSERT(even_spi.SetConfig(cfg) == ErrorCode::OK);
  TEST_ASSERT(even_spi.IsDoubleBuffer());
}

void TestSameNodePendingAndConcurrentRegister()
{
  // 1. An ordinary unpermitted request queued on the same locked node must not block
  //    Deselect(lock) or Migrate(other); it executes only after Unlock().
  {
    FakeSPI bus;
    FakeGPIO cs_a, cs_b;
    auto a = bus.RegisterDevice(&cs_a);
    auto b = bus.RegisterDevice(&cs_b);
    auto guard = MakeSync(a.Lock, 10ms)();
    TEST_ASSERT(guard.Error() == ErrorCode::OK);
    auto* lock = guard.GetLock();
    TEST_ASSERT(a.Select(lock) == ErrorCode::OK && !cs_a.value);

    uint8_t ord_tx = 0x11;
    AsyncStatus ord_status;
    ord_status.MarkRunning();
    TEST_ASSERT(a.Write(ord_tx, ord_status.MakeCallback()).Ok());
    TEST_ASSERT(ord_status.State() == DoneState::RUNNING && !cs_a.value);
    TEST_ASSERT(a.Deselect(lock) == ErrorCode::OK && cs_a.value);
    TEST_ASSERT(lock->Migrate(b) == ErrorCode::OK);
    TEST_ASSERT(bus.starts.load(std::memory_order_acquire) == 0U);

    guard.Unlock();
    TEST_ASSERT(bus.starts.load(std::memory_order_acquire) == 1U && !cs_a.value);
    bus.Finish();
    TEST_ASSERT(ord_status.State() == DoneState::DONE && cs_a.value);
  }

  // 2. Sequential/concurrent RegisterDevice() while another device actively runs
  //    Service() must immediately make new handles submittable without list corruption.
  {
    FakeSPI bus;
    bus.deferred = false;
    auto a = bus.RegisterDevice();
    std::atomic<bool> stop{false};
    std::thread runner(
        [&]
        {
          uint8_t tx = 0x22;
          uint8_t rx = 0;
          while (!stop.load(std::memory_order_acquire))
          {
            (void)a.ReadAndWrite(rx, tx);
          }
        });

    std::vector<SPIDevice> created;
    created.reserve(64);
    for (int i = 0; i < 64; ++i)
    {
      created.push_back(bus.RegisterDevice());
      uint8_t tx = static_cast<uint8_t>(i + 1);
      uint8_t rx = 0;
      AsyncStatus st;
      st.MarkRunning();
      TEST_ASSERT(created.back().ReadAndWrite(rx, tx, st.MakeCallback()).Ok());
      while (st.State() == DoneState::RUNNING)
      {
        std::this_thread::yield();
      }
      TEST_ASSERT(st.State() == DoneState::DONE && rx == tx);
    }

    stop.store(true, std::memory_order_release);
    runner.join();
    TEST_ASSERT(bus.max_depth == 1U);
  }
}

struct MinDiv2SPI : FakeSPI
{
  Prescaler GetMinPrescaler() const override { return Prescaler::DIV_2; }
};

void TestSpiCalcPrescalerMinBound()
{
  FakeSPI div1_bus;
  TEST_ASSERT(div1_bus.GetMinPrescaler() == SPI::Prescaler::DIV_1);
  TEST_ASSERT(div1_bus.CalcPrescaler(100000000U, 50000000U, true) ==
              SPI::Prescaler::DIV_1);
  TEST_ASSERT(div1_bus.CalcPrescaler(64000000U, 0U, true) == SPI::Prescaler::DIV_1);

  MinDiv2SPI div2_bus;  // 64 MHz source -> max attainable bus clock is 32 MHz (DIV_2)
  TEST_ASSERT(div2_bus.CalcPrescaler(100000000U, 50000000U, true) ==
              SPI::Prescaler::DIV_2);
  TEST_ASSERT(div2_bus.CalcPrescaler(100000000U, 50000000U, false) ==
              SPI::Prescaler::DIV_2);
  TEST_ASSERT(div2_bus.CalcPrescaler(64000000U, 0U, true) == SPI::Prescaler::DIV_2);
  TEST_ASSERT(div2_bus.CalcPrescaler(64000000U, 0U, false) == SPI::Prescaler::DIV_256);
  TEST_ASSERT(div2_bus.CalcPrescaler(1000000U, 0U, true) == SPI::Prescaler::DIV_64);
  TEST_ASSERT(div2_bus.CalcPrescaler(100000U, 0U, true) == SPI::Prescaler::DIV_256);
}

void TestLockedPendingSubmitImmediateUnlock()
{
  // Note: LockFreeList uses head-insertion, so registering (b, a, blocker) puts the
  // scan order after blocker as a -> b.

  // 1. Async Lock callback: Select + Write + immediate Unlock while peer b is queued.
  {
    FakeSPI bus;
    FakeGPIO cs_a, cs_b;
    auto b = bus.RegisterDevice(&cs_b);
    auto a = bus.RegisterDevice(&cs_a);
    auto blocker = bus.RegisterDevice();
    cs_a.edges.clear();
    cs_b.edges.clear();

    uint8_t blk_tx = 0xFF, tx_a = 0x1A, tx_b = 0x2B;
    AsyncStatus st_a, st_b;
    st_a.MarkRunning();
    st_b.MarkRunning();

    struct Ctx
    {
      SPIDevice* a = nullptr;
      uint8_t* tx_a = nullptr;
      AsyncStatus* st_a = nullptr;
      bool granted = false;
    } ctx{&a, &tx_a, &st_a, false};

    TEST_ASSERT(blocker.Write(blk_tx).Ok());
    TEST_ASSERT(
        a
            .Lock(Callback<ErrorCode, BusLock*>::Create(
                [](bool in_isr, Ctx* c, ErrorCode ec, BusLock* lock)
                {
                  TEST_ASSERT(ec == ErrorCode::OK && lock != nullptr);
                  c->granted = true;
                  TEST_ASSERT(c->a->Select(lock) == ErrorCode::OK);
                  TEST_ASSERT(
                      c->a->Write(*c->tx_a, c->st_a->MakeCallback(), lock, in_isr).Ok());
                  lock->Unlock(in_isr);
                  TEST_ASSERT(c->a->Write(*c->tx_a, {}, lock, in_isr).SubmitResult() ==
                              ErrorCode::ARG_ERR);
                },
                &ctx))
            .Ok());
    TEST_ASSERT(b.Write(tx_b, st_b.MakeCallback()).Ok());

    bus.Finish();  // blocker finishes -> a lock callback runs -> a must drain before b.
    TEST_ASSERT(ctx.granted);
    TEST_ASSERT(bus.starts.load(std::memory_order_acquire) == 2U);
    TEST_ASSERT(bus.order.back() == tx_a);
    TEST_ASSERT(!cs_a.value && (cs_a.edges == std::vector<bool>{false}));
    TEST_ASSERT(cs_b.value && st_a.State() == DoneState::RUNNING &&
                st_b.State() == DoneState::RUNNING);

    bus.Finish();  // a finishes -> CS releases -> queued b immediately starts.
    TEST_ASSERT(st_a.State() == DoneState::DONE && st_a.ec == ErrorCode::OK);
    TEST_ASSERT(cs_a.value && (cs_a.edges == std::vector<bool>{false, true}));
    TEST_ASSERT(bus.starts.load(std::memory_order_acquire) == 3U);
    TEST_ASSERT(bus.order.back() == tx_b && !cs_b.value);

    bus.Finish();
    TEST_ASSERT(st_b.State() == DoneState::DONE && st_b.ec == ErrorCode::OK &&
                cs_b.value);
  }

  // 2. Shared-slot Transfer() under lock + immediate Unlock while peer b is queued.
  {
    FakeSPI bus;
    FakeGPIO cs_a, cs_b;
    auto b = bus.RegisterDevice(&cs_b);
    auto a = bus.RegisterDevice(&cs_a);
    auto blocker = bus.RegisterDevice();
    cs_a.edges.clear();
    cs_b.edges.clear();

    uint8_t blk_tx = 0xFE, tx_b = 0x5B;
    AsyncStatus st_a, st_b;
    st_a.MarkRunning();
    st_b.MarkRunning();

    struct Ctx
    {
      FakeSPI* bus = nullptr;
      SPIDevice* a = nullptr;
      AsyncStatus* st_a = nullptr;
      bool granted = false;
    } ctx{&bus, &a, &st_a, false};

    TEST_ASSERT(blocker.Write(blk_tx).Ok());
    TEST_ASSERT(a.Lock(Callback<ErrorCode, BusLock*>::Create(
                           [](bool in_isr, Ctx* c, ErrorCode ec, BusLock* lock)
                           {
                             TEST_ASSERT(ec == ErrorCode::OK && lock != nullptr);
                             c->granted = true;
                             auto tx0 = c->bus->GetTxBuffer(false);
                             *static_cast<uint8_t*>(tx0.addr_) = 0xA5;
                             TEST_ASSERT(c->a->Transfer(false, 1, c->st_a->MakeCallback(),
                                                        lock, in_isr)
                                             .Ok());
                             lock->Unlock(in_isr);
                           },
                           &ctx))
                    .Ok());
    TEST_ASSERT(b.Write(tx_b, st_b.MakeCallback()).Ok());

    bus.Finish();  // blocker finishes -> a shared-slot Transfer(0xA5) must run first.
    TEST_ASSERT(ctx.granted && bus.starts.load(std::memory_order_acquire) == 2U);
    TEST_ASSERT(bus.order.back() == 0xA5 && !cs_a.value && cs_b.value);

    bus.Finish();  // a finishes -> rx slot holds 0xA5, then b runs.
    TEST_ASSERT(st_a.State() == DoneState::DONE && cs_a.value);
    TEST_ASSERT(*static_cast<uint8_t*>(bus.GetRxBuffer(false).addr_) == 0xA5);
    TEST_ASSERT(bus.starts.load(std::memory_order_acquire) == 3U);
    TEST_ASSERT(bus.order.back() == tx_b && !cs_b.value);

    bus.Finish();
    TEST_ASSERT(st_b.State() == DoneState::DONE && cs_b.value);
  }

  // 3. Migrate(a -> c) + c.Select + c.Write + Unlock while ordinary a and b are queued.
  {
    FakeSPI bus;
    FakeGPIO cs_a, cs_b, cs_c;
    // Head-insertion order: blocker -> a -> b -> c -> (wrap) blocker.
    auto c = bus.RegisterDevice(&cs_c);
    auto b = bus.RegisterDevice(&cs_b);
    auto a = bus.RegisterDevice(&cs_a);
    auto blocker = bus.RegisterDevice();
    cs_a.edges.clear();
    cs_b.edges.clear();
    cs_c.edges.clear();

    uint8_t blk_tx = 0xFD, tx_a = 0x31, tx_b = 0x32, tx_c = 0x33;
    AsyncStatus st_a, st_b, st_c;
    st_a.MarkRunning();
    st_b.MarkRunning();
    st_c.MarkRunning();

    struct Ctx
    {
      SPIDevice* a = nullptr;
      SPIDevice* c = nullptr;
      uint8_t* tx_a = nullptr;
      uint8_t* tx_c = nullptr;
      AsyncStatus* st_a = nullptr;
      AsyncStatus* st_c = nullptr;
      bool granted = false;
    } ctx{&a, &c, &tx_a, &tx_c, &st_a, &st_c, false};

    TEST_ASSERT(blocker.Write(blk_tx).Ok());
    TEST_ASSERT(
        a
            .Lock(Callback<ErrorCode, BusLock*>::Create(
                [](bool in_isr, Ctx* c, ErrorCode ec, BusLock* lock)
                {
                  TEST_ASSERT(ec == ErrorCode::OK && lock != nullptr);
                  c->granted = true;
                  // Ordinary unowned request on source a does not block Migrate.
                  TEST_ASSERT(
                      c->a->Write(*c->tx_a, c->st_a->MakeCallback(), nullptr, in_isr)
                          .Ok());
                  TEST_ASSERT(lock->Migrate(*c->c) == ErrorCode::OK);
                  TEST_ASSERT(c->c->Select(lock) == ErrorCode::OK);
                  TEST_ASSERT(
                      c->c->Write(*c->tx_c, c->st_c->MakeCallback(), lock, in_isr).Ok());
                  lock->Unlock(in_isr);
                },
                &ctx))
            .Ok());
    TEST_ASSERT(b.Write(tx_b, st_b.MakeCallback()).Ok());

    bus.Finish();  // blocker finishes -> c drains first with CS held low.
    TEST_ASSERT(ctx.granted && bus.starts.load(std::memory_order_acquire) == 2U);
    TEST_ASSERT(bus.order.back() == tx_c && !cs_c.value);
    TEST_ASSERT(cs_a.value && cs_b.value);

    bus.Finish();  // c finishes -> CS releases -> cursor_ = c -> RR runs a then b.
    TEST_ASSERT(st_c.State() == DoneState::DONE && cs_c.value);
    TEST_ASSERT((cs_c.edges == std::vector<bool>{false, true}));
    TEST_ASSERT(bus.starts.load(std::memory_order_acquire) == 3U);
    TEST_ASSERT(bus.order.back() == tx_a && !cs_a.value);

    bus.Finish();  // a finishes -> b runs.
    TEST_ASSERT(st_a.State() == DoneState::DONE && cs_a.value);
    TEST_ASSERT(bus.starts.load(std::memory_order_acquire) == 4U);
    TEST_ASSERT(bus.order.back() == tx_b && !cs_b.value);

    bus.Finish();
    TEST_ASSERT(st_b.State() == DoneState::DONE && cs_b.value);
    TEST_ASSERT((bus.order == std::vector<uint8_t>{blk_tx, tx_c, tx_a, tx_b}));
  }

  // 4. Cancel() immediately after Select + permitted Write + Unlock inside Lock callback.
  {
    FakeSPI bus;
    FakeGPIO cs_a, cs_b;
    auto b = bus.RegisterDevice(&cs_b);
    auto a = bus.RegisterDevice(&cs_a);
    auto blocker = bus.RegisterDevice();
    cs_a.edges.clear();
    cs_b.edges.clear();

    uint8_t blk_tx = 0xFC, tx_a = 0x4A, tx_b = 0x4B;
    AsyncStatus st_a, st_b;
    st_a.MarkRunning();
    st_b.MarkRunning();

    struct Ctx
    {
      SPIDevice* a = nullptr;
      uint8_t* tx_a = nullptr;
      AsyncStatus* st_a = nullptr;
      bool granted = false;
    } ctx{&a, &tx_a, &st_a, false};

    TEST_ASSERT(blocker.Write(blk_tx).Ok());
    TEST_ASSERT(a.Lock(Callback<ErrorCode, BusLock*>::Create(
                           [](bool in_isr, Ctx* c, ErrorCode ec, BusLock* lock)
                           {
                             TEST_ASSERT(ec == ErrorCode::OK && lock != nullptr);
                             c->granted = true;
                             TEST_ASSERT(c->a->Select(lock) == ErrorCode::OK);
                             auto req = c->a->Write(*c->tx_a, c->st_a->MakeCallback(),
                                                    lock, in_isr);
                             TEST_ASSERT(req.Ok());
                             lock->Unlock(in_isr);
                             req.Cancel(CancelReason::ABORTED, in_isr);
                           },
                           &ctx))
                    .Ok());
    TEST_ASSERT(b.Write(tx_b, st_b.MakeCallback()).Ok());

    bus.Finish();  // blocker finishes -> a cancels -> CS released -> b starts directly.
    TEST_ASSERT(ctx.granted);
    TEST_ASSERT(st_a.calls.load(std::memory_order_acquire) == 1U &&
                st_a.ec == ErrorCode::ABORTED);
    TEST_ASSERT(cs_a.value && (cs_a.edges == std::vector<bool>{false, true}));
    TEST_ASSERT(bus.starts.load(std::memory_order_acquire) == 2U);
    TEST_ASSERT(bus.order.back() == tx_b && !cs_b.value);

    bus.Finish();
    TEST_ASSERT(st_b.State() == DoneState::DONE && cs_b.value);
    TEST_ASSERT((bus.order == std::vector<uint8_t>{blk_tx, tx_b}));
  }
}

}  // namespace

void test_bus()
{
  TestRoundRobinAndReentry();
  TestInlineAndErrors();
  TestPendingTimeoutAndActiveWait();
  TestLockMigrationAndSlots();
  TestLockCallbackChain();
  TestLockedOrdinaryRequestTimeout();
  TestI2CAddressAndMemory();
  TestConcurrentPublication();
  TestLockAdmissionAndErrorHandoff();
  TestAdmissionDoesNotTouchRejectedRequest();
  TestRawBufferAndManualSelect();
  TestRepeatedCancelAndSlotReuse();
  TestConcurrentLockScopes();
  TestMigrateLeavesOrdinarySourceRequestPending();
  TestEmptyCallbackAndLockValidation();
  TestAsyncRequestCancelPending();
  TestStaleTicketNoCancelOfNewerRequest();
  TestInvalidTimeoutBeforeSubmit();
  TestDoubleBufferConfigValidation();
  TestSameNodePendingAndConcurrentRegister();
  TestSpiCalcPrescalerMinBound();
  TestLockedPendingSubmitImmediateUnlock();
}
