/**
 * @file test_bus.cpp
 * @brief 共享总线请求、排队取消、权限与重入 / Shared-bus admission, cancellation,
 * ownership and reentry.
 */
#include <array>
#include <atomic>
#include <chrono>
#include <cstring>
#include <mutex>
#include <semaphore>
#include <thread>
#include <vector>

#include "i2c.hpp"
#include "spi.hpp"
#include "test_assert.hpp"

using namespace LibXR;
namespace
{
using namespace std::chrono_literals;
using Status = Operation<ErrorCode>::OperationPollingStatus;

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
  std::atomic<Status> bs{Status::READY}, cs{Status::READY};
  WriteOperation bop(bs), cop(cs);
  struct Context
  {
    SPIDevice* a;
    uint8_t* tx;
    uint8_t* rx;
    WriteOperation* op;
    unsigned calls = 0;
  } ctx{&a, &av, &rx, nullptr};
  auto cb = Callback<ErrorCode>::Create(
      [](bool, Context* c, ErrorCode ec)
      {
        TEST_ASSERT(ec == ErrorCode::OK);
        if (++c->calls == 1)
        {
          TEST_ASSERT(c->a->ReadAndWrite(*c->rx, *c->tx, *c->op) == ErrorCode::OK);
        }
      },
      &ctx);
  WriteOperation aop(cb);
  ctx.op = &aop;
  TEST_ASSERT(a.ReadAndWrite(rx, av, aop) == ErrorCode::OK);
  TEST_ASSERT(a.ReadAndWrite(rx, av, aop) == ErrorCode::BUSY);
  TEST_ASSERT(c.Write(cv, cop) == ErrorCode::OK);
  TEST_ASSERT(b.Write(bv, bop) == ErrorCode::OK);
  TEST_ASSERT(bs.load() == Status::RUNNING && cs.load() == Status::RUNNING);
  bus.Finish();
  bus.Finish();
  bus.Finish();
  bus.Finish();
  TEST_ASSERT((bus.order == std::vector<uint8_t>{1, 3, 2, 1}));
  TEST_ASSERT(ctx.calls == 2 && rx == 1 && bs.load() == Status::DONE &&
              cs.load() == Status::DONE);
}

void TestInlineAndErrors()
{
  FakeSPI bus;
  FakeGPIO gpio;
  auto dev = bus.RegisterDevice(&gpio);
  uint8_t data = 7;
  struct Context
  {
    SPIDevice* d;
    uint8_t* data;
    WriteOperation* op;
    unsigned count = 0;
  } ctx{&dev, &data, nullptr};
  auto cb = Callback<ErrorCode>::Create(
      [](bool, Context* c, ErrorCode ec)
      {
        TEST_ASSERT(ec == ErrorCode::OK);
        if (++c->count < 2000)
        {
          TEST_ASSERT(c->d->Write(*c->data, *c->op) == ErrorCode::OK);
        }
      },
      &ctx);
  WriteOperation op(cb);
  ctx.op = &op;
  bus.deferred = false;
  TEST_ASSERT(dev.Write(data, op) == ErrorCode::OK);
  TEST_ASSERT(ctx.count == 2000 && bus.max_depth == 1 && gpio.value);
  bus.start_result = ErrorCode::FAILED;
  std::atomic<Status> ps{Status::READY};
  WriteOperation poll(ps);
  TEST_ASSERT(dev.Write(data, poll) == ErrorCode::OK);
  TEST_ASSERT(ps.load() == Status::ERROR && gpio.value);
  bus.start_result = ErrorCode::OK;
  bus.completion_result = ErrorCode::FAILED;
  TEST_ASSERT(dev.Write(data, poll) == ErrorCode::OK);
  TEST_ASSERT(ps.load() == Status::ERROR && gpio.value);
  bus.completion_result = ErrorCode::OK;
  TEST_ASSERT(dev.Write(data, poll) == ErrorCode::OK && ps.load() == Status::DONE);
}

void TestPendingTimeoutAndActiveWait()
{
  FakeSPI bus;
  auto a = bus.RegisterDevice(), b = bus.RegisterDevice();
  uint8_t x = 1, y = 2, rx = 0;
  WriteOperation none;
  TEST_ASSERT(a.Write(x, none) == ErrorCode::OK);
  Semaphore sem;
  WriteOperation block(sem, 2);
  TEST_ASSERT(b.Write(y, block) == ErrorCode::TIMEOUT);
  TEST_ASSERT(sem.Value() == 0);
  bus.Finish();
  TEST_ASSERT(bus.starts.load() == 1 && bus.pending.Empty());

  std::atomic<bool> returned{false};
  ErrorCode result = ErrorCode::FAILED;
  std::thread caller(
      [&]
      {
        result = b.ReadAndWrite(rx, y, block);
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
  TEST_ASSERT(result == ErrorCode::OK && rx == 2 && sem.Value() == 0);
  TEST_ASSERT(b.Read(rx, block, nullptr, true) == ErrorCode::ARG_ERR);
}

void TestLockMigrationAndSlots()
{
  FakeSPI bus;
  FakeGPIO gpio;
  auto a = bus.RegisterDevice(&gpio), b = bus.RegisterDevice(), c = bus.RegisterDevice();
  auto cfg = bus.GetConfig();
  cfg.double_buffer = true;
  TEST_ASSERT(bus.SetConfig(cfg) == ErrorCode::OK);
  BusLock* permission = nullptr;
  auto acquired = Callback<BusLock&>::Create(
      [](bool, BusLock** out, BusLock& lock) { *out = &lock; }, &permission);
  TEST_ASSERT(a.Lock(acquired) == ErrorCode::OK && permission);
  TEST_ASSERT(a.Lock(acquired) == ErrorCode::BUSY);
  TEST_ASSERT(a.Select(nullptr) == ErrorCode::ARG_ERR);
  TEST_ASSERT(a.Deselect(nullptr) == ErrorCode::ARG_ERR);
  TEST_ASSERT(a.Select(permission) == ErrorCode::OK && !gpio.value);
  TEST_ASSERT(permission->Migrate(b) == ErrorCode::BUSY);
  TEST_ASSERT(a.Deselect(permission) == ErrorCode::OK && gpio.value);
  TEST_ASSERT(b.Select(permission) == ErrorCode::NOT_SUPPORT);
  TEST_ASSERT(b.Deselect(permission) == ErrorCode::NOT_SUPPORT);
  uint8_t value = 3;
  WriteOperation none;
  TEST_ASSERT(c.Write(value, none) == ErrorCode::OK);
  TEST_ASSERT(permission->Migrate(c) == ErrorCode::BUSY);
  auto tx0 = bus.GetTxBuffer(false);
  auto tx1 = bus.GetTxBuffer(true);
  TEST_ASSERT(tx0.addr_ != tx1.addr_ && tx0.size_ == 32 && tx1.size_ == 32);
  *static_cast<uint8_t*>(tx0.addr_) = 11;
  TEST_ASSERT(a.Transfer(false, 1, none, permission) == ErrorCode::OK && !gpio.value);
  *static_cast<uint8_t*>(tx1.addr_) = 22;
  TEST_ASSERT(permission->Migrate(b) == ErrorCode::BUSY);
  bus.Finish();
  TEST_ASSERT(gpio.value);
  TEST_ASSERT(*static_cast<uint8_t*>(bus.GetRxBuffer(false).addr_) == 11);
  TEST_ASSERT(a.Transfer(true, 1, none, permission) == ErrorCode::OK);
  bus.Finish();
  TEST_ASSERT(*static_cast<uint8_t*>(bus.GetRxBuffer(true).addr_) == 22);
  TEST_ASSERT(permission->Migrate(b) == ErrorCode::OK);
  TEST_ASSERT(a.Write(value, none, permission) == ErrorCode::ARG_ERR);
  TEST_ASSERT(b.Write(value, none, permission) == ErrorCode::OK);
  permission->Unlock(true);  // defer handoff until physical completion
  TEST_ASSERT(bus.order.size() == 3);
  bus.Finish();
  TEST_ASSERT(bus.order.size() == 4);
  bus.Finish();
  TEST_ASSERT(bus.pending.Empty());
  auto guard = a.Lock(10);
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
    SPIDevice* a;
    SPIDevice* b;
    BusLock* lock = nullptr;
    WriteOperation* first;
    WriteOperation* last;
    uint8_t* data;
    unsigned calls = 0;
  } ctx{&a, &b, nullptr, nullptr, nullptr, &data};
  auto last = Callback<ErrorCode>::Create(
      [](bool isr, Context* c, ErrorCode ec)
      {
        TEST_ASSERT(ec == ErrorCode::OK);
        ++c->calls;
        c->lock->Unlock(isr);
      },
      &ctx);
  auto first = Callback<ErrorCode>::Create(
      [](bool isr, Context* c, ErrorCode ec)
      {
        TEST_ASSERT(ec == ErrorCode::OK);
        ++c->calls;
        TEST_ASSERT(c->lock->Migrate(*c->b) == ErrorCode::OK);
        TEST_ASSERT(c->b->Write(*c->data, *c->last, c->lock, isr) == ErrorCode::OK);
      },
      &ctx);
  WriteOperation op1(first), op2(last);
  ctx.first = &op1;
  ctx.last = &op2;
  auto acquired = Callback<BusLock&>::Create(
      [](bool isr, Context* c, BusLock& lock)
      {
        c->lock = &lock;
        TEST_ASSERT(c->a->Write(*c->data, *c->first, &lock, isr) == ErrorCode::OK);
      },
      &ctx);
  TEST_ASSERT(a.Lock(acquired, true) == ErrorCode::OK);
  bus.Finish();
  bus.Finish();
  TEST_ASSERT(ctx.calls == 2);
  auto guard = b.Lock(10);
  TEST_ASSERT(guard.Error() == ErrorCode::OK);
}

void TestLockedOrdinaryRequestTimeout()
{
  FakeSPI bus;
  auto a = bus.RegisterDevice();
  auto guard = a.Lock(10);
  TEST_ASSERT(guard.Error() == ErrorCode::OK);
  uint8_t data = 0;
  Semaphore sem;
  WriteOperation op(sem, 1);
  // Same anchor without permission remains ordinary work; it must still be cancelable.
  TEST_ASSERT(a.Write(data, op) == ErrorCode::TIMEOUT);
  TEST_ASSERT(bus.starts.load() == 0 && sem.Value() == 0);
}

void TestI2CAddressAndMemory()
{
  FakeI2C bus;
  auto a = bus.RegisterDevice(0x68), b = bus.RegisterDevice(0x1e);
  Semaphore sem;
  ReadOperation op(sem, 10);
  WriteOperation wop(sem, 10);
  uint8_t data[4]{0xAA, 0xBB, 0xCC, 0xDD};
  uint8_t tx_cmd[3]{0x9F, 0x01, 0x02};
  TEST_ASSERT(a.Read(data, op) == ErrorCode::OK && bus.address == 0x68 &&
              data[0] == 0x61);
  TEST_ASSERT(b.Write(ConstRawData{tx_cmd, sizeof(tx_cmd)}, wop) == ErrorCode::OK &&
              bus.kind == 1 && bus.last_prefix.empty() &&
              (bus.last_tx == std::vector<uint8_t>{0x9F, 0x01, 0x02}));
  TEST_ASSERT(b.WriteRead(ConstRawData{tx_cmd, sizeof(tx_cmd)}, data, op) ==
                  ErrorCode::OK &&
              bus.kind == 2 && bus.address == 0x1e && data[0] == 0x62 &&
              (bus.last_tx == std::vector<uint8_t>{0x9F, 0x01, 0x02}));
  TEST_ASSERT(b.MemRead(0x1234, data, op, I2C::MemAddrLength::BYTE_16) == ErrorCode::OK);
  TEST_ASSERT(bus.address == 0x1e && bus.kind == 2 &&
              (bus.last_tx == std::vector<uint8_t>{0x12, 0x34}));
  TEST_ASSERT(a.MemWrite(0x23, ConstRawData{data, 2}, wop) == ErrorCode::OK &&
              bus.kind == 1 && (bus.last_prefix == std::vector<uint8_t>{0x23}) &&
              (bus.last_tx == std::vector<uint8_t>{0x62, 0x62}));
  TEST_ASSERT(a.MemRead(0x0100, data, op, I2C::MemAddrLength::BYTE_8) ==
              ErrorCode::ARG_ERR);
  TEST_ASSERT(a.MemWrite(0x0100, ConstRawData{data, 2}, wop,
                         I2C::MemAddrLength::BYTE_8) == ErrorCode::ARG_ERR);

  // Verify deferred async lifetime: node mem_addr_buf_ stays valid until ISR Finish(),
  // and concurrent reuse on the same I2CDevice returns BUSY without overwriting it.
  bus.deferred = true;
  std::atomic<Status> async_status{Status::READY};
  ReadOperation async_op(async_status);
  TEST_ASSERT(a.MemRead(0xAB, data, async_op, I2C::MemAddrLength::BYTE_8) ==
                  ErrorCode::OK &&
              async_status.load() == Status::RUNNING &&
              (bus.last_tx == std::vector<uint8_t>{0xAB}));
  TEST_ASSERT(a.MemWrite(0xCD, ConstRawData{tx_cmd, 1}, wop) == ErrorCode::BUSY);
  bus.Finish();
  TEST_ASSERT(async_status.load() == Status::DONE && data[0] == 0x63 &&
              (bus.last_tx == std::vector<uint8_t>{0xAB}));

  // Verify I2C::WriteData convenience helper calls Write with empty prefix.
  std::atomic<Status> wd_status{Status::READY};
  WriteOperation wd_op(wd_status);
  auto wd_cb = Callback<ErrorCode>::Create(
      [](bool, WriteOperation* o, ErrorCode ec) { o->UpdateStatus(false, ec); }, &wd_op);
  TEST_ASSERT(bus.WriteData(0x42, ConstRawData{tx_cmd, 2}, wd_cb) == ErrorCode::OK &&
              bus.has_pending && bus.last_prefix.empty() &&
              (bus.last_tx == std::vector<uint8_t>{0x9F, 0x01}));
  bus.Finish();
  TEST_ASSERT(wd_status.load() == Status::DONE);

  // Verify single-sided and zero-length WriteRead / Read / Write / MemWrite with nullptr.
  bus.deferred = false;
  const unsigned before_zero = bus.calls;
  TEST_ASSERT(a.Read({nullptr, 0}, op) == ErrorCode::OK && bus.calls == before_zero);
  TEST_ASSERT(a.Write({nullptr, 0}, wop) == ErrorCode::OK && bus.calls == before_zero);
  TEST_ASSERT(a.WriteRead({nullptr, 0}, {nullptr, 0}, op) == ErrorCode::OK &&
              bus.calls == before_zero);
  TEST_ASSERT(a.WriteRead({nullptr, 0}, {data, 2}, op) == ErrorCode::OK &&
              bus.calls == before_zero + 1 && bus.kind == 0 && data[0] == 0x61);
  TEST_ASSERT(a.WriteRead({tx_cmd, 2}, {nullptr, 0}, op) == ErrorCode::OK &&
              bus.calls == before_zero + 2 && bus.kind == 1 &&
              (bus.last_tx == std::vector<uint8_t>{0x9F, 0x01}));
  TEST_ASSERT(a.MemWrite(0x55, {nullptr, 0}, wop) == ErrorCode::OK && bus.kind == 1 &&
              (bus.last_prefix == std::vector<uint8_t>{0x55}) && bus.last_tx.empty());
  TEST_ASSERT(a.MemRead(0x56, {nullptr, 0}, op) == ErrorCode::OK && bus.kind == 1 &&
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
          Semaphore sem;
          ReadOperation block(sem, UINT32_MAX);
          uint8_t tx = static_cast<uint8_t>(i + 1), rx = 0;
          for (unsigned j = 0; j < 1000; ++j)
          {
            TEST_ASSERT(devices[i]->ReadAndWrite(rx, tx, block) == ErrorCode::OK);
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
  WriteOperation none;
  TEST_ASSERT(a.Write(data, none) == ErrorCode::OK);
  TEST_ASSERT(high_select.value);
  auto busy = a.Lock(0);
  TEST_ASSERT(busy.Error() == ErrorCode::BUSY);
  auto timed_out = b.Lock(0);
  TEST_ASSERT(timed_out.Error() == ErrorCode::TIMEOUT);

  struct Context
  {
    BusLock* permission = nullptr;
    unsigned calls = 0;
    bool isr = false;
  } ctx;
  auto acquired = Callback<BusLock&>::Create(
      [](bool in_isr, Context* c, BusLock& lock)
      {
        c->permission = &lock;
        ++c->calls;
        c->isr = in_isr;
      },
      &ctx);
  TEST_ASSERT(c.Lock(acquired) == ErrorCode::OK);
  TEST_ASSERT(c.Lock(acquired) == ErrorCode::BUSY);
  bus.Finish(ErrorCode::FAILED, true);
  TEST_ASSERT(!high_select.value && ctx.calls == 1 && ctx.isr);
  // Granting a lock frees its acquisition slot, but the bus remains reserved.
  TEST_ASSERT(a.Write(data, none) == ErrorCode::OK);
  TEST_ASSERT(bus.pending.Empty());
  FakeSPI other_bus;
  auto other = other_bus.RegisterDevice();
  TEST_ASSERT(ctx.permission->Migrate(other) == ErrorCode::ARG_ERR);
  TEST_ASSERT(ctx.permission->Migrate(a) == ErrorCode::BUSY);
  TEST_ASSERT(ctx.permission->Migrate(b) == ErrorCode::OK);
  TEST_ASSERT(b.Write(data, none, ctx.permission) == ErrorCode::OK);
  bus.Finish(ErrorCode::FAILED);
  ctx.permission->Unlock(true);
  TEST_ASSERT(!bus.pending.Empty());
  bus.Finish();
  TEST_ASSERT(!high_select.value);
}

void TestAdmissionDoesNotTouchRejectedOperation()
{
  FakeSPI bus;
  auto a = bus.RegisterDevice();
  uint8_t data = 5;
  std::atomic<Status> first_status{Status::READY}, rejected_status{Status::READY};
  WriteOperation first(first_status), rejected(rejected_status);
  TEST_ASSERT(a.Write(data, first) == ErrorCode::OK);
  TEST_ASSERT(a.Write(data, rejected) == ErrorCode::BUSY);
  TEST_ASSERT(rejected_status.load() == Status::READY);
  bus.Finish();
  TEST_ASSERT(first_status.load() == Status::DONE);
  TEST_ASSERT(a.Read({nullptr, 1}, rejected) == ErrorCode::ARG_ERR);
  TEST_ASSERT(rejected_status.load() == Status::READY);
  TEST_ASSERT(a.Transfer(false, 1, rejected, nullptr) == ErrorCode::ARG_ERR);
  auto guard = a.Lock(0);
  TEST_ASSERT(guard.Error() == ErrorCode::OK);
  TEST_ASSERT(a.Transfer(false, 65, rejected, guard.GetLock()) == ErrorCode::SIZE_ERR);
  TEST_ASSERT(rejected_status.load() == Status::READY);
  guard.Unlock();
  bus.deferred = false;
  Semaphore sem;
  WriteOperation zero_timeout(sem, 0);
  TEST_ASSERT(a.Write(data, zero_timeout) == ErrorCode::OK);
  TEST_ASSERT(sem.Value() == 0);
}

void TestRawBufferAndManualSelect()
{
  FakeSPI bus;
  FakeGPIO cs;
  FakeGPIO other_cs;
  auto dev = bus.RegisterDevice(&cs);
  auto other = bus.RegisterDevice(&other_cs);
  auto guard = dev.Lock(10);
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
  std::atomic<Status> w_status{Status::READY};
  std::atomic<Status> r_status{Status::READY};
  WriteOperation w_op(w_status);
  ReadOperation r_op(r_status);
  TEST_ASSERT(dev.Select(lock) == ErrorCode::OK && cs.edges.size() == 1 && !cs.value);
  TEST_ASSERT(dev.Write(w, w_op, lock) == ErrorCode::OK && cs.edges.size() == 1);
  TEST_ASSERT(dev.Select(lock) == ErrorCode::BUSY);
  TEST_ASSERT(dev.Deselect(lock) == ErrorCode::BUSY);
  TEST_ASSERT(lock->Migrate(other) == ErrorCode::BUSY);
  bus.Finish();
  TEST_ASSERT(w_status.load() == Status::DONE && cs.edges.size() == 1 && !cs.value);
  TEST_ASSERT(lock->Migrate(other) == ErrorCode::BUSY);
  TEST_ASSERT(dev.Read(r, r_op, lock) == ErrorCode::OK && cs.edges.size() == 1);
  bus.Finish();
  TEST_ASSERT(r_status.load() == Status::DONE && r == 0x5a && cs.edges.size() == 1 &&
              !cs.value);
  TEST_ASSERT(dev.Deselect(lock) == ErrorCode::OK && cs.edges.size() == 2 && cs.value);
  TEST_ASSERT((cs.edges == std::vector<bool>{false, true}));
  TEST_ASSERT(lock->Migrate(other) == ErrorCode::OK);
  guard.Unlock();

  // Auto-release CS on Unlock() while idle or with an active transfer in flight.
  auto g1 = dev.Lock(10);
  TEST_ASSERT(g1.Error() == ErrorCode::OK);
  TEST_ASSERT(dev.Select(g1.GetLock()) == ErrorCode::OK && !cs.value);
  g1.Unlock();
  TEST_ASSERT(cs.value);

  auto g2 = dev.Lock(10);
  TEST_ASSERT(g2.Error() == ErrorCode::OK);
  std::atomic<Status> active_status{Status::READY};
  std::atomic<Status> other_status{Status::READY};
  WriteOperation active_op(active_status);
  WriteOperation other_op(other_status);
  uint8_t other_byte = 0x7e;
  other_cs.edges.clear();
  const unsigned base_starts = bus.starts.load(std::memory_order_acquire);
  TEST_ASSERT(dev.Select(g2.GetLock()) == ErrorCode::OK && !cs.value);
  TEST_ASSERT(dev.Write(w, active_op, g2.GetLock()) == ErrorCode::OK);
  g2.Unlock();
  // Concurrent submission after Unlock() forces Service() while active transfer is
  // still in flight; CS must stay asserted until physical completion.
  TEST_ASSERT(other.Write(other_byte, other_op) == ErrorCode::OK);
  TEST_ASSERT(bus.starts.load(std::memory_order_acquire) == base_starts + 1U &&
              !cs.value && other_cs.value);
  bus.Finish();  // Active dev finishes -> Unlock releases CS -> queued other runs.
  TEST_ASSERT(active_status.load() == Status::DONE && cs.value);
  TEST_ASSERT(bus.starts.load(std::memory_order_acquire) == base_starts + 2U &&
              !other_cs.value);
  bus.Finish();
  TEST_ASSERT(other_status.load() == Status::DONE && other_cs.value);
  // Out-of-contract negative check: verify stale BusLock* rejection once bus is free.
  TEST_ASSERT(dev.Select(lock) == ErrorCode::ARG_ERR);
}

void TestRepeatedCancelAndSlotReuse()
{
  FakeSPI bus;
  auto active = bus.RegisterDevice();
  auto pending = bus.RegisterDevice();
  uint8_t data = 1;
  WriteOperation none;
  Semaphore sem;
  WriteOperation block(sem, 0);
  TEST_ASSERT(active.Write(data, none) == ErrorCode::OK);
  for (unsigned i = 0; i < 2000; ++i)
  {
    // Every call reuses the same stack and semaphore; canceled requests must leave
    // neither a callback nor a permit capable of satisfying a future request.
    TEST_ASSERT(pending.Write(data, block) == ErrorCode::TIMEOUT);
    TEST_ASSERT(sem.Value() == 0);
  }
  bus.Finish();
  TEST_ASSERT(bus.starts.load() == 1);
  bus.deferred = false;
  for (unsigned i = 0; i < 100; ++i)
  {
    TEST_ASSERT(pending.Write(data, block) == ErrorCode::OK);
    TEST_ASSERT(sem.Value() == 0);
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
          Semaphore semaphore;
          ReadOperation operation(semaphore, UINT32_MAX);
          uint8_t tx = static_cast<uint8_t>(i + 9), rx = 0;
          for (unsigned j = 0; j < 500; ++j)
          {
            auto guard = devices[i]->Lock(UINT32_MAX);
            TEST_ASSERT(guard.Error() == ErrorCode::OK);
            TEST_ASSERT(devices[i]->ReadAndWrite(rx, tx, operation, guard.GetLock()) ==
                        ErrorCode::OK);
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
  auto guard = a.Lock(10);
  TEST_ASSERT(guard.Error() == ErrorCode::OK);
  uint8_t old_data = 1, owned_data = 2;
  std::atomic<Status> status{Status::READY};
  WriteOperation ordinary(status), none;
  TEST_ASSERT(a.Write(old_data, ordinary) == ErrorCode::OK);
  // Another caller's normal request may wait on the old anchor. It does not
  // prevent the holder moving to an idle target and must not be overwritten.
  TEST_ASSERT(guard.GetLock()->Migrate(b) == ErrorCode::OK);
  TEST_ASSERT(b.Write(owned_data, none, guard.GetLock()) == ErrorCode::OK);
  bus.Finish();
  TEST_ASSERT(status.load() == Status::RUNNING);
  guard.Unlock();
  bus.Finish();
  TEST_ASSERT(status.load() == Status::DONE);
  TEST_ASSERT((bus.order == std::vector<uint8_t>{2, 1}));
}

void TestOperationModeValidationAndNone()
{
  FakeSPI bus;
  FakeGPIO cs_a, cs_b;
  auto a = bus.RegisterDevice(&cs_a);
  auto b = bus.RegisterDevice(&cs_b);
  uint8_t tx = 0x33;

  // Invalid operation mode enum value must reject without claiming slot or starting bus.
  WriteOperation invalid_op;
  invalid_op.type = static_cast<WriteOperation::OperationType>(99);
  TEST_ASSERT(a.Write(tx, invalid_op) == ErrorCode::ARG_ERR);
  TEST_ASSERT(bus.starts.load() == 0 && cs_a.value);

  // BLOCK/POLLING/CALLBACK with null notification targets must return ARG_ERR.
  WriteOperation null_sem_block;
  null_sem_block.type = WriteOperation::OperationType::BLOCK;
  null_sem_block.data.sem_info.sem = nullptr;
  TEST_ASSERT(a.Write(tx, null_sem_block) == ErrorCode::ARG_ERR);

  Semaphore sem;
  WriteOperation isr_block(sem, 0);
  TEST_ASSERT(a.Write(tx, isr_block, nullptr, true) == ErrorCode::ARG_ERR);

  WriteOperation null_poll;
  null_poll.type = WriteOperation::OperationType::POLLING;
  null_poll.data.status = nullptr;
  TEST_ASSERT(a.Write(tx, null_poll) == ErrorCode::ARG_ERR);

  WriteOperation null_cb;
  null_cb.type = WriteOperation::OperationType::CALLBACK;
  null_cb.data.callback = nullptr;
  TEST_ASSERT(a.Write(tx, null_cb) == ErrorCode::ARG_ERR);

  // NONE runs full transfer, restores CS inactive, releases slot, and advances RR.
  WriteOperation none;
  std::atomic<Status> b_status{Status::READY};
  WriteOperation b_op(b_status);
  TEST_ASSERT(a.Write(tx, none) == ErrorCode::OK);
  TEST_ASSERT(!cs_a.value && bus.starts.load() == 1);
  TEST_ASSERT(b.Write(tx, b_op) == ErrorCode::OK);
  bus.Finish();
  TEST_ASSERT(cs_a.value && !cs_b.value && bus.starts.load() == 2);
  bus.Finish();
  TEST_ASSERT(cs_b.value && b_status.load() == Status::DONE);

  // Reusing device after NONE succeeds cleanly.
  TEST_ASSERT(a.Write(tx, none) == ErrorCode::OK);
  bus.Finish();
  TEST_ASSERT(cs_a.value && bus.starts.load() == 3);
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
    auto guard = a.Lock(10);
    TEST_ASSERT(guard.Error() == ErrorCode::OK);
    auto* lock = guard.GetLock();
    TEST_ASSERT(a.Select(lock) == ErrorCode::OK && !cs_a.value);

    uint8_t ord_tx = 0x11;
    std::atomic<Status> ord_status{Status::READY};
    WriteOperation ord_op(ord_status);
    TEST_ASSERT(a.Write(ord_tx, ord_op) == ErrorCode::OK);
    TEST_ASSERT(ord_status.load() == Status::RUNNING && !cs_a.value);
    TEST_ASSERT(a.Deselect(lock) == ErrorCode::OK && cs_a.value);
    TEST_ASSERT(lock->Migrate(b) == ErrorCode::OK);
    TEST_ASSERT(bus.starts.load(std::memory_order_acquire) == 0U);

    guard.Unlock();
    TEST_ASSERT(bus.starts.load(std::memory_order_acquire) == 1U && !cs_a.value);
    bus.Finish();
    TEST_ASSERT(ord_status.load() == Status::DONE && cs_a.value);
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
            ReadOperation op;
            a.ReadAndWrite(rx, tx, op);
          }
        });

    std::vector<SPIDevice> created;
    created.reserve(64);
    for (int i = 0; i < 64; ++i)
    {
      created.push_back(bus.RegisterDevice());
      uint8_t tx = static_cast<uint8_t>(i + 1);
      uint8_t rx = 0;
      std::atomic<Status> st{Status::READY};
      ReadOperation op(st);
      TEST_ASSERT(created.back().ReadAndWrite(rx, tx, op) == ErrorCode::OK);
      while (st.load(std::memory_order_acquire) == Status::RUNNING)
      {
        std::this_thread::yield();
      }
      TEST_ASSERT(st.load(std::memory_order_acquire) == Status::DONE && rx == tx);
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
  TestAdmissionDoesNotTouchRejectedOperation();
  TestRawBufferAndManualSelect();
  TestRepeatedCancelAndSlotReuse();
  TestConcurrentLockScopes();
  TestMigrateLeavesOrdinarySourceRequestPending();
  TestOperationModeValidationAndNone();
  TestDoubleBufferConfigValidation();
  TestSameNodePendingAndConcurrentRegister();
  TestSpiCalcPrescalerMinBound();
}
