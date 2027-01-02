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
#include <tuple>
#include <vector>

#include "async_request.hpp"
#include "fatal_hook.hpp"
#include "i2c.hpp"
#include "make_sync.hpp"
#include "spi.hpp"
#include "test_assert.hpp"

using namespace LibXR;
namespace
{
using namespace std::chrono_literals;

struct StatusProbe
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
  bool Done() const
  {
    return calls.load(std::memory_order_acquire) == 1U && ec == ErrorCode::OK;
  }
  bool Err() const
  {
    return calls.load(std::memory_order_acquire) == 1U && ec != ErrorCode::OK;
  }
  Callback<ErrorCode> MakeCb()
  {
    return Callback<ErrorCode>::Create(
        [](bool in_isr, StatusProbe* s, ErrorCode r)
        {
          s->ec = r;
          s->isr = in_isr;
          s->calls.fetch_add(1U, std::memory_order_release);
        },
        this);
  }
  Callback<ErrorCode, BusLock*> MakeLockCb()
  {
    return Callback<ErrorCode, BusLock*>::Create(
        [](bool in_isr, StatusProbe* s, ErrorCode r, BusLock* lk)
        {
          s->ec = r;
          s->permission = lk;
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
  void Write(bool v) override { edges.push_back(value = v); }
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
  FakeSPI() : SPI({rx_storage.data(), 64}, {tx_storage.data(), 64}) {}
  FakeSPI(RawData rx_buf, RawData tx_buf) : SPI(rx_buf, tx_buf) {}
  Callback pending;
  RawData rx;
  ConstRawData tx;
  bool deferred = true;
  ErrorCode start_result = ErrorCode::OK, completion_result = ErrorCode::OK;
  std::atomic<unsigned> starts{0};
  unsigned depth = 0, max_depth = 0;
  std::vector<uint8_t> order;

  ErrorCode SetConfig(Configuration cfg) override
  {
    auto ec = ValidateConfig(cfg);
    if (ec == ErrorCode::OK)
    {
      GetConfig() = cfg;
    }
    return ec;
  }
  uint32_t GetMaxBusSpeed() const override { return 64000000; }
  Prescaler GetMaxPrescaler() const override { return Prescaler::DIV_256; }
  ErrorCode ReadAndWrite(RawData r, ConstRawData t, Callback cb, bool isr) override
  {
    max_depth = ++depth > max_depth ? depth : max_depth;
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
    auto r = GetRxBuffer(second), t = GetTxBuffer(second);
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
  std::atomic<unsigned> calls{0};
  bool deferred = false;
  std::atomic<bool> has_pending{false};
  Callback pending_cb;
  RawData pending_rx;

  ErrorCode Begin(uint16_t a, unsigned k, ConstRawData p, ConstRawData d, RawData r,
                  Callback cb, bool isr, uint8_t fill)
  {
    address = a;
    kind = k;
    if ((p.size_ && !p.addr_) || (d.size_ && !d.addr_) || (r.size_ && !r.addr_))
    {
      calls.fetch_add(1U, std::memory_order_release);
      return ErrorCode::ARG_ERR;
    }
    const auto* pp = static_cast<const uint8_t*>(p.addr_);
    const auto* dp = static_cast<const uint8_t*>(d.addr_);
    last_prefix.assign(pp, pp + p.size_);
    last_tx.assign(dp, dp + d.size_);
    if (deferred)
    {
      pending_cb = cb;
      pending_rx = r;
      has_pending.store(true, std::memory_order_release);
      calls.fetch_add(1U, std::memory_order_release);
      return ErrorCode::OK;
    }
    calls.fetch_add(1U, std::memory_order_release);
    if (r.size_ > 0)
    {
      std::memset(r.addr_, fill, r.size_);
    }
    cb.Run(isr, ErrorCode::OK);
    return ErrorCode::OK;
  }
  ErrorCode SetConfig(Configuration) override { return ErrorCode::OK; }
  ErrorCode Read(uint16_t a, RawData d, Callback cb, bool isr) override
  {
    return Begin(a, 0, {}, {}, d, cb, isr, 0x61);
  }
  ErrorCode Write(uint16_t a, ConstRawData p, ConstRawData d, Callback cb,
                  bool isr) override
  {
    return Begin(a, 1, p, d, {}, cb, isr, 0);
  }
  ErrorCode WriteRead(uint16_t a, ConstRawData w, RawData r, Callback cb,
                      bool isr) override
  {
    return Begin(a, 2, {}, w, r, cb, isr, 0x62);
  }
  void Finish()
  {
    if (!has_pending.load(std::memory_order_acquire))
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
    has_pending.store(false, std::memory_order_release);
    cb.Run(true, ErrorCode::OK);
  }
};

void TestRoundRobinInlineAndErrors()
{
  FakeSPI bus;
  FakeGPIO gpio;
  auto a = bus.RegisterDevice(&gpio), b = bus.RegisterDevice(), c = bus.RegisterDevice();
  uint8_t av = 1, bv = 2, cv = 3, rx = 0;
  StatusProbe bs, cs;
  struct Ctx
  {
    SPIDevice* a;
    uint8_t *tx, *rx;
    Callback<ErrorCode> cb;
    unsigned calls = 0;
  } ctx{&a, &av, &rx, {}};
  ctx.cb = Callback<ErrorCode>::Create(
      [](bool, Ctx* p, ErrorCode ec)
      {
        TEST_ASSERT(ec == ErrorCode::OK &&
                    (++p->calls != 1 || p->a->ReadAndWrite(*p->rx, *p->tx, p->cb).Ok()));
      },
      &ctx);
  TEST_ASSERT(a.ReadAndWrite(rx, av, ctx.cb).Ok() &&
              a.ReadAndWrite(rx, av, ctx.cb).SubmitResult() == ErrorCode::BUSY &&
              c.Write(cv, cs.MakeCb()).Ok() && b.Write(bv, bs.MakeCb()).Ok());
  for (int i = 0; i < 4; ++i)
  {
    bus.Finish();
  }
  const std::vector<uint8_t> exp_order{1, 3, 2, 1};
  TEST_ASSERT(bus.order == exp_order && ctx.calls == 2 && rx == 1 && bs.Done() &&
              cs.Done());

  struct ICtx
  {
    SPIDevice* d;
    uint8_t* data;
    Callback<ErrorCode> cb;
    unsigned count = 0;
  } ictx{&a, &av, {}};
  ictx.cb = Callback<ErrorCode>::Create(
      [](bool, ICtx* p, ErrorCode ec)
      {
        TEST_ASSERT(ec == ErrorCode::OK &&
                    (++p->count >= 2000 || p->d->Write(*p->data, p->cb).Ok()));
      },
      &ictx);
  bus.deferred = false;
  TEST_ASSERT(a.Write(av, ictx.cb).Ok() && ictx.count == 2000 && bus.max_depth == 1 &&
              gpio.value);
  StatusProbe poll;
  for (auto [sr, cr, ok, ec] :
       {std::tuple{ErrorCode::FAILED, ErrorCode::OK, false, ErrorCode::FAILED},
        std::tuple{ErrorCode::OK, ErrorCode::FAILED, false, ErrorCode::FAILED},
        std::tuple{ErrorCode::OK, ErrorCode::OK, true, ErrorCode::OK}})
  {
    poll.Reset();
    bus.start_result = sr;
    bus.completion_result = cr;
    TEST_ASSERT(a.Write(av, poll.MakeCb()).Ok() && (ok ? poll.Done() : poll.Err()) &&
                poll.ec == ec && gpio.value);
  }
}

void TestPendingTimeoutAndActiveWait()
{
  FakeSPI bus;
  auto a = bus.RegisterDevice(), b = bus.RegisterDevice();
  uint8_t x = 1, y = 2, rx = 0;
  TEST_ASSERT(a.Write(x).Ok() && MakeSync(b.Write, 2ms)(y) == ErrorCode::TIMEOUT);
  bus.Finish();
  TEST_ASSERT(bus.starts.load() == 1 && bus.pending.Empty());

  auto run_active = [&](unsigned exp_starts, ErrorCode fin_ec,
                        std::chrono::milliseconds tmo, std::chrono::milliseconds slp)
  {
    std::atomic<bool> ret{false};
    ErrorCode res = ErrorCode::FAILED;
    std::thread caller(
        [&]
        {
          res = MakeSync(b.ReadAndWrite, tmo)(rx, y);
          ret.store(true, std::memory_order_release);
        });
    while (bus.starts.load(std::memory_order_acquire) != exp_starts)
    {
      std::this_thread::yield();
    }
    std::this_thread::sleep_for(slp);
    TEST_ASSERT(!ret.load(std::memory_order_acquire));
    bus.Finish(fin_ec);
    caller.join();
    TEST_ASSERT(res == fin_ec);
  };
  run_active(2U, ErrorCode::OK, 2ms, 10ms);
  TEST_ASSERT(rx == 2);
  run_active(3U, ErrorCode::ABORTED, 5ms, 15ms);  // Mutation #3

  struct DelayedOp
  {
    using SyncArgs = OpInputs<ConstRawData>;
    SPIDevice* peer;
    std::atomic<uint32_t>* returning;
    AsyncRequest operator()(ConstRawData d, Callback<ErrorCode> cb,
                            bool isr = false) const
    {
      const AsyncRequest req = peer->Write(d, cb, nullptr, isr);
      std::this_thread::sleep_for(80ms);
      returning->store(1U, std::memory_order_release);
      return req;
    }
  };
  const unsigned base = bus.starts.load(std::memory_order_acquire);
  TEST_ASSERT(a.Write(x).Ok());
  std::atomic<uint32_t> returning{0U};
  std::thread fin(
      [&]
      {
        while (returning.load(std::memory_order_acquire) == 0U)
        {
          std::this_thread::yield();
        }
        std::this_thread::sleep_for(35ms);
        bus.Finish();
        for (int i = 0; i < 20 && bus.starts.load() > base + 1U; ++i)
        {
          if (!bus.pending.Empty())
          {
            bus.Finish();
            break;
          }
          std::this_thread::sleep_for(1ms);
        }
      });
  TEST_ASSERT(MakeSync(DelayedOp{&b, &returning}, 60ms)(ConstRawData{&y, 1}) ==
              ErrorCode::TIMEOUT);
  fin.join();
  TEST_ASSERT(bus.starts.load() == base + 1U && bus.pending.Empty());
}

void TestLocksMigrationAndManualCs()
{
  FakeSPI bus, other_bus;
  FakeGPIO gpio, high_cs;
  auto a = bus.RegisterDevice(&gpio), b = bus.RegisterDevice(), c = bus.RegisterDevice(),
       other = other_bus.RegisterDevice();
  auto cfg = bus.GetConfig();
  cfg.double_buffer = true;
  TEST_ASSERT(bus.SetConfig(cfg) == ErrorCode::OK);
  StatusProbe lk;
  TEST_ASSERT(a.Lock(lk.MakeLockCb()).Ok() && &a.GetBus() == &bus &&
              lk.ec == ErrorCode::OK && lk.permission != nullptr &&
              a.Lock(lk.MakeLockCb()).SubmitResult() == ErrorCode::BUSY &&
              a.Select(nullptr) == ErrorCode::ARG_ERR &&
              a.Deselect(nullptr) == ErrorCode::ARG_ERR &&
              a.Select(lk.permission) == ErrorCode::OK && !gpio.value &&
              lk.permission->Migrate(b) == ErrorCode::BUSY &&
              a.Deselect(lk.permission) == ErrorCode::OK && gpio.value &&
              b.Select(lk.permission) == ErrorCode::NOT_SUPPORT &&
              b.Deselect(lk.permission) == ErrorCode::NOT_SUPPORT);
  uint8_t val = 3, r = 0;
  TEST_ASSERT(c.Write(val).Ok() && lk.permission->Migrate(other) == ErrorCode::ARG_ERR &&
              lk.permission->Migrate(c) == ErrorCode::BUSY);
  *static_cast<uint8_t*>(bus.GetTxBuffer(false).addr_) = 11;
  TEST_ASSERT(a.Transfer(false, 1, {}, lk.permission).Ok() && !gpio.value &&
              lk.permission->Migrate(b) == ErrorCode::BUSY);
  *static_cast<uint8_t*>(bus.GetTxBuffer(true).addr_) = 22;
  bus.Finish();
  TEST_ASSERT(gpio.value && *static_cast<uint8_t*>(bus.GetRxBuffer(false).addr_) == 11 &&
              a.Transfer(true, 1, {}, lk.permission).Ok());
  bus.Finish();
  TEST_ASSERT(*static_cast<uint8_t*>(bus.GetRxBuffer(true).addr_) == 22);

  StatusProbe raw_st, w_st, r_st, ord_st, act_st, peer_st;
  gpio.edges.clear();
  TEST_ASSERT(a.Select(lk.permission) == ErrorCode::OK && !gpio.value &&
              bus.Transfer(true, 1, raw_st.MakeCb(), false) == ErrorCode::OK);
  bus.Finish();
  TEST_ASSERT(raw_st.Done() && !gpio.value &&
              a.Write(val, w_st.MakeCb(), lk.permission).Ok() &&
              a.Select(lk.permission) == ErrorCode::BUSY &&
              a.Deselect(lk.permission) == ErrorCode::BUSY);
  bus.Finish();
  const std::vector<bool> pulse{false, true};
  TEST_ASSERT(w_st.Done() && !gpio.value && a.Read(r, r_st.MakeCb(), lk.permission).Ok());
  bus.Finish();
  TEST_ASSERT(r_st.Done() && !gpio.value && r == 0x5a &&
              a.Deselect(lk.permission) == ErrorCode::OK && gpio.edges == pulse &&
              a.Write(val, ord_st.MakeCb()).Ok() &&
              lk.permission->Migrate(b) == ErrorCode::OK &&
              a.Write(val, {}, lk.permission).SubmitResult() == ErrorCode::ARG_ERR &&
              b.Write(val, {}, lk.permission).Ok());
  lk.permission->Unlock(true);
  bus.Finish();
  bus.Finish();
  bus.Finish();
  TEST_ASSERT(ord_st.Done() && bus.pending.Empty() &&
              a.Select(lk.permission) == ErrorCode::ARG_ERR);

  auto hb = bus.RegisterDevice(&high_cs, true);
  TEST_ASSERT(a.Write(val).Ok() && MakeSync(a.Lock, 0ms)().Error() == ErrorCode::BUSY &&
              MakeSync(hb.Lock, 0ms)().Error() == ErrorCode::TIMEOUT);
  lk.Reset();
  TEST_ASSERT(hb.Lock(lk.MakeLockCb()).Ok());
  bus.Finish(ErrorCode::FAILED, true);
  TEST_ASSERT(!high_cs.value && lk.calls.load() == 1U && lk.ec == ErrorCode::OK &&
              lk.permission != nullptr && lk.isr &&
              MakeSync(hb.Write, 1ms)(val) == ErrorCode::TIMEOUT &&
              hb.Write(val, act_st.MakeCb(), lk.permission).Ok());
  lk.permission->Unlock(false);
  TEST_ASSERT(a.Write(val, peer_st.MakeCb()).Ok() && high_cs.value && gpio.value);
  bus.Finish();
  TEST_ASSERT(act_st.Done() && !high_cs.value && !gpio.value);
  bus.Finish();
  TEST_ASSERT(peer_st.Done() && gpio.value);
}

void TestI2CAddressAndMemory()
{
  FakeI2C bus;
  auto a = bus.RegisterDevice(0x68), b = bus.RegisterDevice(0x1e);
  auto a_read = MakeSync(a.Read, 10ms);
  auto a_wr_rd = MakeSync(a.WriteRead, 10ms);
  auto a_mr = MakeSync(a.MemRead, 10ms);
  auto a_mw = MakeSync(a.MemWrite, 10ms);
  uint8_t d[4]{0xAA, 0xBB, 0xCC, 0xDD}, cmd[3]{0x9F, 0x01, 0x02};
  using V = std::vector<uint8_t>;
  TEST_ASSERT(
      &a.GetBus() == &bus && a_read(d) == ErrorCode::OK && bus.address == 0x68 &&
      d[0] == 0x61 && MakeSync(b.Write, 10ms)(ConstRawData{cmd, 3}) == ErrorCode::OK &&
      bus.kind == 1 && bus.last_prefix.empty() && bus.last_tx == (V{0x9F, 0x01, 0x02}) &&
      MakeSync(b.WriteRead, 10ms)(ConstRawData{cmd, 3}, d) == ErrorCode::OK &&
      bus.kind == 2 && bus.address == 0x1e && d[0] == 0x62 &&
      MakeSync(b.MemRead, 10ms)(0x1234, d, I2C::MemAddrLength::BYTE_16) ==
          ErrorCode::OK &&
      bus.last_tx == (V{0x12, 0x34}) && a_mw(0x23, ConstRawData{d, 2}) == ErrorCode::OK &&
      bus.last_prefix == (V{0x23}) &&
      a_mr(0x0100, d, I2C::MemAddrLength::BYTE_8) == ErrorCode::ARG_ERR &&
      a_mw(0x0100, ConstRawData{d, 2}, I2C::MemAddrLength::BYTE_8) == ErrorCode::ARG_ERR);

  bus.deferred = true;
  const unsigned before_deferred = bus.calls.load(std::memory_order_acquire);
  StatusProbe st, peer_st;
  uint8_t d_peer[4]{};
  auto active_req = a.MemRead(0xAB, d, st.MakeCb(), I2C::MemAddrLength::BYTE_8);
  TEST_ASSERT(active_req.Ok() &&
              a.MemWrite(0xCD, ConstRawData{cmd, 1}).SubmitResult() == ErrorCode::BUSY);
  auto peer_req = b.MemRead(0xEF, d_peer, peer_st.MakeCb(), I2C::MemAddrLength::BYTE_8);
  TEST_ASSERT(peer_req.Ok() &&
              bus.calls.load(std::memory_order_acquire) == before_deferred + 1U);
  peer_req.Cancel(CancelReason::ABORTED);
  TEST_ASSERT(peer_st.calls.load(std::memory_order_acquire) == 1U &&
              peer_st.ec == ErrorCode::ABORTED &&
              MakeSync(b.MemRead, 2ms)(0xEF, d_peer) == ErrorCode::TIMEOUT &&
              bus.calls.load(std::memory_order_acquire) == before_deferred + 1U);
  active_req.Cancel(CancelReason::ABORTED);
  TEST_ASSERT(st.calls.load(std::memory_order_acquire) == 0U);
  bus.Finish();
  TEST_ASSERT(st.Done() && d[0] == 0x63 && bus.last_tx == (V{0xAB}) &&
              bus.calls.load(std::memory_order_acquire) == before_deferred + 1U);
  st.Reset();
  TEST_ASSERT(bus.WriteData(0x42, ConstRawData{cmd, 2}, st.MakeCb()) == ErrorCode::OK &&
              bus.has_pending.load(std::memory_order_acquire));
  bus.Finish();
  TEST_ASSERT(st.Done());

  {
    std::atomic<bool> sync_done{false};
    ErrorCode sync_ec = ErrorCode::FAILED;
    d[0] = 0U;
    std::thread sync_caller(
        [&]
        {
          sync_ec = a_mr(0x34, d, I2C::MemAddrLength::BYTE_8);
          sync_done.store(true, std::memory_order_release);
        });
    while (!bus.has_pending.load(std::memory_order_acquire))
    {
      std::this_thread::yield();
    }
    std::this_thread::sleep_for(15ms);
    TEST_ASSERT(!sync_done.load(std::memory_order_acquire));
    bus.Finish();
    sync_caller.join();
    TEST_ASSERT(sync_ec == ErrorCode::OK && d[0] == 0x63);
  }

  bus.deferred = false;
  const unsigned bz = bus.calls.load(std::memory_order_acquire);
  TEST_ASSERT(a_read({nullptr, 0}) == ErrorCode::OK &&
              MakeSync(a.Write, 10ms)({nullptr, 0}) == ErrorCode::OK &&
              a_wr_rd({nullptr, 0}, {nullptr, 0}) == ErrorCode::OK &&
              bus.calls.load(std::memory_order_acquire) == bz &&
              a_wr_rd({nullptr, 0}, {d, 2}) == ErrorCode::OK &&
              bus.calls.load(std::memory_order_acquire) == bz + 1 && bus.kind == 0 &&
              a_wr_rd({cmd, 2}, {nullptr, 0}) == ErrorCode::OK &&
              bus.calls.load(std::memory_order_acquire) == bz + 2 && bus.kind == 1 &&
              a_mw(0x55, {nullptr, 0}) == ErrorCode::OK &&
              a_mr(0x56, {nullptr, 0}) == ErrorCode::OK && bus.last_tx.empty());
}

void RunFourThreadSpiStress(bool with_lock, unsigned iters, uint8_t base_tx)
{
  FakeSPI bus;
  bus.deferred = false;
  auto a = bus.RegisterDevice(), b = bus.RegisterDevice(), c = bus.RegisterDevice(),
       d = bus.RegisterDevice();
  std::array<SPIDevice*, 4> devs{&a, &b, &c, &d};
  std::array<std::thread, 4> ths;
  for (size_t i = 0; i < ths.size(); ++i)
  {
    ths[i] = std::thread(
        [&, i]
        {
          auto lk = MakeSync(devs[i]->Lock);
          auto rw = MakeSync(devs[i]->ReadAndWrite);
          uint8_t tx = static_cast<uint8_t>(i + base_tx), rx = 0;
          for (unsigned j = 0; j < iters; ++j)
          {
            if (with_lock)
            {
              auto g = lk();
              TEST_ASSERT(g.Error() == ErrorCode::OK &&
                          rw(rx, tx, g.GetLock()) == ErrorCode::OK);
            }
            else
            {
              TEST_ASSERT(rw(rx, tx) == ErrorCode::OK);
            }
            TEST_ASSERT(rx == tx);
          }
        });
  }
  for (auto& t : ths)
  {
    t.join();
  }
  TEST_ASSERT(bus.starts.load() == iters * 4U && bus.max_depth == 1);
}

void TestAdmissionAndValidation()
{
  FakeSPI bus;
  FakeGPIO cs_a, cs_b;
  auto a = bus.RegisterDevice(&cs_a), b = bus.RegisterDevice(&cs_b);
  uint8_t data = 5;
  StatusProbe first_st, rej_st, b_st;
  auto rej_cb = rej_st.MakeCb();
  auto expect_rej = [&](AsyncRequest req, ErrorCode ec)
  {
    TEST_ASSERT(!req.Ok() && req.SubmitResult() == ec && rej_st.calls.load() == 0U);
    req.Cancel();
  };
  TEST_ASSERT(a.Lock({}).SubmitResult() == ErrorCode::ARG_ERR && bus.starts.load() == 0 &&
              cs_a.value && a.Write(data, first_st.MakeCb()).Ok());
  expect_rej(a.Write(data, rej_cb), ErrorCode::BUSY);
  bus.Finish();
  TEST_ASSERT(first_st.Done());
  expect_rej(a.Read({nullptr, 1}, rej_cb), ErrorCode::ARG_ERR);
  expect_rej(a.Transfer(false, 1, rej_cb, nullptr), ErrorCode::ARG_ERR);
  auto guard = MakeSync(a.Lock, 0ms)();
  expect_rej(a.Transfer(false, 65, rej_cb, guard.GetLock()), ErrorCode::SIZE_ERR);
  guard.Unlock();

  TEST_ASSERT(a.Write(data).Ok() && !cs_a.value && b.Write(data, b_st.MakeCb()).Ok());
  bus.Finish();
  TEST_ASSERT(cs_a.value && !cs_b.value);
  bus.Finish();
  TEST_ASSERT(cs_b.value && b_st.Done());

  for (auto [rx_sz, tx_sz, dbl, ec, exp_db] :
       {std::tuple{65U, 64U, false, ErrorCode::OK, false},
        std::tuple{65U, 64U, true, ErrorCode::SIZE_ERR, false},
        std::tuple{64U, 63U, true, ErrorCode::SIZE_ERR, false},
        std::tuple{64U, 64U, true, ErrorCode::OK, true}})
  {
    std::vector<uint8_t> rbuf(rx_sz), tbuf(tx_sz);
    FakeSPI s({rbuf.data(), rbuf.size()}, {tbuf.data(), tbuf.size()});
    SPI::Configuration cfg{};
    cfg.double_buffer = dbl;
    TEST_ASSERT(s.SetConfig(cfg) == ec && s.IsDoubleBuffer() == exp_db);
  }
  struct MinDiv2SPI : FakeSPI
  {
    Prescaler GetMinPrescaler() const override { return Prescaler::DIV_2; }
  } div2;
  TEST_ASSERT(bus.GetMinPrescaler() == SPI::Prescaler::DIV_1 &&
              bus.CalcPrescaler(100000000U, 50000000U, true) == SPI::Prescaler::DIV_1 &&
              div2.CalcPrescaler(100000000U, 50000000U, true) == SPI::Prescaler::DIV_2 &&
              div2.CalcPrescaler(64000000U, 0U, false) == SPI::Prescaler::DIV_256 &&
              div2.CalcPrescaler(1000000U, 0U, true) == SPI::Prescaler::DIV_64 &&
              div2.CalcPrescaler(100000U, 0U, true) == SPI::Prescaler::DIV_256);

  bus.deferred = false;
  std::atomic<bool> stop{false};
  std::thread runner(
      [&]
      {
        for (uint8_t tx = 0x22, rx = 0; !stop.load(std::memory_order_acquire);)
          (void)a.ReadAndWrite(rx, tx);
      });
  std::vector<SPIDevice> created;
  created.reserve(32);
  for (int i = 0; i < 32; ++i)
  {
    created.push_back(bus.RegisterDevice());
    uint8_t tx = static_cast<uint8_t>(i + 1), rx = 0;
    StatusProbe st;
    TEST_ASSERT(created.back().ReadAndWrite(rx, tx, st.MakeCb()).Ok());
    while (st.calls.load(std::memory_order_acquire) == 0U) std::this_thread::yield();
    TEST_ASSERT(st.Done() && rx == tx);
  }
  stop.store(true, std::memory_order_release);
  runner.join();
  TEST_ASSERT(bus.max_depth == 1U);
}

void TestCancelTicketsAndInvalidTimeouts()
{
  {
    FakeSPI bus;
    FakeGPIO cs_a, cs_b;
    auto a = bus.RegisterDevice(&cs_a), b = bus.RegisterDevice(&cs_b),
         c = bus.RegisterDevice();
    uint8_t tx_a = 0x11, tx_b = 0x22;
    AsyncRequest empty_req{};
    TEST_ASSERT(!empty_req.Ok() && empty_req.SubmitResult() == ErrorCode::EMPTY);
    empty_req.Cancel(CancelReason::ABORTED);

    StatusProbe st_a, st_b, lk_c, st_in;
    auto req_a = a.Write(tx_a, st_a.MakeCb());
    req_a.Cancel(CancelReason::ABORTED);
    req_a.Cancel(CancelReason::TIMEOUT, true);
    TEST_ASSERT(req_a.Ok() && !cs_a.value && st_a.calls.load() == 0U);

    for (auto [m, reason, isr, ec] :
         {std::tuple{0U, CancelReason::ABORTED, false, ErrorCode::ABORTED},
          std::tuple{1U, CancelReason::TIMEOUT, true, ErrorCode::TIMEOUT},
          std::tuple{2U, CancelReason::ABORTED, true, ErrorCode::ABORTED}})
    {
      st_b.Reset();
      auto req = b.Write(tx_b, st_b.MakeCb());
      if (m == 2U)
      {
        req.Cancel(isr);
      }
      else
      {
        req.Cancel(reason, isr);
      }
      req.Cancel(CancelReason::TIMEOUT, true);
      TEST_ASSERT(req.Ok() && st_b.calls.load() == 1U && st_b.ec == ec &&
                  st_b.isr == isr && cs_b.value);
    }
    for (auto [reason, isr, ec] :
         {std::tuple{CancelReason::TIMEOUT, false, ErrorCode::TIMEOUT},
          std::tuple{CancelReason::ABORTED, true, ErrorCode::ABORTED}})
    {
      lk_c.Reset();
      auto req = c.Lock(lk_c.MakeLockCb());
      req.Cancel(reason, isr);
      TEST_ASSERT(req.Ok() && lk_c.calls.load() == 1U && lk_c.ec == ec &&
                  lk_c.permission == nullptr && lk_c.isr == isr);
    }
    lk_c.Reset();
    auto lk_req = c.Lock(lk_c.MakeLockCb());
    TEST_ASSERT(lk_req.Ok() && MakeSync(b.Write, 0ms)(tx_b) == ErrorCode::TIMEOUT);
    bus.Finish();
    TEST_ASSERT(st_a.Done() && lk_c.calls.load() == 1U && lk_c.ec == ErrorCode::OK &&
                lk_c.permission != nullptr);
    lk_req.Cancel(CancelReason::TIMEOUT, false);
    lk_req.Cancel(CancelReason::ABORTED, true);
    TEST_ASSERT(lk_c.calls.load() == 1U);
    {
      auto contender = MakeSync(b.Lock, 5ms)();
      TEST_ASSERT(contender.Error() == ErrorCode::TIMEOUT &&
                  contender.GetLock() == nullptr);
    }
    lk_c.permission->Unlock();
    {
      auto after_unlock = MakeSync(b.Lock, 0ms)();
      TEST_ASSERT(after_unlock.Error() == ErrorCode::OK &&
                  after_unlock.GetLock() != nullptr);
    }

    lk_c.Reset();
    auto inline_lk = c.Lock(lk_c.MakeLockCb());
    TEST_ASSERT(inline_lk.Ok() && lk_c.calls.load() == 1U && lk_c.ec == ErrorCode::OK &&
                lk_c.permission != nullptr);
    inline_lk.Cancel(CancelReason::TIMEOUT, false);
    TEST_ASSERT(lk_c.calls.load() == 1U);
    {
      auto contender = MakeSync(b.Lock, 5ms)();
      TEST_ASSERT(contender.Error() == ErrorCode::TIMEOUT &&
                  contender.GetLock() == nullptr);
    }
    lk_c.permission->Unlock();

    bus.deferred = false;
    auto in_req = a.Write(tx_a, st_in.MakeCb());
    in_req.Cancel(CancelReason::ABORTED);
    TEST_ASSERT(in_req.Ok() && st_in.Done());
  }

  // Mutation #1: stale ticket must never cancel newer request on same node.
  {
    FakeSPI bus;
    auto a = bus.RegisterDevice(), b = bus.RegisterDevice();
    uint8_t tx_a = 1, tx1 = 2, tx2 = 3;
    auto verify_stale = [&](AsyncRequest stale, uint8_t tx_val, bool submit_a)
    {
      TEST_ASSERT(!submit_a || a.Write(tx_a).Ok());
      StatusProbe st;
      auto req = b.Write(tx_val, st.MakeCb());
      stale.Cancel(CancelReason::TIMEOUT);
      TEST_ASSERT(req.Ok() && st.calls.load() == 0U);
      bus.Finish();
      bus.Finish();
      TEST_ASSERT(st.Done());
      return req;
    };
    TEST_ASSERT(a.Write(tx_a).Ok());
    StatusProbe st1, lk_st;
    auto req1 = b.Write(tx1, st1.MakeCb());
    req1.Cancel(CancelReason::ABORTED);
    TEST_ASSERT(st1.calls.load() == 1U && st1.ec == ErrorCode::ABORTED);
    auto req2 = verify_stale(req1, tx2, false);
    TEST_ASSERT(bus.starts.load() == 2);
    (void)verify_stale(req2, tx2, true);
    TEST_ASSERT(a.Write(tx_a).Ok());
    auto stale_lk = b.Lock(lk_st.MakeLockCb());
    stale_lk.Cancel(CancelReason::ABORTED);
    (void)verify_stale(stale_lk, tx1, false);
    TEST_ASSERT(lk_st.calls.load() == 1U);
  }

  FakeSPI spi;
  auto sa = spi.RegisterDevice(), sb = spi.RegisterDevice();
  FakeI2C i2c;
  auto id = i2c.RegisterDevice(0x68);
  uint8_t tx = 0x42, rx = 0, buf[2]{0x10, 0x20};
  for (const auto bad : {-1ms, std::chrono::milliseconds{UINT32_MAX}})
  {
    TEST_ASSERT(MakeSync(sa.Read, bad)(rx) == ErrorCode::ARG_ERR &&
                MakeSync(sa.Write, bad)(tx) == ErrorCode::ARG_ERR &&
                MakeSync(sa.Transfer, bad)(false, 1) == ErrorCode::ARG_ERR &&
                MakeSync(sa.Lock, bad)().Error() == ErrorCode::ARG_ERR &&
                MakeSync(id.Read, bad)(buf) == ErrorCode::ARG_ERR &&
                MakeSync(id.MemWrite, bad)(0x01, buf) == ErrorCode::ARG_ERR);
  }
  TEST_ASSERT(spi.starts.load() == 0 && i2c.calls.load() == 0 && sb.Write(tx).Ok() &&
              MakeSync(sa.Write, 0ms)(tx) == ErrorCode::TIMEOUT);
  spi.Finish();
}

void TestLockedPendingSubmitImmediateUnlock()
{
  struct Ctx
  {
    FakeSPI* bus;
    SPIDevice *a, *c;
    uint8_t tx_a, tx_c;
    StatusProbe st_a, st_b, st_c;
    bool granted = false;
    unsigned mode;
  };
  static constexpr uint8_t ROWS[4][5] = {{0, 0xFF, 0x1A, 0x2B, 0},
                                         {1, 0xFE, 0, 0x5B, 0},
                                         {2, 0xFD, 0x31, 0x32, 0x33},
                                         {3, 0xFC, 0x4A, 0x4B, 0}};
  for (const auto& row : ROWS)
  {
    const uint8_t mode = row[0], blk = row[1], txa = row[2], txb = row[3], txc = row[4];
    FakeSPI bus;
    FakeGPIO cs_a, cs_b, cs_c;
    auto c = bus.RegisterDevice(&cs_c), b = bus.RegisterDevice(&cs_b),
         a = bus.RegisterDevice(&cs_a), blocker = bus.RegisterDevice();
    cs_a.edges.clear();
    cs_b.edges.clear();
    cs_c.edges.clear();
    Ctx ctx{&bus, &a, &c, txa, txc, {}, {}, {}, false, mode};
    TEST_ASSERT(blocker.Write(blk).Ok());
    auto lock_cb = Callback<ErrorCode, BusLock*>::Create(
        [](bool isr, Ctx* p, ErrorCode ec, BusLock* lock)
        {
          TEST_ASSERT(ec == ErrorCode::OK && lock != nullptr);
          p->granted = true;
          if (p->mode == 1U)
          {
            *static_cast<uint8_t*>(p->bus->GetTxBuffer(false).addr_) = 0xA5;
            TEST_ASSERT(p->a->Transfer(false, 1, p->st_a.MakeCb(), lock, isr).Ok());
          }
          else if (p->mode == 2U)
          {
            TEST_ASSERT(p->a->Write(p->tx_a, p->st_a.MakeCb(), nullptr, isr).Ok() &&
                        lock->Migrate(*p->c) == ErrorCode::OK &&
                        p->c->Select(lock) == ErrorCode::OK &&
                        p->c->Write(p->tx_c, p->st_c.MakeCb(), lock, isr).Ok());
          }
          else
          {
            TEST_ASSERT(p->a->Select(lock) == ErrorCode::OK);
            auto req = p->a->Write(p->tx_a, p->st_a.MakeCb(), lock, isr);
            TEST_ASSERT(req.Ok());
            lock->Unlock(isr);
            if (p->mode == 0U)
            {
              TEST_ASSERT(p->a->Write(p->tx_a, {}, lock, isr).SubmitResult() ==
                          ErrorCode::ARG_ERR);
            }
            else
            {
              req.Cancel(CancelReason::ABORTED, isr);
            }
            return;
          }
          lock->Unlock(isr);
        },
        &ctx);
    TEST_ASSERT(a.Lock(lock_cb, mode == 2U).Ok() && b.Write(txb, ctx.st_b.MakeCb()).Ok());
    bus.Finish();
    TEST_ASSERT(ctx.granted);
    const std::vector<bool> pulse{false, true};
    if (mode < 2U)
    {
      TEST_ASSERT(bus.starts.load() == 2U &&
                  bus.order.back() == (mode == 0U ? txa : 0xA5U) && !cs_a.value);
      bus.Finish();
      TEST_ASSERT(
          ctx.st_a.Done() && cs_a.value &&
          (mode == 0U || *static_cast<uint8_t*>(bus.GetRxBuffer(false).addr_) == 0xA5));
    }
    else if (mode == 2U)
    {
      TEST_ASSERT(bus.starts.load() == 2U && bus.order.back() == txc && !cs_c.value);
      bus.Finish();
      TEST_ASSERT(ctx.st_c.Done() && cs_c.value && cs_c.edges == pulse &&
                  bus.starts.load() == 3U && bus.order.back() == txa && !cs_a.value);
      bus.Finish();
      TEST_ASSERT(ctx.st_a.Done() && cs_a.value);
    }
    else
    {
      TEST_ASSERT(ctx.st_a.calls.load() == 1U && ctx.st_a.ec == ErrorCode::ABORTED &&
                  cs_a.value && cs_a.edges == pulse);
    }
    TEST_ASSERT(bus.order.back() == txb && !cs_b.value);
    bus.Finish();
    TEST_ASSERT(ctx.st_b.Done() && cs_b.value);
  }
}

void TestSpiBufferOverlapContract()
{
  std::array<uint8_t, 8> buf{};
  std::array<uint8_t, 8> other{};

  // Disjoint, adjacent, empty/null, and exact same-address in-place are valid.
  TEST_ASSERT(SPI::HasValidBufferOverlap({buf.data(), 4}, {other.data(), 4}));
  TEST_ASSERT(SPI::HasValidBufferOverlap({buf.data() + 4, 4}, {buf.data(), 4}));
  TEST_ASSERT(SPI::HasValidBufferOverlap({buf.data(), 4}, {buf.data() + 4, 4}));
  TEST_ASSERT(SPI::HasValidBufferOverlap({buf.data(), 8}, {buf.data(), 8}));
  TEST_ASSERT(SPI::HasValidBufferOverlap({buf.data(), 4}, {buf.data(), 8}));
  TEST_ASSERT(SPI::HasValidBufferOverlap({buf.data() + 1, 0}, {buf.data(), 4}));
  TEST_ASSERT(SPI::HasValidBufferOverlap({nullptr, 0}, {buf.data(), 4}));

  // Partial overlap with distinct base addresses is invalid.
  TEST_ASSERT(!SPI::HasValidBufferOverlap({buf.data() + 1, 4}, {buf.data(), 4}));
  TEST_ASSERT(!SPI::HasValidBufferOverlap({buf.data(), 4}, {buf.data() + 2, 4}));
  TEST_ASSERT(!SPI::HasValidBufferOverlap({buf.data() + 3, 2}, {buf.data(), 4}));

  // Exact same-address in-place transfer succeeds through SPIDevice::ReadAndWrite.
  FakeSPI bus;
  bus.deferred = false;
  auto dev = bus.RegisterDevice();
  std::array<uint8_t, 4> inplace{0x11, 0x22, 0x33, 0x44};
  StatusProbe st;
  TEST_ASSERT(dev.ReadAndWrite({inplace.data(), inplace.size()},
                               {inplace.data(), inplace.size()}, st.MakeCb())
                  .Ok());
  TEST_ASSERT(st.Done());
  TEST_ASSERT((inplace == std::array<uint8_t, 4>{0x11, 0x22, 0x33, 0x44}));

  // Partially overlapping internal rx_buffer_/tx_buffer_ must not corrupt tx_buffer_
  // or trip overlap checks during a short polling ReadAndWrite on caller buffers.
  struct ShortPollingSPI : public SPI
  {
    enum : uint32_t
    {
      DMA_MIN_SIZE = 4U
    };

    ShortPollingSPI(RawData rx_buf, RawData tx_buf) : SPI(rx_buf, tx_buf) {}

    ErrorCode SetConfig(Configuration cfg) override
    {
      auto ec = ValidateConfig(cfg);
      if (ec == ErrorCode::OK)
      {
        GetConfig() = cfg;
      }
      return ec;
    }
    uint32_t GetMaxBusSpeed() const override { return 64000000; }
    Prescaler GetMaxPrescaler() const override { return Prescaler::DIV_256; }

    ErrorCode ReadAndWrite(RawData read_data, ConstRawData write_data, Callback callback,
                           bool in_isr) override
    {
      if ((read_data.size_ && !read_data.addr_) ||
          (write_data.size_ && !write_data.addr_))
      {
        return ErrorCode::ARG_ERR;
      }
      DEV_ASSERT_FROM_CALLBACK(HasValidBufferOverlap(read_data, write_data), in_isr);
      const size_t need =
          (read_data.size_ > write_data.size_) ? read_data.size_ : write_data.size_;
      if (need == 0U)
      {
        callback.Run(in_isr, ErrorCode::OK);
        return ErrorCode::OK;
      }
      if (need <= DMA_MIN_SIZE)
      {
        auto* rx_bytes = static_cast<uint8_t*>(read_data.addr_);
        const auto* tx_bytes = static_cast<const uint8_t*>(write_data.addr_);
        for (size_t i = 0U; i < need; ++i)
        {
          const uint8_t tx_byte =
              (tx_bytes != nullptr && i < write_data.size_) ? tx_bytes[i] : 0U;
          if (rx_bytes != nullptr && i < read_data.size_)
          {
            rx_bytes[i] = static_cast<uint8_t>(tx_byte ^ 0xFFU);
          }
        }
        callback.Run(in_isr, ErrorCode::OK);
        return ErrorCode::OK;
      }
      const RawData rx_slot = GetRxBuffer();
      const RawData tx_slot = GetTxBuffer();
      DEV_ASSERT_FROM_CALLBACK(
          HasValidBufferOverlap({rx_slot.addr_, need}, {tx_slot.addr_, need}), in_isr);
      return ErrorCode::OK;
    }

    ErrorCode Transfer(bool second, size_t size, Callback callback, bool in_isr) override
    {
      auto r = GetRxBuffer(second);
      auto t = GetTxBuffer(second);
      DEV_ASSERT_FROM_CALLBACK(HasValidBufferOverlap({r.addr_, size}, {t.addr_, size}),
                               in_isr);
      callback.Run(in_isr, ErrorCode::OK);
      return ErrorCode::OK;
    }
  };

  std::array<uint8_t, 16> internal_buf{0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7,
                                       0xA8, 0xA9, 0xAA, 0xAB, 0xAC, 0xAD, 0xAE, 0xAF};
  const std::array<uint8_t, 16> expected_internal = internal_buf;
  ShortPollingSPI short_bus({internal_buf.data(), 8}, {internal_buf.data() + 1, 8});
  TEST_ASSERT(
      !SPI::HasValidBufferOverlap(short_bus.GetRxBuffer(), short_bus.GetTxBuffer()));
  auto short_dev = short_bus.RegisterDevice();
  std::array<uint8_t, 2> inplace_short{0x12, 0x34};
  StatusProbe short_st;
  TEST_ASSERT(short_dev
                  .ReadAndWrite({inplace_short.data(), 2}, {inplace_short.data(), 2},
                                short_st.MakeCb())
                  .Ok());
  TEST_ASSERT(short_st.Done());
  TEST_ASSERT((inplace_short == std::array<uint8_t, 2>{0xED, 0xCB}));
  TEST_ASSERT(internal_buf == expected_internal);
}

void TestSpiOverlapFatalContract()
{
#if defined(LIBXR_SYSTEM_POSIX_HOST)
  std::array<uint8_t, 8> buf{1, 2, 3, 4, 5, 6, 7, 8};

  // Same-address in-place transfer must never hit DEV_ASSERT in any build.
  TEST_ASSERT(!LibXR::TestFatalHook::EndsWithHookFatal(
      [&]()
      {
        FakeSPI bus;
        bus.deferred = false;
        auto dev = bus.RegisterDevice();
        TEST_ASSERT(dev.ReadAndWrite({buf.data(), 4}, {buf.data(), 4}).Ok());
      }));

  // SPIDevice::Transfer with size = 0, disjoint, or same-address internal buffers
  // must succeed without hitting DEV_ASSERT in any build.
  {
    FakeSPI overlap_bus({buf.data(), 8}, {buf.data() + 1, 7});
    overlap_bus.deferred = false;
    auto dev = overlap_bus.RegisterDevice();
    auto guard = MakeSync(dev.Lock, 0ms)();
    TEST_ASSERT(guard.Error() == ErrorCode::OK);
    TEST_ASSERT(dev.Transfer(false, 0, {}, guard.GetLock()).Ok());
    guard.Unlock();
  }
  {
    FakeSPI disjoint_bus({buf.data(), 4}, {buf.data() + 4, 4});
    disjoint_bus.deferred = false;
    auto dev = disjoint_bus.RegisterDevice();
    auto guard = MakeSync(dev.Lock, 0ms)();
    TEST_ASSERT(guard.Error() == ErrorCode::OK);
    TEST_ASSERT(dev.Transfer(false, 4, {}, guard.GetLock()).Ok());
    guard.Unlock();
  }
  {
    FakeSPI same_bus({buf.data(), 4}, {buf.data(), 4});
    same_bus.deferred = false;
    auto dev = same_bus.RegisterDevice();
    auto guard = MakeSync(dev.Lock, 0ms)();
    TEST_ASSERT(guard.Error() == ErrorCode::OK);
    TEST_ASSERT(dev.Transfer(false, 4, {}, guard.GetLock()).Ok());
    guard.Unlock();
  }

#ifdef LIBXR_DEV_ASSERT_BUILD
  LibXR::TestFatalHook::ExpectHookFatal(
      [&]()
      {
        FakeSPI bus;
        bus.deferred = false;
        auto dev = bus.RegisterDevice();
        (void)dev.ReadAndWrite({buf.data() + 1, 4}, {buf.data(), 4});
      });
  LibXR::TestFatalHook::ExpectHookFatal(
      [&]()
      {
        FakeSPI bus;
        bus.deferred = false;
        auto dev = bus.RegisterDevice();
        (void)dev.ReadAndWrite({buf.data(), 4}, {buf.data() + 2, 4});
      });
  LibXR::TestFatalHook::ExpectHookFatal(
      [&]()
      {
        FakeSPI overlap_bus({buf.data(), 8}, {buf.data() + 1, 7});
        overlap_bus.deferred = false;
        auto dev = overlap_bus.RegisterDevice();
        auto guard = MakeSync(dev.Lock, 0ms)();
        (void)dev.Transfer(false, 4, {}, guard.GetLock());
      });
#endif
#endif
}
}  // namespace

void test_bus()
{
  TestRoundRobinInlineAndErrors();
  TestPendingTimeoutAndActiveWait();
  TestLocksMigrationAndManualCs();
  TestI2CAddressAndMemory();
  RunFourThreadSpiStress(false, 1000U, 1U);
  TestAdmissionAndValidation();
  RunFourThreadSpiStress(true, 500U, 9U);
  TestCancelTicketsAndInvalidTimeouts();
  TestLockedPendingSubmitImmediateUnlock();
  TestSpiBufferOverlapContract();
  TestSpiOverlapFatalContract();
}
