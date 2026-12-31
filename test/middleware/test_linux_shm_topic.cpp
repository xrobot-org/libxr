/**
 * @file test_linux_shm_topic.cpp
 * @brief 共享 Topic 功能测试入口 / Shared Topic functional test entry.
 */

#include <fcntl.h>
#include <pthread.h>
#include <signal.h>
#include <sys/mman.h>
#include <unistd.h>

#include <atomic>
#include <cinttypes>
#include <cstdio>
#include <latch>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "crc.hpp"
#include "linux_shm_topic_test_common.hpp"
#include "test_assert.hpp"

namespace LinuxShmTopicTest
{
namespace
{

std::string BuildDefaultDomainShmName(const char* topic_name)
{
  const std::string domain(SharedTopic::DEFAULT_DOMAIN_NAME), topic(topic_name);
  const uint32_t dcrc = LibXR::CRC32::Calculate(domain.data(), domain.size()),
                 tlen = static_cast<uint32_t>(topic.size());
  std::string key(reinterpret_cast<const char*>(&dcrc), 4);
  key.append(reinterpret_cast<const char*>(&tlen), 4);
  key.append(topic.data(), topic.size());
  char buf[64] = {};
  std::snprintf(buf, sizeof(buf), "/libxr_ipc_%016" PRIx64,
                LibXR::CRC64::Calculate(key.data(), key.size()));
  return std::string(buf);
}

void RunQueueNumTwoWraparoundStressScenario()
{
  ScopedTopicName topic("linux_shm_q2_aba");
  SharedTopic pub(topic, MakeConfig(4, 1, 2));
  SharedSubscriber sub(topic, LibXR::LinuxSharedSubscriberMode::BROADCAST_DROP_OLD);
  TEST_ASSERT(pub.Valid() && sub.Valid());
  for (uint32_t s = 1; s <= 300; ++s)
  {
    PubSeq(pub, s);
  }
  TEST_ASSERT(sub.GetPendingNum() == 1 && sub.GetDropNum() == 299);
  WaitSeq(sub, 300);

  std::atomic<uint32_t> done{0U};
  std::thread prod(
      [&]()
      {
        for (uint32_t s = 301; s <= 700; ++s)
        {
          PubSeq(pub, s);
        }
        done.store(1U);
      });
  uint32_t last = 300;
  while (!done.load() || sub.GetPendingNum() > 0)
  {
    TEST_ASSERT(sub.GetPendingNum() <= 1);
    SharedData item;
    const auto ans = sub.Wait(item, 5);
    TEST_ASSERT(ans == LibXR::ErrorCode::OK || ans == LibXR::ErrorCode::TIMEOUT);
    if (ans == LibXR::ErrorCode::OK)
    {
      const IPCFrame* p = item.GetData();
      TEST_ASSERT(p && p->seq > last);
      AssertFrame(*p, p->seq);
      last = p->seq;
    }
  }
  prod.join();
  TEST_ASSERT(last > 300 && last <= 700);
  VerifyAllSlotsReclaimable(pub, 4);
}

void RunSharedDataOutlivesNameSubscriberScenario()
{
  {
    ScopedTopicName topic("linux_shm_data_lifetime");
    SharedTopic pub(topic, MakeConfig(1, 1, 2));
    SharedData held;
    {
      SharedSubscriber sub(topic);
      SharedData tx;
      TEST_ASSERT(pub.Valid() && sub.Valid() &&
                  pub.CreateData(tx) == LibXR::ErrorCode::OK);
      FillFrame(*tx.GetData(), 701);
      TEST_ASSERT(pub.Publish(tx, LibXR::MicrosecondTimestamp(707000)) ==
                      LibXR::ErrorCode::OK &&
                  sub.Wait(held, SHORT_WAIT_MS) == LibXR::ErrorCode::OK && held.Valid());
    }
    SharedData moved = std::move(held), blocked;
    TEST_ASSERT(!held.Valid() && moved.Valid() && moved.GetSequence() == 1 &&
                static_cast<uint64_t>(moved.GetTimestamp()) == 707000ULL &&
                pub.CreateData(blocked) == LibXR::ErrorCode::FULL);
    AssertFrame(*moved.GetData(), 701);
    moved.Reset();
    VerifyAllSlotsReclaimable(pub, 1);
  }
  {
    ScopedTopicName topic("linux_shm_dup_detached");
    SharedTopic pub(topic, MakeConfig(1, 2, 2));
    SharedData ha, hb, probe;
    {
      SharedSubscriber sa(topic), sb(topic);
      TEST_ASSERT(pub.Valid() && sa.Valid() && sb.Valid());
      PubSeq(pub, 702);
      TEST_ASSERT(sa.Wait(ha, SHORT_WAIT_MS) == LibXR::ErrorCode::OK &&
                  sb.Wait(hb, SHORT_WAIT_MS) == LibXR::ErrorCode::OK);
    }
    TEST_ASSERT(pub.CreateData(probe) == LibXR::ErrorCode::FULL);
    ha.Reset();
    TEST_ASSERT(pub.CreateData(probe) == LibXR::ErrorCode::FULL);
    AssertFrame(*hb.GetData(), 702);
    hb.Reset();
    VerifyAllSlotsReclaimable(pub, 1);
  }
  {
    ScopedTopicName topic("linux_shm_detached_17");
    constexpr uint32_t SLOTS = 17;
    SharedTopic pub(topic, MakeConfig(SLOTS, 1, SLOTS + 1));
    std::vector<SharedData> held(SLOTS);
    {
      SharedSubscriber sub(topic);
      TEST_ASSERT(pub.Valid() && sub.Valid());
      for (uint32_t i = 0; i < SLOTS; ++i)
      {
        PubSeq(pub, 710U + i);
        TEST_ASSERT(sub.Wait(held[i], SHORT_WAIT_MS) == LibXR::ErrorCode::OK);
      }
    }
    AssertFrame(*held[0].GetData(), 710U);
    AssertFrame(*held[SLOTS - 1].GetData(), 710U + SLOTS - 1);
    SharedData probe;
    TEST_ASSERT(pub.GetSubscriberNum() == 0U && !SharedSubscriber(topic).Valid() &&
                pub.CreateData(probe) == LibXR::ErrorCode::FULL);
    held.clear();
    TEST_ASSERT(SharedSubscriber(topic).Valid());
    VerifyAllSlotsReclaimable(pub, SLOTS);
  }
  {
    ScopedTopicName topic("linux_shm_detached_dead");
    SharedTopic pub(topic, MakeConfig(1, 1, 2));
    TEST_ASSERT(pub.Valid());
    PipeSignal ready(true), go(true);
    pid_t child = ForkChild(
        [&]()
        {
          ready.CloseRead();
          go.CloseWrite();
          SharedData held;
          {
            SharedSubscriber sub(topic);
            if (!sub.Valid() || !ready.Send(1U) ||
                sub.Wait(held, LONG_WAIT_MS) != LibXR::ErrorCode::OK)
            {
              _exit(51);
            }
          }
          _exit(go.Wait() ? 0 : 54);
        });
    ready.CloseWrite();
    go.CloseRead();
    TEST_ASSERT(ready.Wait() && (PubSeq(pub, 750), go.Send(1U)));
    ExpectChildExit(child);
    VerifyAllSlotsReclaimable(pub, 1);
  }
}

void RunMultiWaitDeadSubscriberReclaimScenario()
{
  struct Case
  {
    const char* name;
    uint32_t slots, ha, hb, total;
    bool sigkill;
  };
  for (const auto& c :
       std::array<Case, 2>{{{"linux_shm_multi_hold", 3, 0, 1, 2, true},
                            {"linux_shm_multi_word", 80, 1, 70, 72, false}}})
  {
    ScopedTopicName topic(c.name);
    SharedTopic pub(topic, MakeConfig(c.slots, 1, c.slots + 2U));
    TEST_ASSERT(pub.Valid());
    PipeSignal ack(true), cmd(true);
    pid_t child = ForkChild(
        [&]()
        {
          ack.CloseRead();
          cmd.CloseWrite();
          SharedSubscriber sub(topic);
          if (!sub.Valid()) _exit(61);
          SharedData ha, hb, tmp;
          for (uint32_t i = 0; i < c.total; ++i)
          {
            if (sub.Wait(tmp, LONG_WAIT_MS) != LibXR::ErrorCode::OK) _exit(62);
            if (i == c.ha)
              ha = std::move(tmp);
            else if (i == c.hb)
              hb = std::move(tmp);
          }
          _exit((ack.Send(1U) && cmd.Wait()) ? 0 : 63);
        });
    ack.CloseWrite();
    cmd.CloseRead();
    WaitForSubscriberNum(pub, 1);
    for (uint32_t i = 0; i < c.total; ++i)
    {
      PubSeq(pub, 800U + i);
    }
    TEST_ASSERT(ack.Wait());
    if (c.sigkill)
    {
      TEST_ASSERT(kill(child, SIGKILL) == 0);
      int st = 0;
      TEST_ASSERT(waitpid(child, &st, 0) == child && WIFSIGNALED(st) &&
                  WTERMSIG(st) == SIGKILL);
    }
    else if (cmd.Send(1U))
    {
      ExpectChildExit(child);
    }
    else
    {
      TEST_ASSERT(false);
    }
    TEST_ASSERT(SharedSubscriber(topic).Valid());
    VerifyAllSlotsReclaimable(pub, c.slots);
    TEST_ASSERT(pub.GetSubscriberNum() == 0);
  }
}

void RunConcurrentCreatorConvergenceAndStaleInitScenario()
{
  {
    ScopedTopicName topic("linux_shm_concurrent_create");
    const auto cfg = MakeConfig(4, 2, 4);
    std::latch gate(4);
    std::unique_ptr<SharedTopic> res[4];
    std::thread ths[4];
    for (int t = 0; t < 4; ++t)
    {
      ths[t] = std::thread(
          [&, t]()
          {
            gate.arrive_and_wait();
            res[t] = std::make_unique<SharedTopic>(topic, cfg);
          });
    }
    std::unique_ptr<SharedTopic> win;
    int ok = 0;
    for (int t = 0; t < 4; ++t)
    {
      ths[t].join();
      if (res[t]->Valid())
      {
        ++ok;
        win = std::move(res[t]);
      }
      else
      {
        TEST_ASSERT(res[t]->GetError() == LibXR::ErrorCode::BUSY);
      }
    }
    SharedSubscriber sub(topic);
    TEST_ASSERT(ok == 1 && win && win->Valid() && sub.Valid());
    PubSeq(*win, 901);
    WaitSeq(sub, 901);
  }
  {
    ScopedTopicName topic("linux_shm_proc_create");
    const auto cfg = MakeConfig(4, 2, 4);
    PipeSignal start(true), exit_p(true), done(true);
    pid_t p[2]{};
    for (int i = 0; i < 2; ++i)
    {
      p[i] = ForkChild(
          [&]()
          {
            start.CloseWrite();
            exit_p.CloseWrite();
            done.CloseRead();
            start.WaitEof();
            SharedTopic pub(topic, cfg);
            uint8_t st =
                pub.Valid() ? 1U : (pub.GetError() == LibXR::ErrorCode::BUSY ? 2U : 3U);
            if (!done.Send(st))
            {
              _exit(72);
            }
            exit_p.WaitEof();
            _exit(0);
          });
    }
    start.CloseRead();
    exit_p.CloseRead();
    done.CloseWrite();
    start.CloseWrite();
    uint8_t s0 = 0, s1 = 0;
    TEST_ASSERT(done.Wait(&s0) && done.Wait(&s1) && (s0 + s1 == 3U) &&
                (s0 == 1U || s0 == 2U));
    exit_p.CloseWrite();
    ExpectChildExit(p[0]);
    ExpectChildExit(p[1]);
  }
  struct StaleCase
  {
    const char* prefix;
    size_t size;
  };
  for (const auto& sc : std::array<StaleCase, 2>{
           {{"linux_shm_stale_zero", 0U}, {"linux_shm_stale_unset", 256U}}})
  {
    ScopedTopicName topic(sc.prefix);
    const int fd = shm_open(BuildDefaultDomainShmName(topic).c_str(),
                            O_CREAT | O_EXCL | O_RDWR, 0600);
    TEST_ASSERT(fd >= 0);
    if (sc.size > 0U)
    {
      TEST_ASSERT(ftruncate(fd, static_cast<off_t>(sc.size)) == 0);
    }
    close(fd);
    SharedSubscriber stale(topic);
    SharedTopic rec(topic, MakeConfig(4, 2, 4));
    SharedSubscriber fresh(topic);
    TEST_ASSERT(!stale.Valid() && rec.Valid() && fresh.Valid());
    PubSeq(rec, 902);
    WaitSeq(fresh, 902);
  }
}

void RunConcurrentAttachDetachPublishScenario()
{
  ScopedTopicName topic("linux_shm_snapshot_pub");
  SharedTopic pub(topic, MakeConfig(8, 4, 4));
  TEST_ASSERT(pub.Valid());
  std::atomic<uint32_t> stop{0U};
  std::atomic<uint64_t> rx_total{0ULL};
  auto churn = [&](LibXR::LinuxSharedSubscriberMode mode)
  {
    while (!stop.load())
    {
      SharedSubscriber sub(topic, mode);
      if (!sub.Valid())
      {
        continue;
      }
      for (int k = 0; k < 4; ++k)
      {
        SharedData item;
        if (sub.Wait(item, 1) == LibXR::ErrorCode::OK)
        {
          TEST_ASSERT(item.GetData() != nullptr);
          AssertFrame(*item.GetData(), item.GetData()->seq);
          rx_total.fetch_add(1ULL, std::memory_order_relaxed);
        }
      }
    }
  };
  std::thread t_drop(churn, LibXR::LinuxSharedSubscriberMode::BROADCAST_DROP_OLD),
      t_rr(churn, LibXR::LinuxSharedSubscriberMode::BALANCE_RR);
  IPCFrame f = {};
  for (uint32_t s = 1; s <= 400; ++s)
  {
    FillFrame(f, s);
    const auto ans = pub.Publish(f);
    TEST_ASSERT(ans == LibXR::ErrorCode::OK || ans == LibXR::ErrorCode::FULL);
    if ((s % 20U) == 0U)
    {
      usleep(500);
    }
  }
  stop.store(1U);
  t_drop.join();
  t_rr.join();
  TEST_ASSERT(rx_total.load() > 0ULL);
  VerifyAllSlotsReclaimable(pub, 8);
}

void RunPthreadExitLeaderLiveWorkerScenario()
{
  ScopedTopicName topic("linux_shm_pthread_exit");
  SharedTopic pub(topic, MakeConfig(1, 1, 2));
  TEST_ASSERT(pub.Valid());
  PipeSignal ack(true);
  pid_t child = ForkChild(
      [&]()
      {
        ack.CloseRead();
        struct Ctx
        {
          SharedSubscriber sub;
          SharedData held;
          int ack_fd;
        };
        auto* c = new Ctx{SharedSubscriber(topic), SharedData(), ack.ReleaseWrite()};
        if (!c->sub.Valid() || c->sub.Wait(c->held, LONG_WAIT_MS) != LibXR::ErrorCode::OK)
        {
          return 81;
        }
        pthread_t w;
        auto fn = [](void* arg) -> void*
        {
          auto* ctx = static_cast<Ctx*>(arg);
          uint8_t b = 1U;
          const ssize_t wr = write(ctx->ack_fd, &b, 1);
          close(ctx->ack_fd);
          if (wr != 1)
          {
            _exit(83);
          }
          usleep(120000);
          ctx->held.Reset();
          ctx->sub.Reset();
          delete ctx;
          return nullptr;
        };
        if (pthread_create(&w, nullptr, fn, c) != 0)
        {
          return 82;
        }
        pthread_detach(w);
        pthread_exit(nullptr);
      });
  ack.CloseWrite();
  WaitForSubscriberNum(pub, 1);
  PubSeq(pub, 950);
  TEST_ASSERT(ack.Wait());
  usleep(40000);
  SharedData probe;
  TEST_ASSERT(pub.CreateData(probe) == LibXR::ErrorCode::FULL);
  ExpectChildExit(child);
  VerifyAllSlotsReclaimable(pub, 1);
}

void RunBoundedWaitAndMultiReclaimerScenarios()
{
  {
    ScopedTopicName topic("linux_shm_bounded_wait");
    SharedTopic pub(topic, MakeConfig(4, 1, 2));
    SharedSubscriber sub(topic, LibXR::LinuxSharedSubscriberMode::BROADCAST_DROP_OLD);
    TEST_ASSERT(pub.Valid() && sub.Valid());
    std::atomic<uint32_t> stop{0U};
    std::thread prod(
        [&]()
        {
          for (uint32_t s = 1; !stop.load(); ++s)
          {
            IPCFrame tx{};
            FillFrame(tx, s);
            (void)pub.Publish(tx);
          }
        });
    for (int i = 0; i < 100; ++i)
    {
      SharedData item;
      const auto ans = sub.Wait(item, (i % 2 == 0) ? 0U : 2U);
      TEST_ASSERT(ans == LibXR::ErrorCode::OK || ans == LibXR::ErrorCode::TIMEOUT);
      if (ans == LibXR::ErrorCode::OK)
      {
        AssertFrame(*item.GetData(), item.GetData()->seq);
      }
    }
    stop.store(1U);
    prod.join();
    sub.Reset();
    VerifyAllSlotsReclaimable(pub, 4);
  }
  {
    ScopedTopicName topic("linux_shm_multi_reclaim");
    SharedTopic pub(topic, MakeConfig(2, 2, 2));
    TEST_ASSERT(pub.Valid());
    for (int c = 0; c < 2; ++c)
    {
      ExpectChildExit(ForkChild(
          [&]()
          {
            SharedSubscriber sub(topic);
            _exit(sub.Valid() ? 0 : 91);
          }));
    }
    std::latch gate(2);
    std::thread ths[2];
    for (int i = 0; i < 2; ++i)
    {
      ths[i] = std::thread(
          [&]()
          {
            gate.arrive_and_wait();
            TEST_ASSERT(SharedSubscriber(topic).Valid());
          });
    }
    ths[0].join();
    ths[1].join();
    VerifyAllSlotsReclaimable(pub, 2);
  }
  {
    ScopedTopicName topic("linux_shm_rr_exit_mixed");
    SharedTopic pub(topic, MakeConfig(8, 4, 8));
    SharedSubscriber bc(topic, LibXR::LinuxSharedSubscriberMode::BROADCAST_FULL);
    TEST_ASSERT(pub.Valid() && bc.Valid());
    ExpectChildExit(ForkChild(
        [&]()
        {
          SharedSubscriber rr_sub(topic, LibXR::LinuxSharedSubscriberMode::BALANCE_RR);
          _exit(rr_sub.Valid() ? 0 : 92);
        }));
    PubSeq(pub, 1001);
    TEST_ASSERT(pub.GetPublishFailedNum() == 0U && bc.GetPendingNum() == 1U &&
                bc.Wait(SHORT_WAIT_MS) == LibXR::ErrorCode::OK);
    AssertFrame(*bc.GetData(), 1001);
    bc.Release();
    bc.Reset();
    SharedSubscriber rr(topic, LibXR::LinuxSharedSubscriberMode::BALANCE_RR);
    TEST_ASSERT(rr.Valid());
    rr.Reset();
    PubSeq(pub, 1002);
    TEST_ASSERT(pub.GetPublishFailedNum() == 0U);
    VerifyAllSlotsReclaimable(pub, 8);
  }
}

void RunInvalidConfigAndForkCleanupScenarios()
{
  {
    ScopedTopicName topic("linux_shm_bad_cfg");
    const std::string shm = BuildDefaultDomainShmName(topic);
    for (const auto& cfg :
         std::array<LibXR::LinuxSharedTopicConfig, 3>{{{0, 1, 2}, {4, 0, 4}, {4, 1, 1}}})
    {
      SharedTopic bad(topic, cfg);
      errno = 0;
      TEST_ASSERT(!bad.Valid() && bad.GetError() == LibXR::ErrorCode::ARG_ERR &&
                  shm_open(shm.c_str(), O_RDONLY, 0600) < 0 && errno == ENOENT);
    }
    SharedTopic pub(topic, MakeConfig(4, 2, 4)), bad_dup(topic, MakeConfig(0, 1, 2)),
        attach(topic);
    TEST_ASSERT(pub.Valid() && !bad_dup.Valid() &&
                bad_dup.GetError() == LibXR::ErrorCode::ARG_ERR && attach.Valid());

    PipeSignal ready(true);
    pid_t child = ForkChild(
        [&]()
        {
          ready.CloseRead();
          SharedSubscriber sub(attach);
          SharedData rx;
          if (!sub.Valid() || !ready.Send(1U))
          {
            return 93;
          }
          ready.CloseWrite();
          return (sub.Wait(rx, LONG_WAIT_MS) == LibXR::ErrorCode::OK && rx.Valid() &&
                  rx.GetData()->seq == 2026U)
                     ? 0
                     : 94;
        });
    ready.CloseWrite();
    TEST_ASSERT(ready.Wait());
    PubSeq(pub, 2026U);
    ExpectChildExit(child);
    VerifyAllSlotsReclaimable(pub, 4);
  }
  {
    ScopedTopicName topic("linux_shm_fork_iso");
    SharedTopic pub(topic, MakeConfig(4, 2, 4));
    SharedSubscriber sub(topic, LibXR::LinuxSharedSubscriberMode::BROADCAST_FULL);
    TEST_ASSERT(pub.Valid() && sub.Valid());
    PubSeq(pub, 3001U);
    PubSeq(pub, 3002U);
    PubSeq(pub, 3003U);
    SharedData held, draft, probe;
    TEST_ASSERT(sub.Wait(held, SHORT_WAIT_MS) == LibXR::ErrorCode::OK && held.Valid() &&
                sub.Wait(SHORT_WAIT_MS) == LibXR::ErrorCode::OK &&
                sub.GetPendingNum() == 1U &&
                pub.CreateData(draft) == LibXR::ErrorCode::OK && draft.Valid());
    ExpectChildExit(ForkChild(
        [&]()
        {
          const bool ok = !sub.Valid() && !held.Valid() && !draft.Valid() &&
                          sub.Wait(0U) == LibXR::ErrorCode::STATE_ERR;
          held.Reset();
          sub.Reset();
          draft.Reset();
          return ok ? 0 : 95;
        }));
    TEST_ASSERT(sub.Valid() && pub.GetSubscriberNum() == 1U && held.Valid() &&
                sub.GetPendingNum() == 1U && draft.Valid() &&
                pub.CreateData(probe) == LibXR::ErrorCode::FULL);
    AssertFrame(*held.GetData(), 3001U);
    AssertFrame(*sub.GetData(), 3002U);
    draft.Reset();
    held.Reset();
    TEST_ASSERT(sub.Wait(SHORT_WAIT_MS) == LibXR::ErrorCode::OK);
    AssertFrame(*sub.GetData(), 3003U);
    sub.Release();
    sub.Reset();
    VerifyAllSlotsReclaimable(pub, 4);

    SharedSubscriber sub2(topic, LibXR::LinuxSharedSubscriberMode::BROADCAST_FULL);
    SharedData det;
    TEST_ASSERT(sub2.Valid() && (PubSeq(pub, 3004U), true) &&
                sub2.Wait(det, SHORT_WAIT_MS) == LibXR::ErrorCode::OK && det.Valid());
    sub2.Reset();
    ExpectChildExit(ForkChild(
        [&]()
        {
          const bool ok = !det.Valid();
          det.Reset();
          return ok ? 0 : 97;
        }));
    AssertFrame(*det.GetData(), 3004U);
    SharedData e0, e1, e2;
    TEST_ASSERT(det.Valid() && pub.CreateData(e0) == LibXR::ErrorCode::OK &&
                pub.CreateData(e1) == LibXR::ErrorCode::OK &&
                pub.CreateData(e2) == LibXR::ErrorCode::OK &&
                pub.CreateData(probe) == LibXR::ErrorCode::FULL);
  }
}

void RunNonDefaultConstructiblePayloadScenario()
{
  struct NoDefaultFrame
  {
    uint32_t seq;
    NoDefaultFrame() = delete;
    explicit NoDefaultFrame(uint32_t s) : seq(s) {}
  };
  static_assert(std::is_trivially_copyable_v<NoDefaultFrame> &&
                !std::is_default_constructible_v<NoDefaultFrame>);
  using NoDefTopic = LibXR::LinuxSharedTopic<NoDefaultFrame>;
  ScopedTopicName topic("linux_shm_no_def");
  {
    NoDefTopic pub(topic, {4, 1, 4});
    typename NoDefTopic::Subscriber sub(topic);
    typename NoDefTopic::SharedData rx, slot;
    TEST_ASSERT(pub.Valid() && sub.Valid() &&
                pub.Publish(NoDefaultFrame(4242U)) == LibXR::ErrorCode::OK &&
                sub.Wait(rx, SHORT_WAIT_MS) == LibXR::ErrorCode::OK && rx.Valid() &&
                rx.GetData()->seq == 4242U &&
                pub.Publish(NoDefaultFrame(4243U), LibXR::MicrosecondTimestamp(1234U)) ==
                    LibXR::ErrorCode::OK &&
                sub.Wait(rx, SHORT_WAIT_MS) == LibXR::ErrorCode::OK &&
                rx.GetData()->seq == 4243U &&
                rx.GetTimestamp() == LibXR::MicrosecondTimestamp(1234U) &&
                pub.CreateData(slot) == LibXR::ErrorCode::OK);
    std::construct_at(slot.GetData(), 4244U);
    TEST_ASSERT(pub.Publish(slot) == LibXR::ErrorCode::OK &&
                sub.Wait(rx, SHORT_WAIT_MS) == LibXR::ErrorCode::OK &&
                rx.GetData()->seq == 4244U);
  }
}

}  // namespace
}  // namespace LinuxShmTopicTest

void test_linux_shm_topic()
{
  LinuxShmTopicTest::RunAttachQueueScenarios();
  LinuxShmTopicTest::RunLifecycleScenarios();
  LinuxShmTopicTest::RunBalanceRoundRobinScenarios();
  LinuxShmTopicTest::RunMixedModeScenarios();
  LinuxShmTopicTest::RunCrossProcessScenarios();
  LinuxShmTopicTest::RunQueueNumTwoWraparoundStressScenario();
  LinuxShmTopicTest::RunSharedDataOutlivesNameSubscriberScenario();
  LinuxShmTopicTest::RunMultiWaitDeadSubscriberReclaimScenario();
  LinuxShmTopicTest::RunConcurrentCreatorConvergenceAndStaleInitScenario();
  LinuxShmTopicTest::RunConcurrentAttachDetachPublishScenario();
  LinuxShmTopicTest::RunPthreadExitLeaderLiveWorkerScenario();
  LinuxShmTopicTest::RunBoundedWaitAndMultiReclaimerScenarios();
  LinuxShmTopicTest::RunInvalidConfigAndForkCleanupScenarios();
  LinuxShmTopicTest::RunNonDefaultConstructiblePayloadScenario();
}
