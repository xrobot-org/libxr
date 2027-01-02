/**
 * @file test_linux_shm_topic.cpp
 * @brief 共享 Topic 功能测试入口 / Shared Topic functional test entry.
 */

#include <fcntl.h>
#include <pthread.h>
#include <signal.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <cinttypes>
#include <cstdio>
#include <cstdlib>
#include <latch>
#include <memory>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

#include "crc.hpp"
#include "libxr_def.hpp"
#include "linux_shared_topic.hpp"
#include "message.hpp"
#include "test_assert.hpp"
#include "thread.hpp"

namespace
{
constexpr uint32_t SHORT_WAIT_MS = 100, LONG_WAIT_MS = 2000;

struct IPCFrame
{
  uint32_t seq = 0, checksum = 0;
  std::array<uint8_t, 128> payload = {};
};

using SharedTopic = LibXR::LinuxSharedTopic<IPCFrame>;
using SharedData = SharedTopic::Data;
using SharedSubscriber = SharedTopic::SyncSubscriber;

uint32_t ComputeChecksum(const IPCFrame& f)
{
  uint32_t sum = f.seq;
  for (uint8_t b : f.payload)
  {
    sum = sum * 131U + b;
  }
  return sum;
}

void FillFrame(IPCFrame& f, uint32_t seq)
{
  f.seq = seq;
  for (size_t i = 0; i < f.payload.size(); ++i)
  {
    f.payload[i] = static_cast<uint8_t>((seq + i * 3U) & 0xFFU);
  }
  f.checksum = ComputeChecksum(f);
}

void AssertFrame(const IPCFrame& f, uint32_t seq)
{
  TEST_ASSERT(f.seq == seq && f.checksum == ComputeChecksum(f));
}

void PubSeq(SharedTopic& pub, uint32_t seq)
{
  IPCFrame f{};
  FillFrame(f, seq);
  TEST_ASSERT(pub.Publish(f) == LibXR::ErrorCode::OK);
}

void WaitSeq(SharedSubscriber& sub, uint32_t seq)
{
  SharedData rx;
  TEST_ASSERT(sub.Wait(rx, SHORT_WAIT_MS) == LibXR::ErrorCode::OK);
  AssertFrame(*rx.GetData(), seq);
}

void MakeTopicName(char* buf, size_t sz, const char* prefix)
{
  std::snprintf(buf, sz, "%s_%d", prefix, static_cast<int>(getpid()));
}

struct ScopedTopicName
{
  char name[96] = {};
  explicit ScopedTopicName(const char* prefix)
  {
    MakeTopicName(name, sizeof(name), prefix);
    UNUSED(SharedTopic::Remove(name));
  }
  ~ScopedTopicName() { UNUSED(SharedTopic::Remove(name)); }
  operator const char*() const { return name; }
};

struct PipeSignal
{
  int fds[2] = {-1, -1};
  PipeSignal() = default;
  explicit PipeSignal(bool init)
  {
    if (init)
    {
      Init();
    }
  }
  static void Close(int& fd)
  {
    if (fd >= 0)
    {
      close(fd);
      fd = -1;
    }
  }
  void Init() { TEST_ASSERT(pipe(fds) == 0); }
  void CloseRead() { Close(fds[0]); }
  void CloseWrite() { Close(fds[1]); }
  int ReleaseWrite()
  {
    int fd = fds[1];
    fds[1] = -1;
    return fd;
  }
  bool Send(uint8_t v = 1U) const { return write(fds[1], &v, 1) == 1; }
  bool Wait(uint8_t* out = nullptr) const
  {
    uint8_t b = 0;
    if (read(fds[0], &b, 1) != 1)
    {
      return false;
    }
    if (out)
    {
      *out = b;
    }
    return true;
  }
  void WaitEof() const
  {
    uint8_t b;
    while (read(fds[0], &b, 1) > 0)
    {
    }
  }
  ~PipeSignal()
  {
    CloseRead();
    CloseWrite();
  }
};

LibXR::LinuxSharedTopicConfig MakeConfig(uint32_t s, uint32_t sub, uint32_t q)
{
  return {s, sub, q};
}

void VerifyAllSlotsReclaimable(SharedTopic& pub, uint32_t slot_num)
{
  std::vector<SharedData> held(slot_num);
  for (uint32_t i = 0; i < slot_num; ++i)
  {
    TEST_ASSERT(pub.CreateData(held[i]) == LibXR::ErrorCode::OK);
  }
  SharedData extra;
  TEST_ASSERT(pub.CreateData(extra) == LibXR::ErrorCode::FULL);
}

template <typename TopicT>
void WaitForSubscriberNum(TopicT& topic, uint32_t expected)
{
  for (int r = 0; r < 200 && topic.GetSubscriberNum() < expected; ++r)
  {
    usleep(10000);
  }
  TEST_ASSERT(topic.GetSubscriberNum() == expected);
}

void ExpectChildExit(pid_t child, int code = 0)
{
  int st = 0;
  TEST_ASSERT(waitpid(child, &st, 0) == child && WIFEXITED(st) &&
              WEXITSTATUS(st) == code);
}

template <typename Fn>
pid_t ForkChild(Fn fn)
{
  pid_t p = fork();
  TEST_ASSERT(p >= 0);
  if (p == 0)
  {
    if constexpr (std::is_void_v<decltype(fn())>)
    {
      fn();
      _exit(0);
    }
    else
    {
      _exit(fn());
    }
  }
  return p;
}

void RunAttachQueueScenarios()
{
  {
    ScopedTopicName topic("linux_shm_local");
    SharedTopic pub(topic, MakeConfig(2, 2, 4)), attach_only(topic);
    SharedSubscriber sub(topic);
    SharedData attach_data, d2;
    TEST_ASSERT(pub.Valid() && sub.Valid() && pub.GetSubscriberNum() == 1 &&
                attach_only.Valid() &&
                attach_only.CreateData(attach_data) == LibXR::ErrorCode::STATE_ERR);

    for (uint32_t i = 0; i < 2; ++i)
    {
      SharedData d;
      TEST_ASSERT(pub.CreateData(d) == LibXR::ErrorCode::OK);
      FillFrame(*d.GetData(), 100U + i);
      TEST_ASSERT(pub.Publish(d, LibXR::MicrosecondTimestamp(101000ULL + i * 1000ULL)) ==
                  LibXR::ErrorCode::OK);
    }
    TEST_ASSERT(pub.CreateData(d2) == LibXR::ErrorCode::FULL &&
                sub.Wait(SHORT_WAIT_MS) == LibXR::ErrorCode::OK);
    AssertFrame(*sub.GetData(), 100);
    TEST_ASSERT(static_cast<uint64_t>(sub.GetTimestamp()) == 101000ULL);
    sub.GetData()->seq = 1000;
    TEST_ASSERT(sub.GetData()->seq == 1000 && sub.GetPendingNum() == 1);
    sub.Release();

    TEST_ASSERT(pub.CreateData(d2) == LibXR::ErrorCode::OK);
    FillFrame(*d2.GetData(), 102);
    TEST_ASSERT(pub.Publish(d2, LibXR::MicrosecondTimestamp(103000ULL)) ==
                LibXR::ErrorCode::OK);
    for (uint32_t i = 0; i < 2; ++i)
    {
      TEST_ASSERT(sub.Wait(SHORT_WAIT_MS) == LibXR::ErrorCode::OK &&
                  static_cast<uint64_t>(sub.GetTimestamp()) == 102000ULL + i * 1000ULL);
      AssertFrame(*sub.GetData(), 101U + i);
      sub.Release();
    }
    TEST_ASSERT(sub.GetPendingNum() == 0 && sub.Wait(2) == LibXR::ErrorCode::TIMEOUT);

    std::thread next_pub(
        [&]()
        {
          LibXR::Thread::Sleep(10);
          PubSeq(pub, 103);
        });
    TEST_ASSERT(sub.Wait(LONG_WAIT_MS) == LibXR::ErrorCode::OK);
    next_pub.join();
    AssertFrame(*sub.GetData(), 103);
    sub.Release();
    TEST_ASSERT(sub.Wait(2) == LibXR::ErrorCode::TIMEOUT);
  }

  struct QueueModeCase
  {
    const char* name;
    LibXR::LinuxSharedSubscriberMode mode;
    LibXR::ErrorCode third_err;
    uint32_t fail_num, first_seq, first_frame;
  };
  for (const auto& c : std::array<QueueModeCase, 2>{{
           {"linux_shm_queue", LibXR::LinuxSharedSubscriberMode::BROADCAST_FULL,
            LibXR::ErrorCode::FULL, 1U, 1U, 201U},
           {"linux_shm_drop_old", LibXR::LinuxSharedSubscriberMode::BROADCAST_DROP_OLD,
            LibXR::ErrorCode::OK, 0U, 2U, 212U},
       }})
  {
    ScopedTopicName topic(c.name);
    SharedTopic pub(topic, MakeConfig(8, 1, 3));
    SharedSubscriber sub(topic, c.mode);
    TEST_ASSERT(pub.Valid() && sub.Valid());
    const uint32_t base = (c.first_frame / 10U) * 10U + 1U;
    IPCFrame f = {};
    for (uint32_t i = 0; i < 3; ++i)
    {
      FillFrame(f, base + i);
      TEST_ASSERT(pub.Publish(f) == (i < 2U ? LibXR::ErrorCode::OK : c.third_err));
    }
    TEST_ASSERT(sub.GetPendingNum() == 2 && sub.GetDropNum() == 1 &&
                pub.GetPublishFailedNum() == c.fail_num);
    for (uint32_t i = 0; i < 2; ++i)
    {
      SharedData rx;
      TEST_ASSERT(sub.Wait(rx, SHORT_WAIT_MS) == LibXR::ErrorCode::OK &&
                  rx.GetSequence() == c.first_seq + i);
      AssertFrame(*rx.GetData(), c.first_frame + i);
      if (i == 0 && c.mode == LibXR::LinuxSharedSubscriberMode::BROADCAST_FULL)
      {
        const SharedData& crx = rx;
        crx.GetData()->seq = 1201;
        TEST_ASSERT(crx.GetData()->seq == 1201);
      }
    }
  }

  {
    ScopedTopicName topic("linux_shm_publish_retry");
    SharedTopic pub(topic, MakeConfig(4, 1, 4));
    SharedSubscriber sub(topic);
    TEST_ASSERT(pub.Valid() && sub.Valid());
    SharedData held, data, rx;
    PubSeq(pub, 301);
    TEST_ASSERT(sub.Wait(held, SHORT_WAIT_MS) == LibXR::ErrorCode::OK);
    AssertFrame(*held.GetData(), 301);
    PubSeq(pub, 302);
    PubSeq(pub, 303);
    PubSeq(pub, 304);
    TEST_ASSERT(pub.CreateData(data) == LibXR::ErrorCode::FULL && !data.Valid());
    held.Reset();
    TEST_ASSERT(pub.CreateData(data) == LibXR::ErrorCode::OK);
    FillFrame(*data.GetData(), 305);
    TEST_ASSERT(pub.Publish(data) == LibXR::ErrorCode::FULL && !data.Valid() &&
                pub.GetPublishFailedNum() == 1 &&
                pub.Publish(data) == LibXR::ErrorCode::STATE_ERR &&
                pub.GetPublishFailedNum() == 1);
    WaitSeq(sub, 302);
    PubSeq(pub, 305);
    WaitSeq(sub, 303);
    WaitSeq(sub, 304);
    WaitSeq(sub, 305);
    TEST_ASSERT(sub.GetPendingNum() == 0);
  }
}

void RunCrossProcessScenarios()
{
  {
    ScopedTopicName topic("linux_shm_fork");
    SharedTopic pub(topic, MakeConfig(64, 4, 64));
    TEST_ASSERT(pub.Valid());

    pid_t child = ForkChild(
        [&]()
        {
          SharedSubscriber sub(topic);
          if (!sub.Valid())
          {
            return 2;
          }
          for (uint32_t seq = 1; seq <= 32; ++seq)
          {
            SharedData rx;
            if (sub.Wait(rx, LONG_WAIT_MS) != LibXR::ErrorCode::OK)
            {
              return 3;
            }
            const IPCFrame* f = rx.GetData();
            if (!f || rx.GetSequence() != seq || f->seq != seq ||
                f->checksum != ComputeChecksum(*f))
            {
              return 5;
            }
          }
          return 0;
        });
    WaitForSubscriberNum(pub, 1);
    for (uint32_t seq = 1; seq <= 32; ++seq)
    {
      PubSeq(pub, seq);
    }
    ExpectChildExit(child);
  }

  // 64 KiB cross-process slow-subscriber overload & recovery smoke (from bench_overload).
  struct BigFrame
  {
    uint32_t seq = 0;
    std::array<uint8_t, 65536> payload = {};
  };
  using BigTopic = LibXR::LinuxSharedTopic<BigFrame>;
  char big_name[96] = {};
  MakeTopicName(big_name, sizeof(big_name), "linux_shm_big_overload");
  UNUSED(BigTopic::Remove(big_name));
  {
    BigTopic pub(big_name, MakeConfig(16, 1, 4));
    TEST_ASSERT(pub.Valid());
    PipeSignal done(true);
    pid_t child = ForkChild(
        [&]()
        {
          done.CloseWrite();
          BigTopic::SyncSubscriber sub(big_name,
                                       LibXR::LinuxSharedSubscriberMode::BROADCAST_FULL);
          if (!sub.Valid())
          {
            return 11;
          }
          uint32_t last = 0;
          BigTopic::Data rx;
          while (sub.Wait(rx, 50) == LibXR::ErrorCode::OK)
          {
            const BigFrame* f = rx.GetData();
            if (!f || f->seq <= last || f->payload[0] != static_cast<uint8_t>(f->seq) ||
                f->payload.back() != static_cast<uint8_t>(f->seq ^ 0x5AU))
            {
              return 12;
            }
            last = f->seq;
            rx.Reset();
            usleep(200);
          }
          return last > 0 ? 0 : 13;
        });
    done.CloseRead();
    WaitForSubscriberNum(pub, 1);
    uint32_t ok_cnt = 0;
    for (uint32_t seq = 1; seq <= 32; ++seq)
    {
      BigTopic::Data tx;
      if (pub.CreateData(tx) == LibXR::ErrorCode::OK)
      {
        tx.GetData()->seq = seq;
        tx.GetData()->payload[0] = static_cast<uint8_t>(seq);
        tx.GetData()->payload.back() = static_cast<uint8_t>(seq ^ 0x5AU);
        const auto ans = pub.Publish(tx);
        TEST_ASSERT(ans == LibXR::ErrorCode::OK || ans == LibXR::ErrorCode::FULL);
        ok_cnt += (ans == LibXR::ErrorCode::OK);
      }
    }
    TEST_ASSERT(ok_cnt > 0);
    done.CloseWrite();
    ExpectChildExit(child);
  }
  UNUSED(BigTopic::Remove(big_name));
}

void RunLifecycleScenarios()
{
  {
    ScopedTopicName topic("linux_shm_takeover");
    const auto cfg = MakeConfig(4, 1, 4);
    ExpectChildExit(ForkChild(
        [&]()
        {
          SharedTopic pub(topic, cfg);
          if (!pub.Valid())
          {
            _exit(21);
          }
          PubSeq(pub, 150);
          _exit(0);  // Exit without ~SharedTopic() to simulate crash.
        }));
    SharedTopic pub(topic, cfg);
    TEST_ASSERT(pub.Valid());
    PubSeq(pub, 151);
  }
  {
    ScopedTopicName topic("linux_shm_ref");
    SharedTopic pub(topic, MakeConfig(1, 2, 4));
    SharedSubscriber sa(topic), sb(topic);
    TEST_ASSERT(pub.Valid() && sa.Valid() && sb.Valid());
    PubSeq(pub, 301);
    TEST_ASSERT(sa.Wait(SHORT_WAIT_MS) == LibXR::ErrorCode::OK &&
                sb.Wait(SHORT_WAIT_MS) == LibXR::ErrorCode::OK);
    AssertFrame(*sa.GetData(), 301);
    AssertFrame(*sb.GetData(), 301);
    sa.Release();

    SharedData blocked;
    TEST_ASSERT(pub.CreateData(blocked) == LibXR::ErrorCode::FULL);
    sb.Release();
    TEST_ASSERT(pub.CreateData(blocked) == LibXR::ErrorCode::OK);
    FillFrame(*blocked.GetData(), 302);
    TEST_ASSERT(pub.Publish(blocked) == LibXR::ErrorCode::OK &&
                sa.Wait(SHORT_WAIT_MS) == LibXR::ErrorCode::OK &&
                sb.Wait(SHORT_WAIT_MS) == LibXR::ErrorCode::OK);
    AssertFrame(*sa.GetData(), 302);
    AssertFrame(*sb.GetData(), 302);
    sa.Release();
    sb.Release();
  }
  {
    ScopedTopicName topic("linux_shm_dead_sub");
    SharedTopic pub(topic, MakeConfig(2, 1, 4));
    TEST_ASSERT(pub.Valid());
    PipeSignal ack(true), cmd(true);

    pid_t child = ForkChild(
        [&]()
        {
          ack.CloseRead();
          cmd.CloseWrite();
          SharedSubscriber sub(topic);
          SharedData rx;
          if (!sub.Valid() || sub.Wait(rx, LONG_WAIT_MS) != LibXR::ErrorCode::OK ||
              !ack.Send(0xA5) || !cmd.Wait())
          {
            _exit(11);
          }
          _exit(0);  // Exit without ~SharedSubscriber() to simulate crash.
        });
    ack.CloseWrite();
    cmd.CloseRead();
    WaitForSubscriberNum(pub, 1);
    PubSeq(pub, 401);
    TEST_ASSERT(ack.Wait());
    PubSeq(pub, 402);
    TEST_ASSERT(cmd.Send(0x5A));
    ExpectChildExit(child);

    TEST_ASSERT(pub.GetSubscriberNum() == 1);
    VerifyAllSlotsReclaimable(pub, 2);
    TEST_ASSERT(pub.GetSubscriberNum() == 0);
  }
}

void RunBalanceRoundRobinScenarios()
{
  {
    ScopedTopicName topic("linux_shm_bal_rr");
    SharedTopic pub(topic, MakeConfig(4, 2, 4));
    SharedSubscriber sub_a(topic, LibXR::LinuxSharedSubscriberMode::BALANCE_RR),
        sub_b(topic, LibXR::LinuxSharedSubscriberMode::BALANCE_RR);
    TEST_ASSERT(pub.Valid() && sub_a.Valid() && sub_b.Valid());
    for (uint32_t s = 351; s <= 354; ++s)
    {
      PubSeq(pub, s);
    }
    for (uint32_t i = 0; i < 2; ++i)
    {
      SharedData ra, rb;
      TEST_ASSERT(sub_a.Wait(ra, SHORT_WAIT_MS) == LibXR::ErrorCode::OK &&
                  sub_b.Wait(rb, SHORT_WAIT_MS) == LibXR::ErrorCode::OK &&
                  ra.GetData()->seq == 351U + i * 2U &&
                  rb.GetData()->seq == 352U + i * 2U);
    }
  }
  {
    ScopedTopicName topic("linux_shm_bal_rr_dead");
    SharedTopic pub(topic, MakeConfig(8, 2, 4));
    TEST_ASSERT(pub.Valid());
    PipeSignal ack(true), cmd(true);

    pid_t child = ForkChild(
        [&]()
        {
          ack.CloseRead();
          cmd.CloseWrite();
          SharedSubscriber sub(topic, LibXR::LinuxSharedSubscriberMode::BALANCE_RR);
          SharedData d;
          if (!sub.Valid() || sub.Wait(d, LONG_WAIT_MS) != LibXR::ErrorCode::OK ||
              d.GetData()->seq != 361U || !ack.Send(1U) || !cmd.Wait())
          {
            _exit(41);
          }
          _exit(0);  // Exit without ~SharedSubscriber() to simulate crash.
        });
    ack.CloseWrite();
    cmd.CloseRead();
    WaitForSubscriberNum(pub, 1);

    PubSeq(pub, 361);
    TEST_ASSERT(ack.Wait());
    SharedSubscriber alive(topic, LibXR::LinuxSharedSubscriberMode::BALANCE_RR);
    TEST_ASSERT(alive.Valid());
    WaitForSubscriberNum(pub, 2);
    TEST_ASSERT(cmd.Send(0xA5));
    ExpectChildExit(child);

    for (uint32_t s : {362U, 363U})
    {
      PubSeq(pub, s);
      SharedData rx;
      TEST_ASSERT(alive.Wait(rx, LONG_WAIT_MS) == LibXR::ErrorCode::OK &&
                  rx.GetData()->seq == s);
    }
  }
  {
    ScopedTopicName topic("linux_shm_bal_rr_skip_full");
    SharedTopic pub(topic, MakeConfig(8, 3, 2));
    SharedSubscriber sa(topic, LibXR::LinuxSharedSubscriberMode::BALANCE_RR),
        sb(topic, LibXR::LinuxSharedSubscriberMode::BALANCE_RR),
        sc(topic, LibXR::LinuxSharedSubscriberMode::BALANCE_RR);
    TEST_ASSERT(pub.Valid() && sa.Valid() && sb.Valid() && sc.Valid());
    PubSeq(pub, 371U);
    PubSeq(pub, 372U);
    PubSeq(pub, 373U);
    SharedData ra, rb0, rb1, rc;
    TEST_ASSERT(sb.Wait(rb0, SHORT_WAIT_MS) == LibXR::ErrorCode::OK &&
                rb0.GetData()->seq == 372);
    rb0.Reset();
    PubSeq(pub, 374);
    TEST_ASSERT(sa.Wait(ra, SHORT_WAIT_MS) == LibXR::ErrorCode::OK &&
                sb.Wait(rb1, SHORT_WAIT_MS) == LibXR::ErrorCode::OK &&
                sc.Wait(rc, SHORT_WAIT_MS) == LibXR::ErrorCode::OK &&
                ra.GetData()->seq == 371 && rb1.GetData()->seq == 374 &&
                rc.GetData()->seq == 373);
  }
}

void RunMixedModeScenarios()
{
  {
    char topic[96] = {};
    MakeTopicName(topic, sizeof(topic), "linux_shm_domain");
    LibXR::Topic::Domain domain_a("linux_shm_domain_a"), domain_b("linux_shm_domain_b");
    UNUSED(SharedTopic::Remove(topic, domain_a));
    UNUSED(SharedTopic::Remove(topic, domain_b));

    const auto cfg = MakeConfig(4, 1, 4);
    SharedTopic pub_a(topic, domain_a, cfg), pub_b(topic, "linux_shm_domain_b", cfg);
    SharedSubscriber sub_a(topic, "linux_shm_domain_a"), sub_b(topic, domain_b);
    TEST_ASSERT(pub_a.Valid() && pub_b.Valid() && sub_a.Valid() && sub_b.Valid());
    PubSeq(pub_a, 331);
    PubSeq(pub_b, 441);
    WaitSeq(sub_a, 331);
    WaitSeq(sub_b, 441);
    UNUSED(SharedTopic::Remove(topic, domain_a));
    UNUSED(SharedTopic::Remove(topic, domain_b));
  }
  {
    ScopedTopicName topic("linux_shm_mixed_modes");
    SharedTopic pub(topic, MakeConfig(8, 3, 4));
    SharedSubscriber sub_bc(topic),
        sub_rra(topic, LibXR::LinuxSharedSubscriberMode::BALANCE_RR),
        sub_rrb(topic, LibXR::LinuxSharedSubscriberMode::BALANCE_RR);
    TEST_ASSERT(pub.Valid() && sub_bc.Valid() && sub_rra.Valid() && sub_rrb.Valid());
    for (uint32_t s : {381U, 382U, 383U})
    {
      PubSeq(pub, s);
      WaitSeq(sub_bc, s);
    }
    WaitSeq(sub_rra, 381);
    WaitSeq(sub_rrb, 382);
    WaitSeq(sub_rra, 383);
  }
  {
    ScopedTopicName topic("linux_shm_rr_group_required");
    SharedTopic pub(topic, MakeConfig(4, 2, 2));
    SharedSubscriber sub_bc(topic),
        sub_rr(topic, LibXR::LinuxSharedSubscriberMode::BALANCE_RR);
    TEST_ASSERT(pub.Valid() && sub_bc.Valid() && sub_rr.Valid());
    PubSeq(pub, 391);
    IPCFrame f{};
    FillFrame(f, 392);
    TEST_ASSERT(pub.Publish(f) == LibXR::ErrorCode::FULL);
    WaitSeq(sub_bc, 391);
    WaitSeq(sub_rr, 391);
  }
}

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

void test_linux_shm_topic()
{
  RunAttachQueueScenarios();
  RunLifecycleScenarios();
  RunBalanceRoundRobinScenarios();
  RunMixedModeScenarios();
  RunCrossProcessScenarios();
  RunQueueNumTwoWraparoundStressScenario();
  RunSharedDataOutlivesNameSubscriberScenario();
  RunMultiWaitDeadSubscriberReclaimScenario();
  RunConcurrentCreatorConvergenceAndStaleInitScenario();
  RunConcurrentAttachDetachPublishScenario();
  RunPthreadExitLeaderLiveWorkerScenario();
  RunBoundedWaitAndMultiReclaimerScenarios();
  RunInvalidConfigAndForkCleanupScenarios();
  RunNonDefaultConstructiblePayloadScenario();
}
