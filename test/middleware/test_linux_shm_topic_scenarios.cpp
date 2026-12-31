/**
 * @file test_linux_shm_topic_ipc.cpp
 * @brief 共享 Topic 队列与跨进程测试 / Shared Topic queue and cross-process tests.
 */

#include <array>
#include <thread>

#include "linux_shm_topic_test_common.hpp"
#include "test_assert.hpp"

namespace LinuxShmTopicTest
{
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
}  // namespace LinuxShmTopicTest
