/**
 * @file test_linux_shm_topic.cpp
 * @brief 共享 Topic 功能测试入口 / Shared Topic functional test entry.
 *
 * 汇总 LinuxSharedTopic 的连接、生命周期、分发方式、并发健壮性和跨进程测试。
 * Run LinuxSharedTopic attachment, lifetime, delivery-mode, concurrency hardening and
 * cross-process tests.
 */

#include <fcntl.h>
#include <pthread.h>
#include <signal.h>
#include <sys/mman.h>
#include <unistd.h>

#include <atomic>
#include <cinttypes>
#include <cstdio>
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
  const std::string domain(SharedTopic::DEFAULT_DOMAIN_NAME);
  const std::string topic(topic_name);
  const uint32_t domain_crc32 = LibXR::CRC32::Calculate(domain.data(), domain.size());
  const uint32_t topic_len = static_cast<uint32_t>(topic.size());
  std::string key_material;
  key_material.reserve(sizeof(domain_crc32) + sizeof(topic_len) + topic_len);
  key_material.append(reinterpret_cast<const char*>(&domain_crc32), sizeof(domain_crc32));
  key_material.append(reinterpret_cast<const char*>(&topic_len), sizeof(topic_len));
  key_material.append(topic.data(), topic.size());
  const uint64_t name_key =
      LibXR::CRC64::Calculate(key_material.data(), key_material.size());

  char buffer[64] = {};
  std::snprintf(buffer, sizeof(buffer), "/libxr_ipc_%016" PRIx64, name_key);
  return std::string(buffer);
}

void VerifyAllSlotsReclaimable(SharedTopic& publisher, uint32_t slot_num)
{
  std::vector<SharedData> held(slot_num);
  for (uint32_t i = 0; i < slot_num; ++i)
  {
    TEST_ASSERT(publisher.CreateData(held[i]) == LibXR::ErrorCode::OK);
  }
  SharedData extra;
  TEST_ASSERT(publisher.CreateData(extra) == LibXR::ErrorCode::FULL);
}

struct PipeSignal
{
  int fds[2] = {-1, -1};

  void Init() { TEST_ASSERT(pipe(fds) == 0); }

  void CloseRead()
  {
    if (fds[0] >= 0)
    {
      close(fds[0]);
      fds[0] = -1;
    }
  }

  void CloseWrite()
  {
    if (fds[1] >= 0)
    {
      close(fds[1]);
      fds[1] = -1;
    }
  }

  int ReleaseWrite()
  {
    const int fd = fds[1];
    fds[1] = -1;
    return fd;
  }

  bool Send(uint8_t value = 1U) const
  {
    return write(fds[1], &value, sizeof(value)) == static_cast<ssize_t>(sizeof(value));
  }

  bool Wait(uint8_t* out = nullptr) const
  {
    uint8_t byte = 0U;
    if (read(fds[0], &byte, sizeof(byte)) != static_cast<ssize_t>(sizeof(byte)))
    {
      return false;
    }
    if (out != nullptr)
    {
      *out = byte;
    }
    return true;
  }

  void WaitEof() const
  {
    uint8_t byte = 0U;
    while (read(fds[0], &byte, sizeof(byte)) > 0)
    {
    }
  }

  ~PipeSignal()
  {
    CloseRead();
    CloseWrite();
  }
};

void RunQueueNumTwoWraparoundStressScenario()
{
  char topic_name[96] = {};
  MakeTopicName(topic_name, sizeof(topic_name), "linux_shm_q2_aba");
  UNUSED(SharedTopic::Remove(topic_name));

  {
    LibXR::LinuxSharedTopicConfig config;
    config.slot_num = 4;
    config.subscriber_num = 1;
    config.queue_num = 2;

    SharedTopic publisher(topic_name, config);
    TEST_ASSERT(publisher.Valid());

    SharedSubscriber subscriber(topic_name,
                                LibXR::LinuxSharedSubscriberMode::BROADCAST_DROP_OLD);
    TEST_ASSERT(subscriber.Valid());

    IPCFrame frame = {};
    for (uint32_t seq = 1; seq <= 300; ++seq)
    {
      FillFrame(frame, seq);
      TEST_ASSERT(publisher.Publish(frame) == LibXR::ErrorCode::OK);
    }
    TEST_ASSERT(subscriber.GetPendingNum() == 1);
    TEST_ASSERT(subscriber.GetDropNum() == 299);

    SharedData recv_data;
    TEST_ASSERT(subscriber.Wait(recv_data, SHORT_WAIT_MS) == LibXR::ErrorCode::OK);
    AssertFrame(*recv_data.GetData(), 300);
    recv_data.Reset();

    std::atomic<uint32_t> producer_done{0U};
    std::thread producer(
        [&]()
        {
          IPCFrame tx = {};
          for (uint32_t seq = 301; seq <= 700; ++seq)
          {
            FillFrame(tx, seq);
            TEST_ASSERT(publisher.Publish(tx) == LibXR::ErrorCode::OK);
          }
          producer_done.store(1U, std::memory_order_release);
        });

    uint32_t last_seq = 300;
    while (producer_done.load(std::memory_order_acquire) == 0U ||
           subscriber.GetPendingNum() > 0)
    {
      TEST_ASSERT(subscriber.GetPendingNum() <= 1);
      SharedData item;
      const LibXR::ErrorCode wait_ans = subscriber.Wait(item, 5);
      if (wait_ans == LibXR::ErrorCode::OK)
      {
        const IPCFrame* rx = item.GetData();
        TEST_ASSERT(rx != nullptr);
        TEST_ASSERT(rx->seq > last_seq);
        AssertFrame(*rx, rx->seq);
        last_seq = rx->seq;
      }
      else
      {
        TEST_ASSERT(wait_ans == LibXR::ErrorCode::TIMEOUT);
      }
    }

    producer.join();
    TEST_ASSERT(last_seq > 300 && last_seq <= 700);
    VerifyAllSlotsReclaimable(publisher, config.slot_num);
  }

  UNUSED(SharedTopic::Remove(topic_name));
}

void RunSharedDataOutlivesNameSubscriberScenario()
{
  char topic_name[96] = {};
  MakeTopicName(topic_name, sizeof(topic_name), "linux_shm_data_lifetime");
  UNUSED(SharedTopic::Remove(topic_name));

  // 1. Name-opened Subscriber destruction + move of SharedData.
  {
    LibXR::LinuxSharedTopicConfig config;
    config.slot_num = 1;
    config.subscriber_num = 1;
    config.queue_num = 2;

    SharedTopic publisher(topic_name, config);
    TEST_ASSERT(publisher.Valid());

    SharedData held;
    const LibXR::MicrosecondTimestamp expected_ts(707000);
    {
      SharedSubscriber subscriber(topic_name);
      TEST_ASSERT(subscriber.Valid());

      SharedData tx;
      TEST_ASSERT(publisher.CreateData(tx) == LibXR::ErrorCode::OK);
      FillFrame(*tx.GetData(), 701);
      TEST_ASSERT(publisher.Publish(tx, expected_ts) == LibXR::ErrorCode::OK);

      TEST_ASSERT(subscriber.Wait(held, SHORT_WAIT_MS) == LibXR::ErrorCode::OK);
      TEST_ASSERT(held.Valid());
    }

    SharedData moved_held = std::move(held);
    TEST_ASSERT(!held.Valid());
    TEST_ASSERT(moved_held.Valid());
    TEST_ASSERT(moved_held.GetSequence() == 1);
    TEST_ASSERT(static_cast<uint64_t>(moved_held.GetTimestamp()) ==
                static_cast<uint64_t>(expected_ts));
    AssertFrame(*moved_held.GetData(), 701);

    SharedData blocked;
    TEST_ASSERT(publisher.CreateData(blocked) == LibXR::ErrorCode::FULL);

    moved_held.Reset();
    TEST_ASSERT(!moved_held.Valid());
    VerifyAllSlotsReclaimable(publisher, config.slot_num);
  }

  // 2. Duplicate broadcast borrow of the same slot by two subscribers in one process,
  // both destroyed before either SharedData handle is reset.
  UNUSED(SharedTopic::Remove(topic_name));
  MakeTopicName(topic_name, sizeof(topic_name), "linux_shm_dup_detached");
  UNUSED(SharedTopic::Remove(topic_name));
  {
    LibXR::LinuxSharedTopicConfig config;
    config.slot_num = 1;
    config.subscriber_num = 2;
    config.queue_num = 2;

    SharedTopic publisher(topic_name, config);
    TEST_ASSERT(publisher.Valid());

    SharedData held_a;
    SharedData held_b;
    {
      SharedSubscriber sub_a(topic_name);
      SharedSubscriber sub_b(topic_name);
      TEST_ASSERT(sub_a.Valid());
      TEST_ASSERT(sub_b.Valid());

      IPCFrame frame = {};
      FillFrame(frame, 702);
      TEST_ASSERT(publisher.Publish(frame) == LibXR::ErrorCode::OK);

      TEST_ASSERT(sub_a.Wait(held_a, SHORT_WAIT_MS) == LibXR::ErrorCode::OK);
      TEST_ASSERT(sub_b.Wait(held_b, SHORT_WAIT_MS) == LibXR::ErrorCode::OK);
    }

    SharedData probe;
    TEST_ASSERT(publisher.CreateData(probe) == LibXR::ErrorCode::FULL);
    held_a.Reset();
    TEST_ASSERT(publisher.CreateData(probe) == LibXR::ErrorCode::FULL);
    AssertFrame(*held_b.GetData(), 702);
    held_b.Reset();
    VerifyAllSlotsReclaimable(publisher, config.slot_num);
  }

  // 3. Name-opened subscriber borrowing all slot_num handles keeps its slot reserved
  // in SUB_DETACHING (excluded from active delivery) until all SharedData reset.
  UNUSED(SharedTopic::Remove(topic_name));
  MakeTopicName(topic_name, sizeof(topic_name), "linux_shm_detached_17");
  UNUSED(SharedTopic::Remove(topic_name));
  {
    LibXR::LinuxSharedTopicConfig config;
    config.slot_num = 17;
    config.subscriber_num = 1;
    config.queue_num = config.slot_num + 1U;

    SharedTopic publisher(topic_name, config);
    TEST_ASSERT(publisher.Valid());

    std::vector<SharedData> detached_handles(config.slot_num);
    {
      SharedSubscriber sub(topic_name);
      TEST_ASSERT(sub.Valid());
      for (uint32_t i = 0; i < config.slot_num; ++i)
      {
        IPCFrame frame = {};
        FillFrame(frame, 710U + i);
        TEST_ASSERT(publisher.Publish(frame) == LibXR::ErrorCode::OK);
        TEST_ASSERT(sub.Wait(detached_handles[i], SHORT_WAIT_MS) == LibXR::ErrorCode::OK);
      }
    }

    TEST_ASSERT(publisher.GetSubscriberNum() == 0U);
    AssertFrame(*detached_handles[0].GetData(), 710U);
    AssertFrame(*detached_handles[config.slot_num - 1U].GetData(),
                710U + config.slot_num - 1U);

    SharedSubscriber blocked_sub(topic_name);
    TEST_ASSERT(!blocked_sub.Valid());

    SharedData full_probe;
    TEST_ASSERT(publisher.CreateData(full_probe) == LibXR::ErrorCode::FULL);
    detached_handles.clear();

    SharedSubscriber recovered_sub(topic_name);
    TEST_ASSERT(recovered_sub.Valid());
    recovered_sub.Reset();
    VerifyAllSlotsReclaimable(publisher, config.slot_num);
  }

  // 4. Child process dies after destroying Subscriber while keeping SharedData alive.
  UNUSED(SharedTopic::Remove(topic_name));
  MakeTopicName(topic_name, sizeof(topic_name), "linux_shm_detached_dead");
  UNUSED(SharedTopic::Remove(topic_name));
  {
    LibXR::LinuxSharedTopicConfig config;
    config.slot_num = 1;
    config.subscriber_num = 1;
    config.queue_num = 2;

    SharedTopic publisher(topic_name, config);
    TEST_ASSERT(publisher.Valid());

    PipeSignal ready_pipe;
    PipeSignal go_pipe;
    ready_pipe.Init();
    go_pipe.Init();

    pid_t child = fork();
    TEST_ASSERT(child >= 0);

    if (child == 0)
    {
      ready_pipe.CloseRead();
      go_pipe.CloseWrite();

      SharedData detached_hold;
      {
        SharedSubscriber subscriber(topic_name);
        if (!subscriber.Valid())
        {
          _exit(51);
        }
        if (!ready_pipe.Send(1U))
        {
          _exit(52);
        }
        if (subscriber.Wait(detached_hold, LONG_WAIT_MS) != LibXR::ErrorCode::OK)
        {
          _exit(53);
        }
      }
      if (!go_pipe.Wait())
      {
        _exit(54);
      }
      _exit(0);
    }

    ready_pipe.CloseWrite();
    go_pipe.CloseRead();

    TEST_ASSERT(ready_pipe.Wait());

    IPCFrame frame = {};
    FillFrame(frame, 750);
    TEST_ASSERT(publisher.Publish(frame) == LibXR::ErrorCode::OK);

    TEST_ASSERT(go_pipe.Send(1U));
    ExpectChildExit(child);

    VerifyAllSlotsReclaimable(publisher, config.slot_num);
  }

  UNUSED(SharedTopic::Remove(topic_name));
}

void RunMultiWaitDeadSubscriberReclaimScenario()
{
  auto run_case = [](const char* prefix, uint32_t slot_num, uint32_t hold_first_idx,
                     uint32_t hold_second_idx, uint32_t total_publishes, bool use_sigkill)
  {
    char topic_name[96] = {};
    MakeTopicName(topic_name, sizeof(topic_name), prefix);
    UNUSED(SharedTopic::Remove(topic_name));

    {
      LibXR::LinuxSharedTopicConfig config;
      config.slot_num = slot_num;
      config.subscriber_num = 1;
      config.queue_num = slot_num + 2U;

      SharedTopic publisher(topic_name, config);
      TEST_ASSERT(publisher.Valid());

      PipeSignal ack_pipe;
      PipeSignal cmd_pipe;
      ack_pipe.Init();
      cmd_pipe.Init();

      pid_t child = fork();
      TEST_ASSERT(child >= 0);

      if (child == 0)
      {
        ack_pipe.CloseRead();
        cmd_pipe.CloseWrite();

        SharedSubscriber subscriber(topic_name);
        if (!subscriber.Valid())
        {
          _exit(61);
        }

        SharedData hold_a;
        SharedData hold_b;
        for (uint32_t i = 0; i < total_publishes; ++i)
        {
          SharedData tmp;
          if (subscriber.Wait(tmp, LONG_WAIT_MS) != LibXR::ErrorCode::OK)
          {
            _exit(62);
          }
          if (i == hold_first_idx)
          {
            hold_a = std::move(tmp);
          }
          else if (i == hold_second_idx)
          {
            hold_b = std::move(tmp);
          }
        }

        if (!ack_pipe.Send(1U))
        {
          _exit(63);
        }

        if (!cmd_pipe.Wait())
        {
          _exit(64);
        }
        _exit(0);
      }

      ack_pipe.CloseWrite();
      cmd_pipe.CloseRead();
      WaitForSubscriberNum(publisher, 1);

      IPCFrame frame = {};
      for (uint32_t i = 0; i < total_publishes; ++i)
      {
        FillFrame(frame, 800U + i);
        TEST_ASSERT(publisher.Publish(frame) == LibXR::ErrorCode::OK);
      }

      TEST_ASSERT(ack_pipe.Wait());

      if (use_sigkill)
      {
        TEST_ASSERT(kill(child, SIGKILL) == 0);
        int status = 0;
        TEST_ASSERT(waitpid(child, &status, 0) == child);
        TEST_ASSERT(WIFSIGNALED(status) && WTERMSIG(status) == SIGKILL);
      }
      else
      {
        TEST_ASSERT(cmd_pipe.Send(1U));
        ExpectChildExit(child);
      }

      // Even a new Attach() must succeed when slots aren't full.
      SharedSubscriber reattached(topic_name);
      TEST_ASSERT(reattached.Valid());
      reattached.Reset();

      VerifyAllSlotsReclaimable(publisher, slot_num);
      TEST_ASSERT(publisher.GetSubscriberNum() == 0);
    }

    UNUSED(SharedTopic::Remove(topic_name));
  };

  run_case("linux_shm_multi_hold", 3, 0, 1, 2, true);
  run_case("linux_shm_multi_word", 80, 1, 70, 72, false);
}

void RunConcurrentCreatorConvergenceAndStaleInitScenario()
{
  char topic_name[96] = {};
  MakeTopicName(topic_name, sizeof(topic_name), "linux_shm_concurrent_create");
  UNUSED(SharedTopic::Remove(topic_name));

  // 1. Concurrent thread creators must converge on a single valid segment.
  {
    LibXR::LinuxSharedTopicConfig config;
    config.slot_num = 4;
    config.subscriber_num = 2;
    config.queue_num = 4;

    constexpr int THREAD_NUM = 4;
    std::atomic<uint32_t> start_flag{0U};
    std::vector<std::unique_ptr<SharedTopic>> results(THREAD_NUM);
    std::vector<std::thread> threads;

    for (int t = 0; t < THREAD_NUM; ++t)
    {
      threads.emplace_back(
          [&, t]()
          {
            while (start_flag.load(std::memory_order_acquire) == 0U)
            {
              std::this_thread::yield();
            }
            results[t] = std::make_unique<SharedTopic>(topic_name, config);
          });
    }

    start_flag.store(1U, std::memory_order_release);
    for (auto& th : threads)
    {
      th.join();
    }

    std::unique_ptr<SharedTopic> winner;
    int success_count = 0;
    for (auto& candidate : results)
    {
      if (candidate->Valid())
      {
        ++success_count;
        winner = std::move(candidate);
      }
      else
      {
        TEST_ASSERT(candidate->GetError() == LibXR::ErrorCode::BUSY);
      }
    }

    TEST_ASSERT(success_count == 1);
    TEST_ASSERT(winner != nullptr && winner->Valid());

    SharedSubscriber subscriber(topic_name);
    TEST_ASSERT(subscriber.Valid());
    IPCFrame frame = {};
    FillFrame(frame, 901);
    TEST_ASSERT(winner->Publish(frame) == LibXR::ErrorCode::OK);
    SharedData rx;
    TEST_ASSERT(subscriber.Wait(rx, SHORT_WAIT_MS) == LibXR::ErrorCode::OK);
    AssertFrame(*rx.GetData(), 901);
  }
  UNUSED(SharedTopic::Remove(topic_name));

  // 2. Concurrent process creators must converge without split-brain.
  MakeTopicName(topic_name, sizeof(topic_name), "linux_shm_proc_create");
  UNUSED(SharedTopic::Remove(topic_name));
  {
    LibXR::LinuxSharedTopicConfig config;
    config.slot_num = 4;
    config.subscriber_num = 2;
    config.queue_num = 4;

    PipeSignal start_pipe;
    PipeSignal exit_pipe;
    PipeSignal done_pipe;
    start_pipe.Init();
    exit_pipe.Init();
    done_pipe.Init();

    auto spawn_creator = [&]() -> pid_t
    {
      pid_t pid = fork();
      TEST_ASSERT(pid >= 0);
      if (pid == 0)
      {
        start_pipe.CloseWrite();
        exit_pipe.CloseWrite();
        done_pipe.CloseRead();

        start_pipe.WaitEof();

        SharedTopic pub(topic_name, config);
        uint8_t status = pub.Valid() ? 1U : 2U;
        if (!pub.Valid() && pub.GetError() != LibXR::ErrorCode::BUSY)
        {
          status = 3U;
        }
        if (!done_pipe.Send(status))
        {
          _exit(72);
        }

        exit_pipe.WaitEof();
        _exit(0);
      }
      return pid;
    };

    pid_t p0 = spawn_creator();
    pid_t p1 = spawn_creator();
    start_pipe.CloseRead();
    exit_pipe.CloseRead();
    done_pipe.CloseWrite();

    // Broadcast start to both children via EOF on start_pipe.
    start_pipe.CloseWrite();

    uint8_t s0 = 0;
    uint8_t s1 = 0;
    TEST_ASSERT(done_pipe.Wait(&s0));
    TEST_ASSERT(done_pipe.Wait(&s1));
    TEST_ASSERT((s0 == 1U && s1 == 2U) || (s0 == 2U && s1 == 1U));

    exit_pipe.CloseWrite();
    done_pipe.CloseRead();
    ExpectChildExit(p0, 0);
    ExpectChildExit(p1, 0);
  }
  UNUSED(SharedTopic::Remove(topic_name));

  // 3. Stale zero-byte and stuck-uninitialized segments must not hang attachers and must
  // be reclaimed cleanly by a fresh creator.
  auto test_stale_shm = [&](const char* prefix, size_t stale_size)
  {
    MakeTopicName(topic_name, sizeof(topic_name), prefix);
    UNUSED(SharedTopic::Remove(topic_name));
    const std::string shm_name = BuildDefaultDomainShmName(topic_name);

    const int raw_fd = shm_open(shm_name.c_str(), O_CREAT | O_EXCL | O_RDWR, 0600);
    TEST_ASSERT(raw_fd >= 0);
    if (stale_size > 0U)
    {
      TEST_ASSERT(ftruncate(raw_fd, static_cast<off_t>(stale_size)) == 0);
    }
    close(raw_fd);

    SharedSubscriber stale_sub(topic_name);
    TEST_ASSERT(!stale_sub.Valid());

    LibXR::LinuxSharedTopicConfig config;
    config.slot_num = 4;
    config.subscriber_num = 2;
    config.queue_num = 4;
    SharedTopic recovered(topic_name, config);
    TEST_ASSERT(recovered.Valid());

    SharedSubscriber fresh_sub(topic_name);
    TEST_ASSERT(fresh_sub.Valid());
    IPCFrame frame = {};
    FillFrame(frame, 902);
    TEST_ASSERT(recovered.Publish(frame) == LibXR::ErrorCode::OK);
    SharedData rx;
    TEST_ASSERT(fresh_sub.Wait(rx, SHORT_WAIT_MS) == LibXR::ErrorCode::OK);
    AssertFrame(*rx.GetData(), 902);

    UNUSED(SharedTopic::Remove(topic_name));
  };

  test_stale_shm("linux_shm_stale_zero", 0U);
  test_stale_shm("linux_shm_stale_unset", 256U);
}

void RunConcurrentAttachDetachPublishScenario()
{
  char topic_name[96] = {};
  MakeTopicName(topic_name, sizeof(topic_name), "linux_shm_snapshot_pub");
  UNUSED(SharedTopic::Remove(topic_name));

  {
    LibXR::LinuxSharedTopicConfig config;
    config.slot_num = 8;
    config.subscriber_num = 4;
    config.queue_num = 4;

    SharedTopic publisher(topic_name, config);
    TEST_ASSERT(publisher.Valid());

    std::atomic<uint32_t> stop{0U};
    std::atomic<uint64_t> received_total{0ULL};
    auto churn_worker = [&](LibXR::LinuxSharedSubscriberMode mode)
    {
      while (stop.load(std::memory_order_acquire) == 0U)
      {
        SharedSubscriber sub(topic_name, mode);
        if (!sub.Valid())
        {
          continue;
        }
        for (int k = 0; k < 4; ++k)
        {
          SharedData item;
          if (sub.Wait(item, 1) == LibXR::ErrorCode::OK)
          {
            const IPCFrame* frame = item.GetData();
            TEST_ASSERT(frame != nullptr);
            AssertFrame(*frame, frame->seq);
            received_total.fetch_add(1ULL, std::memory_order_relaxed);
          }
        }
      }
    };

    std::thread t_drop(churn_worker,
                       LibXR::LinuxSharedSubscriberMode::BROADCAST_DROP_OLD);
    std::thread t_rr(churn_worker, LibXR::LinuxSharedSubscriberMode::BALANCE_RR);

    IPCFrame frame = {};
    for (uint32_t seq = 1; seq <= 400; ++seq)
    {
      FillFrame(frame, seq);
      const LibXR::ErrorCode pub_ans = publisher.Publish(frame);
      TEST_ASSERT(pub_ans == LibXR::ErrorCode::OK || pub_ans == LibXR::ErrorCode::FULL);
      if ((seq % 20U) == 0U)
      {
        usleep(500);
      }
    }

    stop.store(1U, std::memory_order_release);
    t_drop.join();
    t_rr.join();

    TEST_ASSERT(received_total.load(std::memory_order_acquire) > 0ULL);
    VerifyAllSlotsReclaimable(publisher, config.slot_num);
  }

  UNUSED(SharedTopic::Remove(topic_name));
}

void RunPthreadExitLeaderLiveWorkerScenario()
{
  char topic_name[96] = {};
  MakeTopicName(topic_name, sizeof(topic_name), "linux_shm_pthread_exit");
  UNUSED(SharedTopic::Remove(topic_name));

  {
    LibXR::LinuxSharedTopicConfig config;
    config.slot_num = 1;
    config.subscriber_num = 1;
    config.queue_num = 2;

    SharedTopic publisher(topic_name, config);
    TEST_ASSERT(publisher.Valid());

    PipeSignal ack_pipe;
    ack_pipe.Init();

    pid_t child = fork();
    TEST_ASSERT(child >= 0);

    if (child == 0)
    {
      ack_pipe.CloseRead();

      struct WorkerCtx
      {
        SharedSubscriber sub;
        SharedData held;
        int ack_fd = -1;
      };
      auto* ctx = new WorkerCtx{SharedSubscriber(topic_name), SharedData(),
                                ack_pipe.ReleaseWrite()};
      if (!ctx->sub.Valid() ||
          ctx->sub.Wait(ctx->held, LONG_WAIT_MS) != LibXR::ErrorCode::OK)
      {
        _exit(81);
      }

      pthread_t worker;
      auto fn = [](void* arg) -> void*
      {
        auto* c = static_cast<WorkerCtx*>(arg);
        uint8_t ack = 1U;
        if (write(c->ack_fd, &ack, sizeof(ack)) != static_cast<ssize_t>(sizeof(ack)))
        {
          close(c->ack_fd);
          _exit(83);
        }
        close(c->ack_fd);
        usleep(120000);
        c->held.Reset();
        c->sub.Reset();
        delete c;
        return nullptr;
      };
      if (pthread_create(&worker, nullptr, fn, ctx) != 0)
      {
        _exit(82);
      }
      pthread_detach(worker);
      pthread_exit(nullptr);
    }

    ack_pipe.CloseWrite();
    WaitForSubscriberNum(publisher, 1);

    IPCFrame frame = {};
    FillFrame(frame, 950);
    TEST_ASSERT(publisher.Publish(frame) == LibXR::ErrorCode::OK);

    TEST_ASSERT(ack_pipe.Wait());
    // Give leader time to enter 'Z' while worker thread stays alive.
    usleep(40000);

    SharedData probe;
    TEST_ASSERT(publisher.CreateData(probe) == LibXR::ErrorCode::FULL);

    ExpectChildExit(child, 0);
    VerifyAllSlotsReclaimable(publisher, config.slot_num);
  }

  UNUSED(SharedTopic::Remove(topic_name));
}

void RunBoundedWaitUnderDropContentionScenario()
{
  char topic_name[96] = {};
  MakeTopicName(topic_name, sizeof(topic_name), "linux_shm_bounded_wait");
  UNUSED(SharedTopic::Remove(topic_name));

  {
    LibXR::LinuxSharedTopicConfig config;
    config.slot_num = 4;
    config.subscriber_num = 1;
    config.queue_num = 2;

    SharedTopic publisher(topic_name, config);
    TEST_ASSERT(publisher.Valid());

    SharedSubscriber subscriber(topic_name,
                                LibXR::LinuxSharedSubscriberMode::BROADCAST_DROP_OLD);
    TEST_ASSERT(subscriber.Valid());

    std::atomic<uint32_t> stop{0U};
    std::thread producer(
        [&]()
        {
          IPCFrame tx = {};
          uint32_t seq = 1U;
          while (stop.load(std::memory_order_acquire) == 0U)
          {
            FillFrame(tx, seq++);
            (void)publisher.Publish(tx);
          }
        });

    for (int iter = 0; iter < 100; ++iter)
    {
      SharedData item;
      const LibXR::ErrorCode ans = subscriber.Wait(item, (iter % 2 == 0) ? 0U : 2U);
      TEST_ASSERT(ans == LibXR::ErrorCode::OK || ans == LibXR::ErrorCode::TIMEOUT);
      if (ans == LibXR::ErrorCode::OK)
      {
        AssertFrame(*item.GetData(), item.GetData()->seq);
      }
    }

    stop.store(1U, std::memory_order_release);
    producer.join();
    subscriber.Reset();
    VerifyAllSlotsReclaimable(publisher, config.slot_num);
  }

  UNUSED(SharedTopic::Remove(topic_name));
}

void RunMultiReclaimerContentionScenario()
{
  char topic_name[96] = {};
  MakeTopicName(topic_name, sizeof(topic_name), "linux_shm_multi_reclaim");
  UNUSED(SharedTopic::Remove(topic_name));

  {
    LibXR::LinuxSharedTopicConfig config;
    config.slot_num = 2;
    config.subscriber_num = 2;
    config.queue_num = 2;

    SharedTopic publisher(topic_name, config);
    TEST_ASSERT(publisher.Valid());

    for (int c = 0; c < 2; ++c)
    {
      pid_t pid = fork();
      TEST_ASSERT(pid >= 0);
      if (pid == 0)
      {
        SharedSubscriber sub(topic_name);
        _exit(sub.Valid() ? 0 : 91);
      }
      ExpectChildExit(pid, 0);
    }

    std::atomic<uint32_t> start{0U};
    std::vector<std::thread> attachers;
    std::vector<LibXR::ErrorCode> results(2, LibXR::ErrorCode::FAILED);
    for (int t = 0; t < 2; ++t)
    {
      attachers.emplace_back(
          [&, t]()
          {
            while (start.load(std::memory_order_acquire) == 0U)
            {
              std::this_thread::yield();
            }
            SharedSubscriber sub(topic_name);
            results[t] = sub.Valid() ? LibXR::ErrorCode::OK : LibXR::ErrorCode::FULL;
          });
    }

    start.store(1U, std::memory_order_release);
    for (auto& th : attachers)
    {
      th.join();
    }

    TEST_ASSERT(results[0] == LibXR::ErrorCode::OK && results[1] == LibXR::ErrorCode::OK);
    VerifyAllSlotsReclaimable(publisher, config.slot_num);
  }

  UNUSED(SharedTopic::Remove(topic_name));
}

void RunSoleBalancedExitMixedModeScenario()
{
  char topic_name[96] = {};
  MakeTopicName(topic_name, sizeof(topic_name), "linux_shm_rr_exit_mixed");
  UNUSED(SharedTopic::Remove(topic_name));

  {
    LibXR::LinuxSharedTopicConfig config;
    config.slot_num = 8;
    config.subscriber_num = 4;
    config.queue_num = 8;

    SharedTopic publisher(topic_name, config);
    TEST_ASSERT(publisher.Valid());

    SharedSubscriber broadcast_sub(topic_name,
                                   LibXR::LinuxSharedSubscriberMode::BROADCAST_FULL);
    TEST_ASSERT(broadcast_sub.Valid());

    pid_t rr_child = fork();
    TEST_ASSERT(rr_child >= 0);
    if (rr_child == 0)
    {
      SharedSubscriber rr_sub(topic_name, LibXR::LinuxSharedSubscriberMode::BALANCE_RR);
      _exit(rr_sub.Valid() ? 0 : 92);
    }
    ExpectChildExit(rr_child, 0);

    IPCFrame frame = {};
    FillFrame(frame, 1001);
    TEST_ASSERT(publisher.Publish(frame) == LibXR::ErrorCode::OK);
    TEST_ASSERT(publisher.GetPublishFailedNum() == 0U);
    TEST_ASSERT(broadcast_sub.GetPendingNum() == 1U);
    TEST_ASSERT(broadcast_sub.Wait(SHORT_WAIT_MS) == LibXR::ErrorCode::OK);
    AssertFrame(*broadcast_sub.GetData(), 1001);
    broadcast_sub.Release();
  }

  UNUSED(SharedTopic::Remove(topic_name));

  char rr_only_topic[96] = {};
  MakeTopicName(rr_only_topic, sizeof(rr_only_topic), "linux_shm_rr_reset");
  UNUSED(SharedTopic::Remove(rr_only_topic));

  {
    LibXR::LinuxSharedTopicConfig config;
    config.slot_num = 4;
    config.subscriber_num = 2;
    config.queue_num = 4;

    SharedTopic publisher(rr_only_topic, config);
    TEST_ASSERT(publisher.Valid());

    SharedSubscriber rr_sub(rr_only_topic, LibXR::LinuxSharedSubscriberMode::BALANCE_RR);
    TEST_ASSERT(rr_sub.Valid());
    rr_sub.Reset();

    IPCFrame frame = {};
    FillFrame(frame, 1002);
    TEST_ASSERT(publisher.Publish(frame) == LibXR::ErrorCode::OK);
    TEST_ASSERT(publisher.GetPublishFailedNum() == 0U);
    VerifyAllSlotsReclaimable(publisher, config.slot_num);
  }

  UNUSED(SharedTopic::Remove(rr_only_topic));
}

void RunInvalidConfigAndForkAttachScenario()
{
  char bad_topic[96] = {};
  MakeTopicName(bad_topic, sizeof(bad_topic), "linux_shm_bad_cfg");
  UNUSED(SharedTopic::Remove(bad_topic));

  const std::string bad_shm = BuildDefaultDomainShmName(bad_topic);
  const LibXR::LinuxSharedTopicConfig bad_configs[] = {
      {0, 1, 2},
      {4, 0, 4},
      {4, 1, 1},
  };
  for (const auto& cfg : bad_configs)
  {
    SharedTopic bad_pub(bad_topic, cfg);
    TEST_ASSERT(!bad_pub.Valid());
    TEST_ASSERT(bad_pub.GetError() == LibXR::ErrorCode::ARG_ERR);
    errno = 0;
    const int probe_fd = shm_open(bad_shm.c_str(), O_RDONLY, 0600);
    TEST_ASSERT(probe_fd < 0 && errno == ENOENT);
  }

  {
    LibXR::LinuxSharedTopicConfig valid_cfg = {4, 2, 4};
    SharedTopic active_pub(bad_topic, valid_cfg);
    TEST_ASSERT(active_pub.Valid());

    SharedTopic bad_dup_pub(bad_topic, LibXR::LinuxSharedTopicConfig{0, 1, 2});
    TEST_ASSERT(!bad_dup_pub.Valid());
    TEST_ASSERT(bad_dup_pub.GetError() == LibXR::ErrorCode::ARG_ERR);

    SharedTopic attach_handle(bad_topic);
    TEST_ASSERT(attach_handle.Valid());

    PipeSignal ready_pipe;
    ready_pipe.Init();
    pid_t child = fork();
    TEST_ASSERT(child >= 0);
    if (child == 0)
    {
      ready_pipe.CloseRead();
      SharedSubscriber child_sub(attach_handle);
      if (!child_sub.Valid())
      {
        _exit(93);
      }
      if (!ready_pipe.Send(1U))
      {
        _exit(93);
      }
      ready_pipe.CloseWrite();

      SharedData rx;
      if (child_sub.Wait(rx, LONG_WAIT_MS) != LibXR::ErrorCode::OK || !rx.Valid() ||
          rx.GetData()->seq != 2026U)
      {
        _exit(94);
      }
      rx.Reset();
      _exit(0);
    }

    ready_pipe.CloseWrite();
    TEST_ASSERT(ready_pipe.Wait());
    ready_pipe.CloseRead();

    IPCFrame tx = {};
    FillFrame(tx, 2026U);
    TEST_ASSERT(active_pub.Publish(tx) == LibXR::ErrorCode::OK);
    ExpectChildExit(child, 0);
    VerifyAllSlotsReclaimable(active_pub, valid_cfg.slot_num);
  }

  UNUSED(SharedTopic::Remove(bad_topic));
}

void RunForkInheritedCleanupIsolationScenario()
{
  char topic_name[96] = {};
  MakeTopicName(topic_name, sizeof(topic_name), "linux_shm_fork_iso");
  UNUSED(SharedTopic::Remove(topic_name));

  {
    LibXR::LinuxSharedTopicConfig config;
    config.slot_num = 4;
    config.subscriber_num = 2;
    config.queue_num = 4;

    SharedTopic publisher(topic_name, config);
    TEST_ASSERT(publisher.Valid());

    SharedSubscriber sub(topic_name, LibXR::LinuxSharedSubscriberMode::BROADCAST_FULL);
    TEST_ASSERT(sub.Valid());

    IPCFrame f1 = {};
    IPCFrame f2 = {};
    IPCFrame f3 = {};
    FillFrame(f1, 3001U);
    FillFrame(f2, 3002U);
    FillFrame(f3, 3003U);
    TEST_ASSERT(publisher.Publish(f1) == LibXR::ErrorCode::OK);
    TEST_ASSERT(publisher.Publish(f2) == LibXR::ErrorCode::OK);
    TEST_ASSERT(publisher.Publish(f3) == LibXR::ErrorCode::OK);

    SharedData held_data;
    TEST_ASSERT(sub.Wait(held_data, SHORT_WAIT_MS) == LibXR::ErrorCode::OK);
    TEST_ASSERT(held_data.Valid());
    TEST_ASSERT(sub.Wait(SHORT_WAIT_MS) == LibXR::ErrorCode::OK);
    TEST_ASSERT(sub.GetPendingNum() == 1U);

    SharedData pub_draft;
    TEST_ASSERT(publisher.CreateData(pub_draft) == LibXR::ErrorCode::OK);
    TEST_ASSERT(pub_draft.Valid());

    pid_t child = fork();
    TEST_ASSERT(child >= 0);
    if (child == 0)
    {
      if (sub.Valid() || held_data.Valid() || pub_draft.Valid())
      {
        _exit(95);
      }
      if (sub.Wait(0U) != LibXR::ErrorCode::STATE_ERR)
      {
        _exit(96);
      }
      held_data.Reset();
      sub.Reset();
      pub_draft.Reset();
      _exit(0);
    }

    ExpectChildExit(child, 0);
    TEST_ASSERT(sub.Valid());
    TEST_ASSERT(publisher.GetSubscriberNum() == 1U);
    TEST_ASSERT(held_data.Valid());
    AssertFrame(*held_data.GetData(), 3001U);
    AssertFrame(*sub.GetData(), 3002U);
    TEST_ASSERT(sub.GetPendingNum() == 1U);
    TEST_ASSERT(pub_draft.Valid());

    SharedData probe;
    TEST_ASSERT(publisher.CreateData(probe) == LibXR::ErrorCode::FULL);

    pub_draft.Reset();
    held_data.Reset();
    TEST_ASSERT(sub.Wait(SHORT_WAIT_MS) == LibXR::ErrorCode::OK);
    AssertFrame(*sub.GetData(), 3003U);
    sub.Release();
    sub.Reset();
    VerifyAllSlotsReclaimable(publisher, config.slot_num);

    SharedSubscriber sub2(topic_name, LibXR::LinuxSharedSubscriberMode::BROADCAST_FULL);
    TEST_ASSERT(sub2.Valid());
    IPCFrame f4 = {};
    FillFrame(f4, 3004U);
    TEST_ASSERT(publisher.Publish(f4) == LibXR::ErrorCode::OK);

    SharedData detached_data;
    TEST_ASSERT(sub2.Wait(detached_data, SHORT_WAIT_MS) == LibXR::ErrorCode::OK);
    TEST_ASSERT(detached_data.Valid());
    sub2.Reset();

    pid_t det_child = fork();
    TEST_ASSERT(det_child >= 0);
    if (det_child == 0)
    {
      if (detached_data.Valid())
      {
        _exit(97);
      }
      detached_data.Reset();
      _exit(0);
    }

    ExpectChildExit(det_child, 0);
    TEST_ASSERT(detached_data.Valid());
    AssertFrame(*detached_data.GetData(), 3004U);

    std::vector<SharedData> held(config.slot_num - 1U);
    for (uint32_t k = 0; k < config.slot_num - 1U; ++k)
    {
      TEST_ASSERT(publisher.CreateData(held[k]) == LibXR::ErrorCode::OK);
    }
    TEST_ASSERT(publisher.CreateData(probe) == LibXR::ErrorCode::FULL);

    held.clear();
    detached_data.Reset();
    VerifyAllSlotsReclaimable(publisher, config.slot_num);
  }

  UNUSED(SharedTopic::Remove(topic_name));
}

void RunNonDefaultConstructiblePayloadScenario()
{
  struct NoDefaultFrame
  {
    uint32_t seq;
    NoDefaultFrame() = delete;
    explicit NoDefaultFrame(uint32_t s) : seq(s) {}
  };
  static_assert(std::is_trivially_copyable_v<NoDefaultFrame>);
  static_assert(!std::is_default_constructible_v<NoDefaultFrame>);

  using NoDefTopic = LibXR::LinuxSharedTopic<NoDefaultFrame>;
  using NoDefSub = typename NoDefTopic::Subscriber;
  using NoDefData = typename NoDefTopic::SharedData;

  char topic_name[96] = {};
  MakeTopicName(topic_name, sizeof(topic_name), "linux_shm_no_def");
  UNUSED(NoDefTopic::Remove(topic_name));

  {
    NoDefTopic pub(topic_name, {4, 1, 4});
    TEST_ASSERT(pub.Valid());

    NoDefSub sub(topic_name);
    TEST_ASSERT(sub.Valid());

    NoDefaultFrame tx(4242U);
    TEST_ASSERT(pub.Publish(tx) == LibXR::ErrorCode::OK);

    NoDefData rx;
    TEST_ASSERT(sub.Wait(rx, SHORT_WAIT_MS) == LibXR::ErrorCode::OK);
    TEST_ASSERT(rx.Valid());
    TEST_ASSERT(rx.GetData()->seq == 4242U);
    rx.Reset();

    TEST_ASSERT(pub.Publish(NoDefaultFrame(4243U), LibXR::MicrosecondTimestamp(1234U)) ==
                LibXR::ErrorCode::OK);
    TEST_ASSERT(sub.Wait(rx, SHORT_WAIT_MS) == LibXR::ErrorCode::OK);
    TEST_ASSERT(rx.Valid());
    TEST_ASSERT(rx.GetData()->seq == 4243U);
    TEST_ASSERT(rx.GetTimestamp() == LibXR::MicrosecondTimestamp(1234U));
    rx.Reset();

    NoDefData slot;
    TEST_ASSERT(pub.CreateData(slot) == LibXR::ErrorCode::OK);
    std::construct_at(slot.GetData(), 4244U);
    TEST_ASSERT(pub.Publish(slot) == LibXR::ErrorCode::OK);
    TEST_ASSERT(sub.Wait(rx, SHORT_WAIT_MS) == LibXR::ErrorCode::OK);
    TEST_ASSERT(rx.Valid());
    TEST_ASSERT(rx.GetData()->seq == 4244U);
    rx.Reset();
    sub.Reset();
  }

  UNUSED(NoDefTopic::Remove(topic_name));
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
  LinuxShmTopicTest::RunBoundedWaitUnderDropContentionScenario();
  LinuxShmTopicTest::RunMultiReclaimerContentionScenario();
  LinuxShmTopicTest::RunSoleBalancedExitMixedModeScenario();
  LinuxShmTopicTest::RunInvalidConfigAndForkAttachScenario();
  LinuxShmTopicTest::RunForkInheritedCleanupIsolationScenario();
  LinuxShmTopicTest::RunNonDefaultConstructiblePayloadScenario();
}
