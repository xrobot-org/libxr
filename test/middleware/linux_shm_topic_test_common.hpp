/**
 * @file linux_shm_topic_test_common.hpp
 * @brief 共享 Topic 测试辅助 / Helpers for shared Topic tests.
 */

#pragma once

#include <sys/wait.h>
#include <unistd.h>

#include <array>
#include <cstdio>
#include <cstdlib>
#include <type_traits>
#include <vector>

#include "libxr.hpp"
#include "test.hpp"
#include "test_assert.hpp"

namespace LinuxShmTopicTest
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

inline uint32_t ComputeChecksum(const IPCFrame& f)
{
  uint32_t sum = f.seq;
  for (uint8_t b : f.payload)
  {
    sum = sum * 131U + b;
  }
  return sum;
}

inline void FillFrame(IPCFrame& f, uint32_t seq)
{
  f.seq = seq;
  for (size_t i = 0; i < f.payload.size(); ++i)
  {
    f.payload[i] = static_cast<uint8_t>((seq + i * 3U) & 0xFFU);
  }
  f.checksum = ComputeChecksum(f);
}

inline void AssertFrame(const IPCFrame& f, uint32_t seq)
{
  TEST_ASSERT(f.seq == seq && f.checksum == ComputeChecksum(f));
}

inline void PubSeq(SharedTopic& pub, uint32_t seq)
{
  IPCFrame f{};
  FillFrame(f, seq);
  TEST_ASSERT(pub.Publish(f) == LibXR::ErrorCode::OK);
}

inline void WaitSeq(SharedSubscriber& sub, uint32_t seq)
{
  SharedData rx;
  TEST_ASSERT(sub.Wait(rx, SHORT_WAIT_MS) == LibXR::ErrorCode::OK);
  AssertFrame(*rx.GetData(), seq);
}

inline void MakeTopicName(char* buf, size_t sz, const char* prefix)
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

inline LibXR::LinuxSharedTopicConfig MakeConfig(uint32_t s, uint32_t sub, uint32_t q)
{
  return {s, sub, q};
}

inline void VerifyAllSlotsReclaimable(SharedTopic& pub, uint32_t slot_num)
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
inline void WaitForSubscriberNum(TopicT& topic, uint32_t expected)
{
  for (int r = 0; r < 200 && topic.GetSubscriberNum() < expected; ++r)
  {
    usleep(10000);
  }
  TEST_ASSERT(topic.GetSubscriberNum() == expected);
}

inline void ExpectChildExit(pid_t child, int code = 0)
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

void RunAttachQueueScenarios();
void RunLifecycleScenarios();
void RunBalanceRoundRobinScenarios();
void RunMixedModeScenarios();
void RunCrossProcessScenarios();
}  // namespace LinuxShmTopicTest
