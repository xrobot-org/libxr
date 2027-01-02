/**
 * @file test_oom_rollback.cpp
 * @brief C++ 异常路径内存分配失败与描述符耗尽回滚测试 / Exception-safe OOM and
 * fd-exhaustion rollback tests.
 */

#if !defined(__cpp_exceptions)
int main() { return 77; }
#else
#include <dirent.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <cinttypes>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <new>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "crc.hpp"
#include "libxr_def.hpp"
#include "libxr_pipe.hpp"
#include "libxr_rw.hpp"
#include "linux_shared_topic.hpp"
#include "logger.hpp"
#include "mutex.hpp"
#include "stdio.hpp"
#include "test_assert.hpp"

namespace LibXR
{
struct StdioTestPeer
{
  static LibXR::Mutex* LoadMutex() noexcept
  {
    return STDIO::write_mutex_.load(std::memory_order_acquire);
  }
  static void StoreMutex(LibXR::Mutex* mutex) noexcept
  {
    STDIO::write_mutex_.store(mutex, std::memory_order_release);
  }
};
}  // namespace LibXR

namespace LibXR::TestOomHook
{
/**
 * @brief 布防第 `nth` 次分配失败钩子 / Arm allocation failure on the `nth` allocation.
 * @param nth 触发失败的分配序号（1 起始） / 1-based allocation index to fail.
 * @param pre_fail_hook 失败前同步回调 / Optional hook invoked right before failing.
 */
void ArmFailOnNthAlloc(int nth, void (*pre_fail_hook)() = nullptr) noexcept;

/// @brief 解除分配失败钩子 / Disarm allocation failure hook.
void Disarm() noexcept;

/// @brief 作用域内布防并在析构时自动解除 OOM 钩子 / RAII guard for OOM hook arming.
struct ScopedGuard
{
  explicit ScopedGuard(int nth, void (*pre_fail_hook)() = nullptr) noexcept
  {
    ArmFailOnNthAlloc(nth, pre_fail_hook);
  }
  ~ScopedGuard() { Disarm(); }
  ScopedGuard(const ScopedGuard&) = delete;
  ScopedGuard& operator=(const ScopedGuard&) = delete;
};
}  // namespace LibXR::TestOomHook

namespace
{
std::atomic<int> oom_countdown{-1};
std::atomic<long> oom_target_tid{0};
std::atomic<void (*)()> oom_pre_fail_hook{nullptr};
std::atomic<uint64_t> global_alloc_count{0U};
std::atomic<uint64_t> global_free_count{0U};

long CurrentTid() noexcept { return syscall(SYS_gettid); }

int64_t NetLiveAllocs() noexcept
{
  const uint64_t allocs = global_alloc_count.load(std::memory_order_acquire);
  const uint64_t frees = global_free_count.load(std::memory_order_acquire);
  return static_cast<int64_t>(allocs) - static_cast<int64_t>(frees);
}

bool ShouldFailAlloc() noexcept
{
  const int cur = oom_countdown.load(std::memory_order_acquire);
  if (cur < 0)
  {
    return false;
  }
  const long target = oom_target_tid.load(std::memory_order_relaxed);
  if (target != 0 && target != CurrentTid())
  {
    return false;
  }
  const int prev = oom_countdown.fetch_sub(1, std::memory_order_acq_rel);
  if (prev == 1)
  {
    if (auto* hook = oom_pre_fail_hook.exchange(nullptr, std::memory_order_acq_rel))
    {
      hook();
    }
    oom_countdown.store(-1, std::memory_order_release);
    return true;
  }
  if (prev <= 0)
  {
    oom_countdown.store(-1, std::memory_order_release);
  }
  return false;
}

void* AllocOrNull(std::size_t size) noexcept
{
  void* ptr = std::malloc(size == 0U ? 1U : size);
  if (ptr != nullptr)
  {
    global_alloc_count.fetch_add(1U, std::memory_order_relaxed);
  }
  return ptr;
}

void* AllocAlignedOrNull(std::size_t size, std::align_val_t align) noexcept
{
  const std::size_t a = static_cast<std::size_t>(align);
  const std::size_t effective_align = a < sizeof(void*) ? sizeof(void*) : a;
  void* ptr = nullptr;
  if (posix_memalign(&ptr, effective_align, size == 0U ? 1U : size) != 0)
  {
    return nullptr;
  }
  if (ptr != nullptr)
  {
    global_alloc_count.fetch_add(1U, std::memory_order_relaxed);
  }
  return ptr;
}

void FreePtr(void* ptr) noexcept
{
  if (ptr != nullptr)
  {
    global_free_count.fetch_add(1U, std::memory_order_relaxed);
    std::free(ptr);
  }
}

std::atomic<bool> stdio_in_alloc{false};
std::atomic<bool> stdio_waiter_started{false};

void StdioOomPreFailHook()
{
  stdio_in_alloc.store(true, std::memory_order_release);
  while (!stdio_waiter_started.load(std::memory_order_acquire))
  {
    usleep(100);
  }
  usleep(5000);
}

std::atomic<bool> logger_in_alloc{false};
std::atomic<bool> logger_waiter_started{false};

void LoggerOomPreFailHook()
{
  logger_in_alloc.store(true, std::memory_order_release);
  while (!logger_waiter_started.load(std::memory_order_acquire))
  {
    usleep(100);
  }
  usleep(5000);
}

size_t CountSubstring(std::string_view text, std::string_view needle)
{
  size_t count = 0U;
  size_t pos = 0U;
  while ((pos = text.find(needle, pos)) != std::string_view::npos)
  {
    ++count;
    pos += needle.size();
  }
  return count;
}

std::string ReadPipeText(LibXR::Pipe& pipe)
{
  const size_t output_size = pipe.GetReadPort().Size();
  TEST_ASSERT(output_size > 0U);
  std::string text(output_size, '\0');
  const LibXR::AsyncRequest read_req =
      pipe.GetReadPort()(LibXR::RawData{text.data(), output_size});
  TEST_ASSERT(read_req.SubmitResult() == LibXR::ErrorCode::OK);
  return text;
}

void TestStdioEnsureMutexOomRollback()
{
  TEST_ASSERT(LibXR::StdioTestPeer::LoadMutex() == nullptr);

  std::atomic<LibXR::Mutex*> waiter_mutex{nullptr};
  std::thread waiter(
      [&]()
      {
        while (!stdio_in_alloc.load(std::memory_order_acquire))
        {
          usleep(100);
        }
        stdio_waiter_started.store(true, std::memory_order_release);
        waiter_mutex.store(LibXR::STDIO::EnsureWriteMutex(), std::memory_order_release);
      });

  bool threw = false;
  {
    LibXR::TestOomHook::ScopedGuard oom(1, &StdioOomPreFailHook);
    try
    {
      (void)LibXR::STDIO::EnsureWriteMutex();
    }
    catch (const std::bad_alloc&)
    {
      threw = true;
    }
  }
  TEST_ASSERT(threw);

  waiter.join();
  LibXR::Mutex* created = waiter_mutex.load(std::memory_order_acquire);
  TEST_ASSERT(created != nullptr);
  TEST_ASSERT(LibXR::StdioTestPeer::LoadMutex() == created);
  TEST_ASSERT(LibXR::STDIO::EnsureWriteMutex() == created);

  delete created;
  LibXR::StdioTestPeer::StoreMutex(nullptr);
}

void TestLoggerInitOomRollbackInForkedChild(int fail_nth)
{
  std::fflush(nullptr);
  const pid_t child = fork();
  TEST_ASSERT(child >= 0);
  if (child == 0)
  {
    logger_in_alloc.store(false, std::memory_order_relaxed);
    logger_waiter_started.store(false, std::memory_order_relaxed);

    std::atomic<bool> waiter_done{false};
    std::thread waiter(
        [&]()
        {
          while (!logger_in_alloc.load(std::memory_order_acquire))
          {
            usleep(100);
          }
          logger_waiter_started.store(true, std::memory_order_release);
          LibXR::Logger::Init();
          waiter_done.store(true, std::memory_order_release);
        });

    bool threw = false;
    {
      LibXR::TestOomHook::ScopedGuard oom(fail_nth, &LoggerOomPreFailHook);
      try
      {
        LibXR::Logger::Init();
      }
      catch (const std::bad_alloc&)
      {
        threw = true;
      }
    }
    if (!threw)
    {
      waiter.join();
      _exit(0);
    }

    waiter.join();
    if (!waiter_done.load(std::memory_order_acquire))
    {
      _exit(2);
    }

    LibXR::Pipe pipe(512);
    LibXR::STDIO::write_.store(&pipe.GetWritePort(), std::memory_order_release);
    LibXR::Logger::Publish<"oom_recovered_{}">(LibXR::LogLevel::XR_LOG_LEVEL_ERROR,
                                               "logger_oom.cpp", 1U, fail_nth);
    const std::string out = ReadPipeText(pipe);
    if (CountSubstring(out, "oom_recovered_") != 1U)
    {
      _exit(3);
    }
    _exit(0);
  }

  int status = 0;
  TEST_ASSERT(waitpid(child, &status, 0) == child);
  TEST_ASSERT(WIFEXITED(status));
  TEST_ASSERT(WEXITSTATUS(status) == 0);
}

void TestLoggerInitOomMultiRetryInForkedChild()
{
  // 子进程 1：第 1 次在 RegisterCallback 失败（第 4
  // 次分配：Block/Mutex/Callback/RegisterCallback）， 第 2~4 次重试复用同一 Callback
  // 块且净分配增量为 0，第 5 次无钩子成功并输出日志。 Child 1: 1st attempt fails at
  // RegisterCallback (4th alloc: Block, Mutex, Callback, RegisterCallback); retries 2-4
  // reuse Callback with 0 net new allocations; 5th succeeds.
  std::fflush(nullptr);
  const pid_t child = fork();
  TEST_ASSERT(child >= 0);
  if (child == 0)
  {
    const int64_t live_before = NetLiveAllocs();

    bool threw_first = false;
    {
      LibXR::TestOomHook::ScopedGuard oom(4);
      try
      {
        LibXR::Logger::Init();
      }
      catch (const std::bad_alloc&)
      {
        threw_first = true;
      }
    }
    TEST_ASSERT(threw_first);
    const int64_t baseline_live = NetLiveAllocs();
    TEST_ASSERT(baseline_live == live_before + 3);

    for (int attempt = 2; attempt <= 4; ++attempt)
    {
      bool threw_retry = false;
      {
        LibXR::TestOomHook::ScopedGuard oom(1);
        try
        {
          LibXR::Logger::Init();
        }
        catch (const std::bad_alloc&)
        {
          threw_retry = true;
        }
      }
      TEST_ASSERT(threw_retry);
      TEST_ASSERT(NetLiveAllocs() == baseline_live);
    }

    LibXR::Logger::Init();
    LibXR::Pipe pipe(512);
    LibXR::STDIO::write_.store(&pipe.GetWritePort(), std::memory_order_release);
    LibXR::Logger::Publish<"oom_multi_retry_{}">(LibXR::LogLevel::XR_LOG_LEVEL_ERROR,
                                                 "logger_oom.cpp", 1U, 5);
    const std::string out = ReadPipeText(pipe);
    TEST_ASSERT(CountSubstring(out, "oom_multi_retry_5") == 1U);
    _exit(0);
  }

  int status = 0;
  TEST_ASSERT(waitpid(child, &status, 0) == child);
  TEST_ASSERT(WIFEXITED(status) && WEXITSTATUS(status) == 0);

  // 子进程 2：验证第 2 次重试最多只做 1 次分配（RegisterCallback），不会重新调用
  // Callback::Create。 Child 2: verify retry after RegisterCallback OOM performs <= 1
  // alloc (no duplicate Callback::Create).
  std::fflush(nullptr);
  const pid_t child2 = fork();
  TEST_ASSERT(child2 >= 0);
  if (child2 == 0)
  {
    bool threw_first = false;
    {
      LibXR::TestOomHook::ScopedGuard oom(4);
      try
      {
        LibXR::Logger::Init();
      }
      catch (const std::bad_alloc&)
      {
        threw_first = true;
      }
    }
    TEST_ASSERT(threw_first);

    bool threw_second = false;
    {
      LibXR::TestOomHook::ScopedGuard oom(2);
      try
      {
        LibXR::Logger::Init();
      }
      catch (const std::bad_alloc&)
      {
        threw_second = true;
      }
    }
    TEST_ASSERT(!threw_second);
    _exit(0);
  }

  status = 0;
  TEST_ASSERT(waitpid(child2, &status, 0) == child2);
  TEST_ASSERT(WIFEXITED(status) && WEXITSTATUS(status) == 0);
}

struct IPCFrame
{
  uint32_t seq = 0U;
  uint32_t checksum = 0U;
  std::array<uint8_t, 128> payload = {};
};

using SharedTopic = LibXR::LinuxSharedTopic<IPCFrame>;
using SharedSubscriber = SharedTopic::SyncSubscriber;

void MakeTopicName(char* buf, size_t sz, const char* prefix)
{
  std::snprintf(buf, sz, "%s_%d", prefix, static_cast<int>(getpid()));
}

std::string BuildDefaultDomainShmName(const char* topic_name)
{
  const std::string domain(SharedTopic::DEFAULT_DOMAIN_NAME);
  const std::string topic(topic_name);
  const uint32_t dcrc = LibXR::CRC32::Calculate(domain.data(), domain.size());
  const uint32_t tlen = static_cast<uint32_t>(topic.size());
  std::string key(reinterpret_cast<const char*>(&dcrc), 4);
  key.append(reinterpret_cast<const char*>(&tlen), 4);
  key.append(topic.data(), topic.size());
  char buf[64] = {};
  std::snprintf(buf, sizeof(buf), "/libxr_ipc_%016" PRIx64,
                LibXR::CRC64::Calculate(key.data(), key.size()));
  return std::string(buf);
}

size_t CountOpenFdsAndMax(int* out_max_fd = nullptr)
{
  DIR* dir = opendir("/proc/self/fd");
  TEST_ASSERT(dir != nullptr);
  const int self_fd = dirfd(dir);
  size_t count = 0U;
  int max_fd = 2;
  while (dirent* ent = readdir(dir))
  {
    if (ent->d_name[0] == '.')
    {
      continue;
    }
    char* end = nullptr;
    const long fd_val = std::strtol(ent->d_name, &end, 10);
    if (end != ent->d_name && *end == '\0' && fd_val != self_fd)
    {
      ++count;
      if (fd_val > max_fd)
      {
        max_fd = static_cast<int>(fd_val);
      }
    }
  }
  closedir(dir);
  if (out_max_fd != nullptr)
  {
    *out_max_fd = max_fd;
  }
  return count;
}

void RunSharedTopicOomRollbackScenario()
{
  // 使用长主题名避开 SSO，确保每处堆分配都能触发回滚。
  // Use a long topic name to bypass SSO so every heap allocation site is exercised.
  char topic_name[128] = {};
  MakeTopicName(topic_name, sizeof(topic_name),
                "linux_shm_ctor_oom_rollback_long_topic_name_0123456789");
  UNUSED(SharedTopic::Remove(topic_name));
  const std::string shm_name = BuildDefaultDomainShmName(topic_name);
  const LibXR::LinuxSharedTopicConfig cfg = {4U, 1U, 4U};

  // 1. 发布者构造期逐点 OOM：无 fd、flock 或 shm 段残留。
  // 1. Publisher constructor OOM at every allocation point: no fd, flock, or shm leak.
  int pub_oom_hits = 0;
  for (int nth = 1; nth <= 16; ++nth)
  {
    const size_t fds_before = CountOpenFdsAndMax();
    bool threw = false;
    {
      LibXR::TestOomHook::ScopedGuard oom(nth);
      try
      {
        SharedTopic pub(topic_name, cfg);
        TEST_ASSERT(pub.Valid());
      }
      catch (const std::bad_alloc&)
      {
        threw = true;
      }
    }
    TEST_ASSERT(CountOpenFdsAndMax() == fds_before);
    if (!threw)
    {
      UNUSED(SharedTopic::Remove(topic_name));
      break;
    }

    ++pub_oom_hits;
    errno = 0;
    const int probe_fd = shm_open(shm_name.c_str(), O_RDONLY, 0600);
    TEST_ASSERT(probe_fd < 0 && errno == ENOENT);

    SharedTopic recovery_pub(topic_name, cfg);
    TEST_ASSERT(recovery_pub.Valid());
    UNUSED(SharedTopic::Remove(topic_name));
  }
  TEST_ASSERT(pub_oom_hits >= 3);

  // 2. 附着模式与订阅者构造（topic 引用和名称打开，BROADCAST_FULL 与 BALANCE_RR）：
  //    OOM 不泄漏 fd 或 SUB_ATTACHING 槽位。
  // 2. Attach-mode LinuxSharedTopic + Subscriber constructors (topic-ref & name-opened,
  //    both BROADCAST_FULL and BALANCE_RR): no fd or SUB_ATTACHING slot leak on OOM.
  {
    SharedTopic pub(topic_name, cfg);
    TEST_ASSERT(pub.Valid());

    int attach_oom_hits = 0;
    for (int nth = 1; nth <= 16; ++nth)
    {
      const size_t fds_before = CountOpenFdsAndMax();
      bool threw = false;
      {
        LibXR::TestOomHook::ScopedGuard oom(nth);
        try
        {
          SharedTopic attached(topic_name);
          TEST_ASSERT(attached.Valid());
        }
        catch (const std::bad_alloc&)
        {
          threw = true;
        }
      }
      TEST_ASSERT(CountOpenFdsAndMax() == fds_before);
      if (!threw)
      {
        break;
      }
      ++attach_oom_hits;
    }
    TEST_ASSERT(attach_oom_hits >= 1);

    for (const auto mode : {LibXR::LinuxSharedSubscriberMode::BROADCAST_FULL,
                            LibXR::LinuxSharedSubscriberMode::BALANCE_RR})
    {
      int sub_ref_oom_hits = 0;
      for (int nth = 1; nth <= 16; ++nth)
      {
        const size_t fds_before = CountOpenFdsAndMax();
        bool threw = false;
        {
          LibXR::TestOomHook::ScopedGuard oom(nth);
          try
          {
            SharedSubscriber sub(pub, mode);
            TEST_ASSERT(sub.Valid());
          }
          catch (const std::bad_alloc&)
          {
            threw = true;
          }
        }
        TEST_ASSERT(CountOpenFdsAndMax() == fds_before);
        if (!threw)
        {
          break;
        }
        ++sub_ref_oom_hits;
        TEST_ASSERT(pub.GetSubscriberNum() == 0U);
        SharedSubscriber probe(pub, mode);
        TEST_ASSERT(probe.Valid());
      }
      TEST_ASSERT(sub_ref_oom_hits >= 2);

      int sub_name_oom_hits = 0;
      for (int nth = 1; nth <= 16; ++nth)
      {
        const size_t fds_before = CountOpenFdsAndMax();
        bool threw = false;
        {
          LibXR::TestOomHook::ScopedGuard oom(nth);
          try
          {
            SharedSubscriber sub(topic_name, mode);
            TEST_ASSERT(sub.Valid());
          }
          catch (const std::bad_alloc&)
          {
            threw = true;
          }
        }
        TEST_ASSERT(CountOpenFdsAndMax() == fds_before);
        if (!threw)
        {
          break;
        }
        ++sub_name_oom_hits;
        TEST_ASSERT(pub.GetSubscriberNum() == 0U);
        SharedSubscriber probe(topic_name, mode);
        TEST_ASSERT(probe.Valid());
      }
      TEST_ASSERT(sub_name_oom_hits >= 3);
    }
  }
  UNUSED(SharedTopic::Remove(topic_name));

  // 3. 3b：订阅槽位已满且堆耗尽时返回无效订阅者而不触发 BorrowGroup 的 bad_alloc。
  // 3. 3b: Subscriber full-slot check runs before BorrowGroup allocation, returning
  //    invalid subscriber without throwing std::bad_alloc even under OOM.
  for (const auto mode : {LibXR::LinuxSharedSubscriberMode::BROADCAST_FULL,
                          LibXR::LinuxSharedSubscriberMode::BALANCE_RR})
  {
    SharedTopic pub(topic_name, cfg);
    TEST_ASSERT(pub.Valid());

    SharedSubscriber sub1(pub, mode);
    TEST_ASSERT(sub1.Valid());
    TEST_ASSERT(pub.GetSubscriberNum() == 1U);

    bool threw = false;
    bool sub2_valid = true;
    {
      LibXR::TestOomHook::ScopedGuard oom(1);
      try
      {
        SharedSubscriber sub2(pub, mode);
        sub2_valid = sub2.Valid();
      }
      catch (const std::bad_alloc&)
      {
        threw = true;
      }
    }
    TEST_ASSERT(!threw);
    TEST_ASSERT(!sub2_valid);
    TEST_ASSERT(pub.GetSubscriberNum() == 1U);

    UNUSED(SharedTopic::Remove(topic_name));
  }
}

void TestSharedTopicOexclEmfileRollbackInForkedChild()
{
  // 4. 3c：进程仅剩 1 个空闲 fd 时执行 O_CREAT|O_EXCL，在 InitializeLayout 抛出
  //    bad_alloc 后仍能在 EMFILE 下正确 shm_unlink，不遗留零长度段。
  // 4. 3c: With literally 1 free fd remaining, O_CREAT|O_EXCL followed by
  //    InitializeLayout bad_alloc still unlinks the segment under EMFILE.
  std::fflush(nullptr);
  const pid_t child = fork();
  TEST_ASSERT(child >= 0);
  if (child == 0)
  {
    char short_topic[32] = {};
    MakeTopicName(short_topic, sizeof(short_topic), "em");
    UNUSED(SharedTopic::Remove(short_topic));
    const std::string shm_name = BuildDefaultDomainShmName(short_topic);
    const LibXR::LinuxSharedTopicConfig cfg = {4U, 1U, 4U};

    const int seed_fd = open("/dev/null", O_RDONLY);
    TEST_ASSERT(seed_fd >= 0);

    int max_fd = 2;
    (void)CountOpenFdsAndMax(&max_fd);
    struct rlimit rl = {};
    TEST_ASSERT(getrlimit(RLIMIT_NOFILE, &rl) == 0);
    const rlim_t target_limit = static_cast<rlim_t>(max_fd + 8);
    if (target_limit < rl.rlim_cur)
    {
      rl.rlim_cur = std::min(rl.rlim_max, target_limit);
      TEST_ASSERT(setrlimit(RLIMIT_NOFILE, &rl) == 0);
    }

    std::vector<int> filler_fds;
    filler_fds.reserve(16U);

    auto fill_to_one_free_fd = [&]()
    {
      for (;;)
      {
        const int dup_fd = dup(seed_fd);
        if (dup_fd < 0)
        {
          TEST_ASSERT(errno == EMFILE);
          break;
        }
        filler_fds.push_back(dup_fd);
      }
      TEST_ASSERT(!filler_fds.empty());
      close(filler_fds.back());
      filler_fds.pop_back();
    };

    auto close_fillers = [&]()
    {
      for (int fd : filler_fds)
      {
        close(fd);
      }
      filler_fds.clear();
    };

    // short_topic 命中 SSO（0 分配），BuildNameKey 与 BuildShmName 共 2 次分配，
    // 因此 nth >= 3 必进入 InitializeLayout（在 O_CREAT|O_EXCL + flock 之后）。
    // short_topic fits in SSO (0 allocs); BuildNameKey + BuildShmName take 2 allocs,
    // so nth >= 3 enters InitializeLayout right after O_CREAT|O_EXCL + TryLockFdBounded.
    int emfile_oom_hits = 0;
    for (int nth = 1; nth <= 16; ++nth)
    {
      fill_to_one_free_fd();

      bool threw = false;
      {
        LibXR::TestOomHook::ScopedGuard oom(nth);
        try
        {
          SharedTopic pub(short_topic, cfg);
          TEST_ASSERT(pub.Valid());
        }
        catch (const std::bad_alloc&)
        {
          threw = true;
        }
      }

      close_fillers();

      if (!threw)
      {
        UNUSED(SharedTopic::Remove(short_topic));
        break;
      }

      ++emfile_oom_hits;
      errno = 0;
      const int probe_fd = shm_open(shm_name.c_str(), O_RDONLY, 0600);
      TEST_ASSERT(probe_fd < 0 && errno == ENOENT);
    }

    TEST_ASSERT(emfile_oom_hits >= 4);
    close(seed_fd);
    _exit(0);
  }

  int status = 0;
  TEST_ASSERT(waitpid(child, &status, 0) == child);
  TEST_ASSERT(WIFEXITED(status) && WEXITSTATUS(status) == 0);
}
}  // namespace

namespace LibXR::TestOomHook
{
void ArmFailOnNthAlloc(int nth, void (*pre_fail_hook)()) noexcept
{
  oom_pre_fail_hook.store(pre_fail_hook, std::memory_order_release);
  oom_target_tid.store(CurrentTid(), std::memory_order_relaxed);
  oom_countdown.store(nth, std::memory_order_release);
}

void Disarm() noexcept
{
  oom_countdown.store(-1, std::memory_order_release);
  oom_target_tid.store(0, std::memory_order_relaxed);
  oom_pre_fail_hook.store(nullptr, std::memory_order_release);
}
}  // namespace LibXR::TestOomHook

void* operator new(std::size_t size)
{
  if (ShouldFailAlloc())
  {
    throw std::bad_alloc();
  }
  if (void* p = AllocOrNull(size))
  {
    return p;
  }
  throw std::bad_alloc();
}

void* operator new(std::size_t size, const std::nothrow_t&) noexcept
{
  if (ShouldFailAlloc())
  {
    return nullptr;
  }
  return AllocOrNull(size);
}

void* operator new[](std::size_t size) { return ::operator new(size); }

void* operator new[](std::size_t size, const std::nothrow_t& nt) noexcept
{
  return ::operator new(size, nt);
}

void* operator new(std::size_t size, std::align_val_t align)
{
  if (ShouldFailAlloc())
  {
    throw std::bad_alloc();
  }
  if (void* p = AllocAlignedOrNull(size, align))
  {
    return p;
  }
  throw std::bad_alloc();
}

void* operator new(std::size_t size, std::align_val_t align,
                   const std::nothrow_t&) noexcept
{
  if (ShouldFailAlloc())
  {
    return nullptr;
  }
  return AllocAlignedOrNull(size, align);
}

void* operator new[](std::size_t size, std::align_val_t align)
{
  return ::operator new(size, align);
}

void* operator new[](std::size_t size, std::align_val_t align,
                     const std::nothrow_t& nt) noexcept
{
  return ::operator new(size, align, nt);
}

void operator delete(void* ptr) noexcept { FreePtr(ptr); }
void operator delete(void* ptr, std::size_t) noexcept { FreePtr(ptr); }
void operator delete(void* ptr, const std::nothrow_t&) noexcept { FreePtr(ptr); }
void operator delete[](void* ptr) noexcept { FreePtr(ptr); }
void operator delete[](void* ptr, std::size_t) noexcept { FreePtr(ptr); }
void operator delete[](void* ptr, const std::nothrow_t&) noexcept { FreePtr(ptr); }
void operator delete(void* ptr, std::align_val_t) noexcept { FreePtr(ptr); }
void operator delete(void* ptr, std::size_t, std::align_val_t) noexcept { FreePtr(ptr); }
void operator delete(void* ptr, std::align_val_t, const std::nothrow_t&) noexcept
{
  FreePtr(ptr);
}
void operator delete[](void* ptr, std::align_val_t) noexcept { FreePtr(ptr); }
void operator delete[](void* ptr, std::size_t, std::align_val_t) noexcept
{
  FreePtr(ptr);
}
void operator delete[](void* ptr, std::align_val_t, const std::nothrow_t&) noexcept
{
  FreePtr(ptr);
}

int main()
{
  TestStdioEnsureMutexOomRollback();
  for (int nth = 1; nth <= 4; ++nth)
  {
    TestLoggerInitOomRollbackInForkedChild(nth);
  }
  TestLoggerInitOomMultiRetryInForkedChild();
  RunSharedTopicOomRollbackScenario();
  TestSharedTopicOexclEmfileRollbackInForkedChild();
  return 0;
}
#endif
