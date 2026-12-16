/**
 * @file test_linux_gpio.cpp
 * @brief LinuxGPIO uAPI 探测、无硬件错误路径与中断生命周期测试 /
 *        LinuxGPIO uAPI probe, hardware-free error-path, and interrupt-lifecycle tests.
 */

#include <fcntl.h>
#include <linux/gpio.h>
#include <poll.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <memory>
#include <mutex>
#include <unordered_map>

#include "linux_gpio.hpp"
#include "test_assert.hpp"
#include "thread.hpp"

#if !defined(XR_LINUX_GPIO_DISABLE_V2) && defined(GPIO_V2_GET_LINEINFO_IOCTL) && \
    defined(GPIO_V2_GET_LINE_IOCTL) && defined(GPIO_V2_LINE_SET_CONFIG_IOCTL) && \
    defined(GPIO_V2_LINE_GET_VALUES_IOCTL) && defined(GPIO_V2_LINE_SET_VALUES_IOCTL)
#define XR_TEST_GPIO_HAS_V2 1
#else
#define XR_TEST_GPIO_HAS_V2 0
#endif

namespace
{

using LibXR::ErrorCode;
using LibXR::GPIO;
using LibXR::LinuxGPIO;
using Clock = std::chrono::steady_clock;

template <typename Predicate>
void WaitUntil(Predicate predicate)
{
  const auto deadline = Clock::now() + std::chrono::seconds(3);
  while (!predicate())
  {
    TEST_ASSERT(Clock::now() < deadline);
    LibXR::Thread::Sleep(1);
  }
}

struct MockChip
{
  bool force_v1 = false;
  bool fail_get_line = false;
  bool fail_set_config = false;
  bool line_value = false;
  uint64_t last_v2_flags = 0U;
  uint32_t last_v1_handle_flags = 0U;
  uint32_t last_v1_event_flags = 0U;
  std::atomic<int> open_chip_fds{0};
  std::atomic<int> open_request_fds{0};
  std::atomic<size_t> v2_lineinfo_probes{0U};
  std::atomic<size_t> v2_get_line_calls{0U};
  std::atomic<size_t> v2_set_config_calls{0U};
  std::atomic<size_t> v1_event_calls{0U};
  std::atomic<size_t> poll_calls{0U};

  std::mutex mutex;
  int active_chip_fd = -1;
  int active_request_read_fd = -1;
  std::unordered_map<int, int> request_write_fds;

  ~MockChip() { CloseAllWriteFds(); }

  void CloseAllWriteFds()
  {
    std::lock_guard<std::mutex> lock(mutex);
    for (auto& kv : request_write_fds)
    {
      if (kv.second >= 0)
      {
        ::close(kv.second);
      }
    }
    request_write_fds.clear();
  }

  void PushEvents(size_t count, uint32_t event_id)
  {
    TEST_ASSERT(count > 0U && count <= 4U);
#if XR_TEST_GPIO_HAS_V2
    if (!force_v1)
    {
      std::array<gpio_v2_line_event, 4> events{};
      for (size_t i = 0U; i < count; ++i)
      {
        events[i].id = event_id;
      }
      PushRawLocked(events.data(), count * sizeof(gpio_v2_line_event));
      return;
    }
#endif
    std::array<gpioevent_data, 4> events{};
    for (size_t i = 0U; i < count; ++i)
    {
      events[i].id = event_id;
    }
    PushRawLocked(events.data(), count * sizeof(gpioevent_data));
  }

  void PushRawLocked(const void* data, size_t len)
  {
    std::lock_guard<std::mutex> lock(mutex);
    auto it = request_write_fds.find(active_request_read_fd);
    TEST_ASSERT(it != request_write_fds.end());
    const ssize_t rc = ::write(it->second, data, len);
    TEST_ASSERT(rc == static_cast<ssize_t>(len));
  }

  int CreateRequestPipe()
  {
    int fds[2] = {-1, -1};
    TEST_ASSERT(::pipe2(fds, O_NONBLOCK | O_CLOEXEC) == 0);
    std::lock_guard<std::mutex> lock(mutex);
    active_request_read_fd = fds[0];
    request_write_fds[fds[0]] = fds[1];
    open_request_fds.fetch_add(1, std::memory_order_relaxed);
    return fds[0];
  }

  int Open(const char*, int)
  {
    int fds[2] = {-1, -1};
    TEST_ASSERT(::pipe2(fds, O_CLOEXEC) == 0);
    ::close(fds[1]);
    std::lock_guard<std::mutex> lock(mutex);
    active_chip_fd = fds[0];
    open_chip_fds.fetch_add(1, std::memory_order_relaxed);
    return fds[0];
  }

  int Close(int fd)
  {
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (fd == active_chip_fd)
      {
        active_chip_fd = -1;
        open_chip_fds.fetch_sub(1, std::memory_order_relaxed);
      }
      auto it = request_write_fds.find(fd);
      if (it != request_write_fds.end())
      {
        if (it->second >= 0)
        {
          ::close(it->second);
        }
        request_write_fds.erase(it);
        if (fd == active_request_read_fd)
        {
          active_request_read_fd = -1;
        }
        open_request_fds.fetch_sub(1, std::memory_order_relaxed);
      }
    }
    return ::close(fd);
  }

  int Poll(struct pollfd* fds, size_t nfds, int timeout_ms)
  {
    poll_calls.fetch_add(1U, std::memory_order_release);
    return ::poll(fds, static_cast<nfds_t>(nfds), timeout_ms);
  }

  int Ioctl(int, unsigned long req, void* arg)
  {
    if (req == GPIO_GET_CHIPINFO_IOCTL)
    {
      auto* info = static_cast<gpiochip_info*>(arg);
      info->lines = 4U;
      return 0;
    }
#if XR_TEST_GPIO_HAS_V2
    if (req == GPIO_V2_GET_LINEINFO_IOCTL)
    {
      v2_lineinfo_probes.fetch_add(1U, std::memory_order_relaxed);
      if (force_v1)
      {
        errno = ENOTTY;
        return -1;
      }
      return 0;
    }
    if (req == GPIO_V2_GET_LINE_IOCTL)
    {
      v2_get_line_calls.fetch_add(1U, std::memory_order_relaxed);
      if (fail_get_line)
      {
        errno = EBUSY;
        return -1;
      }
      auto* req_v2 = static_cast<gpio_v2_line_request*>(arg);
      last_v2_flags = req_v2->config.flags;
      req_v2->fd = CreateRequestPipe();
      return 0;
    }
    if (req == GPIO_V2_LINE_SET_CONFIG_IOCTL)
    {
      v2_set_config_calls.fetch_add(1U, std::memory_order_relaxed);
      if (fail_set_config)
      {
        errno = EIO;
        return -1;
      }
      auto* cfg_v2 = static_cast<gpio_v2_line_config*>(arg);
      last_v2_flags = cfg_v2->flags;
      return 0;
    }
    if (req == GPIO_V2_LINE_GET_VALUES_IOCTL)
    {
      auto* vals = static_cast<gpio_v2_line_values*>(arg);
      vals->bits = line_value ? 1ULL : 0ULL;
      return 0;
    }
    if (req == GPIO_V2_LINE_SET_VALUES_IOCTL)
    {
      auto* vals = static_cast<gpio_v2_line_values*>(arg);
      line_value = (vals->bits & 1ULL) != 0ULL;
      return 0;
    }
#endif
    if (req == GPIO_GET_LINEEVENT_IOCTL)
    {
      v1_event_calls.fetch_add(1U, std::memory_order_relaxed);
      auto* ev = static_cast<gpioevent_request*>(arg);
      last_v1_handle_flags = ev->handleflags;
      last_v1_event_flags = ev->eventflags;
      ev->fd = CreateRequestPipe();
      return 0;
    }
    if (req == GPIO_GET_LINEHANDLE_IOCTL)
    {
      auto* h = static_cast<gpiohandle_request*>(arg);
      last_v1_handle_flags = h->flags;
      h->fd = CreateRequestPipe();
      return 0;
    }
#if defined(GPIOHANDLE_SET_CONFIG_IOCTL)
    if (req == GPIOHANDLE_SET_CONFIG_IOCTL)
    {
      auto* cfg = static_cast<gpiohandle_config*>(arg);
      last_v1_handle_flags = cfg->flags;
      return 0;
    }
#endif
    if (req == GPIOHANDLE_GET_LINE_VALUES_IOCTL)
    {
      auto* vals = static_cast<gpiohandle_data*>(arg);
      vals->values[0] = line_value ? 1U : 0U;
      return 0;
    }
    if (req == GPIOHANDLE_SET_LINE_VALUES_IOCTL)
    {
      auto* vals = static_cast<gpiohandle_data*>(arg);
      line_value = vals->values[0] != 0U;
      return 0;
    }
    errno = ENOTTY;
    return -1;
  }
};

class TestableLinuxGPIO : public LinuxGPIO
{
 public:
  TestableLinuxGPIO(MockChip& chip, unsigned int line = 0U)
      : LinuxGPIO(
            "/dev/mock_gpiochip", line,
            IoOps{
                [](void* ctx, const char* p, int f)
                { return static_cast<MockChip*>(ctx)->Open(p, f); },
                [](void* ctx, int fd, unsigned long r, void* a)
                { return static_cast<MockChip*>(ctx)->Ioctl(fd, r, a); },
                [](void* ctx, int fd) { return static_cast<MockChip*>(ctx)->Close(fd); },
                [](void* ctx, struct pollfd* fds, size_t nfds, int timeout_ms)
                { return static_cast<MockChip*>(ctx)->Poll(fds, nfds, timeout_ms); },
                &chip,
            })
  {
  }

  using LinuxGPIO::HasPendingInterruptPause;
};

void TestUnavailableChipLifecycle(const char* chip_path, ErrorCode expected_cfg_err)
{
  LinuxGPIO gpio(chip_path, 0U);
  static int dummy = 0;
  static auto cb = GPIO::Callback::Create([](bool, int*) {}, &dummy);
  gpio.RegisterCallback(cb);

  TEST_ASSERT(!gpio.Read());
  gpio.Write(true);
  TEST_ASSERT(gpio.EnableInterrupt() == ErrorCode::STATE_ERR);
  TEST_ASSERT(gpio.DisableInterrupt() == ErrorCode::STATE_ERR);
  TEST_ASSERT(gpio.SetConfig({GPIO::Direction::RISING_INTERRUPT, GPIO::Pull::NONE}) ==
              expected_cfg_err);
  TEST_ASSERT(gpio.EnableInterrupt() == ErrorCode::STATE_ERR);
}

void TestDestroyWhilePollingAndCallbackDisable()
{
  MockChip chip;
  {
    auto gpio = std::make_unique<TestableLinuxGPIO>(chip);
    struct State
    {
      TestableLinuxGPIO* gpio = nullptr;
      std::atomic<size_t> calls{0U};
      std::atomic<uint32_t> disable_done{0U};
    };
    static State st;
    st.gpio = gpio.get();
    st.calls.store(0U);
    st.disable_done.store(0U);
    static auto cb = GPIO::Callback::Create(
        [](bool, State* s)
        {
          s->calls.fetch_add(1U, std::memory_order_relaxed);
          TEST_ASSERT(s->gpio->DisableInterrupt() == ErrorCode::OK);
          s->disable_done.store(1U, std::memory_order_release);
        },
        &st);
    gpio->RegisterCallback(cb);
    TEST_ASSERT(gpio->SetConfig({GPIO::Direction::OUTPUT_PUSH_PULL, GPIO::Pull::NONE}) ==
                ErrorCode::OK);
    gpio->Write(true);
    TEST_ASSERT(gpio->Read());

    TEST_ASSERT(gpio->SetConfig({GPIO::Direction::RISING_INTERRUPT, GPIO::Pull::UP}) ==
                ErrorCode::OK);
    TEST_ASSERT(gpio->EnableInterrupt() == ErrorCode::OK);

    // 单次原子写入 3 个连续事件；首次回调内禁用中断后，其余 2 个旧事件被丢弃且无死锁。
    // Atomically queue 3 events; the first callback disables interrupts re-entrantly
    // without deadlock and discards the remaining 2 stale events.
    chip.PushEvents(3U, GPIOEVENT_EVENT_RISING_EDGE);
    WaitUntil([&] { return st.disable_done.load(std::memory_order_acquire) == 1U; });
    TEST_ASSERT(st.calls.load(std::memory_order_acquire) == 1U);

    // 重新使能并在新事件就绪后再禁用，确认上一批次未残留触发第 2 次；随后在工作线程进入
    // 轮询路径后直接析构，验证唤醒 Join 并归零所有 fd。
    // Re-enable, deliver one fresh event to confirm no stale carryover, then destroy
    // after the worker enters the poll path to verify clean wakeup, join, and fd
    // cleanup.
    st.disable_done.store(0U, std::memory_order_release);
    TEST_ASSERT(gpio->EnableInterrupt() == ErrorCode::OK);
    chip.PushEvents(1U, GPIOEVENT_EVENT_RISING_EDGE);
    WaitUntil([&] { return st.disable_done.load(std::memory_order_acquire) == 1U; });
    TEST_ASSERT(st.calls.load(std::memory_order_acquire) == 2U);
    const size_t polls_before = chip.poll_calls.load(std::memory_order_acquire);
    TEST_ASSERT(gpio->EnableInterrupt() == ErrorCode::OK);
    WaitUntil([&]
              { return chip.poll_calls.load(std::memory_order_acquire) > polls_before; });
    gpio.reset();
  }
  TEST_ASSERT(chip.open_request_fds.load() == 0);
  TEST_ASSERT(chip.open_chip_fds.load() == 0);
}

void RunDisableQuiescenceCase(bool self_disable_inside_callback)
{
  MockChip chip;
  TestableLinuxGPIO gpio(chip);

  struct State
  {
    TestableLinuxGPIO* gpio = nullptr;
    MockChip* chip = nullptr;
    bool self_disable = false;
    std::mutex m;
    std::condition_variable cv;
    bool entered = false;
    bool allow_exit = false;
    std::atomic<uint32_t> exited{0U};
    std::atomic<size_t> a_calls{0U};
    std::atomic<size_t> b_calls{0U};
  };
  static State st;
  st.gpio = &gpio;
  st.chip = &chip;
  st.self_disable = self_disable_inside_callback;
  st.entered = false;
  st.allow_exit = false;
  st.exited.store(0U);
  st.a_calls.store(0U);
  st.b_calls.store(0U);

  static auto cb_a = GPIO::Callback::Create(
      [](bool, State* s)
      {
        s->a_calls.fetch_add(1U, std::memory_order_relaxed);
        if (s->self_disable)
        {
          TEST_ASSERT(s->gpio->DisableInterrupt() == ErrorCode::OK);
          const size_t v2_set_after_first =
              s->chip->v2_set_config_calls.load(std::memory_order_relaxed);
          const size_t v2_get_after_first =
              s->chip->v2_get_line_calls.load(std::memory_order_relaxed);
          const size_t v1_ev_after_first =
              s->chip->v1_event_calls.load(std::memory_order_relaxed);
          TEST_ASSERT(s->gpio->DisableInterrupt() == ErrorCode::OK);
          TEST_ASSERT(s->chip->v2_set_config_calls.load(std::memory_order_relaxed) ==
                      v2_set_after_first);
          TEST_ASSERT(s->chip->v2_get_line_calls.load(std::memory_order_relaxed) ==
                      v2_get_after_first);
          TEST_ASSERT(s->chip->v1_event_calls.load(std::memory_order_relaxed) ==
                      v1_ev_after_first);
        }
        {
          std::lock_guard<std::mutex> lk(s->m);
          s->entered = true;
        }
        s->cv.notify_all();
        {
          std::unique_lock<std::mutex> lk(s->m);
          TEST_ASSERT(
              s->cv.wait_for(lk, std::chrono::seconds(2), [s] { return s->allow_exit; }));
        }
        s->exited.store(1U, std::memory_order_release);
      },
      &st);
  static auto cb_b = GPIO::Callback::Create(
      [](bool, State* s) { s->b_calls.fetch_add(1U, std::memory_order_relaxed); }, &st);

  gpio.RegisterCallback(cb_a);
  TEST_ASSERT(gpio.SetConfig({GPIO::Direction::RISING_INTERRUPT, GPIO::Pull::NONE}) ==
              ErrorCode::OK);
  TEST_ASSERT(gpio.EnableInterrupt() == ErrorCode::OK);

  chip.PushEvents(1U, GPIOEVENT_EVENT_RISING_EDGE);
  {
    std::unique_lock<std::mutex> lk(st.m);
    TEST_ASSERT(st.cv.wait_for(lk, std::chrono::seconds(2), [&] { return st.entered; }));
  }

  std::atomic<uint32_t> disable_done{0U};
  LibXR::Thread disabler;
  struct DisablerCtx
  {
    TestableLinuxGPIO* gpio;
    State* state;
    std::atomic<uint32_t>* done;
  } dctx{&gpio, &st, &disable_done};
  disabler.Create<DisablerCtx*>(
      &dctx,
      [](DisablerCtx* c)
      {
        TEST_ASSERT(c->gpio->DisableInterrupt() == ErrorCode::OK);
        TEST_ASSERT(c->state->exited.load(std::memory_order_acquire) == 1U);
        c->done->store(1U, std::memory_order_release);
      },
      "gpio_dis", 16384U, LibXR::Thread::Priority::MEDIUM);

  WaitUntil([&] { return gpio.HasPendingInterruptPause(); });
  TEST_ASSERT(disable_done.load(std::memory_order_acquire) == 0U);

  {
    std::lock_guard<std::mutex> lk(st.m);
    st.allow_exit = true;
  }
  st.cv.notify_all();
  TEST_ASSERT(disabler.Join() == ErrorCode::OK);
  TEST_ASSERT(disable_done.load(std::memory_order_acquire) == 1U);

  TEST_ASSERT(gpio.RegisterCallback(cb_b) == ErrorCode::OK);
  TEST_ASSERT(gpio.EnableInterrupt() == ErrorCode::OK);
  chip.PushEvents(1U, GPIOEVENT_EVENT_RISING_EDGE);
  WaitUntil([&] { return st.b_calls.load(std::memory_order_acquire) == 1U; });
  TEST_ASSERT(st.a_calls.load() == 1U);
}

void TestReconfigIsolatesStaleEventsAndRecoversErrors()
{
#if XR_TEST_GPIO_HAS_V2
  MockChip chip;
  TestableLinuxGPIO gpio(chip);
  TEST_ASSERT(chip.v2_lineinfo_probes.load() == 1U);

  struct State
  {
    TestableLinuxGPIO* gpio = nullptr;
    MockChip* chip = nullptr;
    std::atomic<size_t> calls{0U};
    std::atomic<uint32_t> reconfig_done{0U};
  };
  static State st;
  st.gpio = &gpio;
  st.chip = &chip;
  st.calls.store(0U);
  st.reconfig_done.store(0U);

  static auto cb = GPIO::Callback::Create(
      [](bool, State* s)
      {
        const size_t n = s->calls.fetch_add(1U, std::memory_order_acq_rel) + 1U;
        if (n == 1U)
        {
          // 回调执行期间旧 request_fd 内核队列中仍残留未读事件，随后切换边沿方向：
          // v2 必须重新申请 request fd 以隔离旧队列，绝不能沿用旧 fd 误派发第 2 次。
          // Queue a stale event in the old request fd before switching edge direction;
          // v2 must reopen the request fd so the stale event is never dispatched.
          s->chip->PushEvents(1U, GPIO_V2_LINE_EVENT_RISING_EDGE);
          TEST_ASSERT(s->gpio->SetConfig({GPIO::Direction::FALL_INTERRUPT,
                                          GPIO::Pull::NONE}) == ErrorCode::OK);
          s->reconfig_done.store(1U, std::memory_order_release);
        }
      },
      &st);

  gpio.RegisterCallback(cb);
  TEST_ASSERT(gpio.SetConfig({GPIO::Direction::RISING_INTERRUPT, GPIO::Pull::NONE}) ==
              ErrorCode::OK);
  TEST_ASSERT(gpio.EnableInterrupt() == ErrorCode::OK);
  TEST_ASSERT(chip.v2_get_line_calls.load() == 2U);
  TEST_ASSERT((chip.last_v2_flags & GPIO_V2_LINE_FLAG_EDGE_RISING) != 0U);
  TEST_ASSERT((chip.last_v2_flags & GPIO_V2_LINE_FLAG_EDGE_FALLING) == 0U);

  // 1. 拉高/下拉同边沿重配置失败：原中断仍保持使能且可继续工作。
  // 1. Failed in-place set-config preserves active interrupt state.
  chip.fail_set_config = true;
  TEST_ASSERT(gpio.SetConfig({GPIO::Direction::RISING_INTERRUPT, GPIO::Pull::UP}) ==
              ErrorCode::FAILED);
  chip.fail_set_config = false;
  TEST_ASSERT(gpio.SetConfig({GPIO::Direction::RISING_INTERRUPT, GPIO::Pull::UP}) ==
              ErrorCode::OK);
  TEST_ASSERT(chip.v2_set_config_calls.load() == 2U);
  TEST_ASSERT((chip.last_v2_flags & GPIO_V2_LINE_FLAG_BIAS_PULL_UP) != 0U);

  // 2. 触发事件并切换边沿方向，验证旧队列残留事件被隔离，新 fd 上的事件正常到达。
  // 2. Trigger edge-direction switch and verify stale queued event is dropped.
  chip.PushEvents(1U, GPIO_V2_LINE_EVENT_RISING_EDGE);
  WaitUntil([&] { return st.reconfig_done.load(std::memory_order_acquire) == 1U; });
  TEST_ASSERT(chip.v2_get_line_calls.load() == 3U);
  TEST_ASSERT((chip.last_v2_flags & GPIO_V2_LINE_FLAG_EDGE_FALLING) != 0U);
  TEST_ASSERT((chip.last_v2_flags & GPIO_V2_LINE_FLAG_EDGE_RISING) == 0U);

  chip.PushEvents(1U, GPIO_V2_LINE_EVENT_FALLING_EDGE);
  WaitUntil([&] { return st.calls.load(std::memory_order_acquire) == 2U; });
  TEST_ASSERT(st.calls.load(std::memory_order_acquire) == 2U);

  // 3. 切换中断方向时 Reopen 瞬时失败：释放旧 fd
  // 后重试同一中断方向仍保留使能态并正常派发事件。
  // 3. Transient reopen failure across interrupt edge switch preserves IRQ enable on
  // retry.
  chip.fail_get_line = true;
  TEST_ASSERT(gpio.SetConfig({GPIO::Direction::RISING_INTERRUPT, GPIO::Pull::NONE}) ==
              ErrorCode::FAILED);
  TEST_ASSERT(chip.open_request_fds.load() == 0);
  chip.fail_get_line = false;
  TEST_ASSERT(gpio.SetConfig({GPIO::Direction::RISING_INTERRUPT, GPIO::Pull::NONE}) ==
              ErrorCode::OK);
  TEST_ASSERT(chip.open_request_fds.load() == 1);
  TEST_ASSERT((chip.last_v2_flags & GPIO_V2_LINE_FLAG_EDGE_RISING) != 0U);
  TEST_ASSERT((chip.last_v2_flags & GPIO_V2_LINE_FLAG_EDGE_FALLING) == 0U);
  chip.PushEvents(1U, GPIO_V2_LINE_EVENT_RISING_EDGE);
  WaitUntil([&] { return st.calls.load(std::memory_order_acquire) == 3U; });
  TEST_ASSERT(st.calls.load(std::memory_order_acquire) == 3U);

  // 4a. DisableInterrupt() 在重开失败时仍须清零逻辑使能态，防止后续 SetConfig
  // 意外恢复中断。
  // 4a. Failed reopen inside DisableInterrupt() still clears logical IRQ enable state.
  chip.fail_get_line = true;
  TEST_ASSERT(gpio.DisableInterrupt() == ErrorCode::FAILED);
  TEST_ASSERT(chip.open_request_fds.load() == 0);
  chip.fail_get_line = false;
  TEST_ASSERT(gpio.SetConfig({GPIO::Direction::RISING_INTERRUPT, GPIO::Pull::NONE}) ==
              ErrorCode::OK);
  TEST_ASSERT(chip.open_request_fds.load() == 1);
  TEST_ASSERT((chip.last_v2_flags & GPIO_V2_LINE_FLAG_EDGE_RISING) == 0U);
  TEST_ASSERT(gpio.EnableInterrupt() == ErrorCode::OK);
  TEST_ASSERT((chip.last_v2_flags & GPIO_V2_LINE_FLAG_EDGE_RISING) != 0U);
  chip.PushEvents(1U, GPIO_V2_LINE_EVENT_RISING_EDGE);
  WaitUntil([&] { return st.calls.load(std::memory_order_acquire) == 4U; });
  TEST_ASSERT(st.calls.load(std::memory_order_acquire) == 4U);

  // 4b. SetConfig 切中断重开失败留下 fd == -1 后，DisableInterrupt()
  // 须可清除使能并允许换绑回调。
  // 4b. After failed interrupt SetConfig (fd == -1), DisableInterrupt() clears enable so
  //     RegisterCallback() + EnableInterrupt() activates the new callback.
  chip.fail_get_line = true;
  TEST_ASSERT(gpio.SetConfig({GPIO::Direction::FALL_INTERRUPT, GPIO::Pull::NONE}) ==
              ErrorCode::FAILED);
  TEST_ASSERT(chip.open_request_fds.load() == 0);
  TEST_ASSERT(gpio.DisableInterrupt() == ErrorCode::OK);
  static std::atomic<size_t> cb2_calls{0U};
  cb2_calls.store(0U);
  static auto cb2 = GPIO::Callback::Create(
      [](bool, std::atomic<size_t>* c) { c->fetch_add(1U, std::memory_order_release); },
      &cb2_calls);
  gpio.RegisterCallback(cb2);
  chip.fail_get_line = false;
  TEST_ASSERT(gpio.SetConfig({GPIO::Direction::FALL_INTERRUPT, GPIO::Pull::NONE}) ==
              ErrorCode::OK);
  TEST_ASSERT((chip.last_v2_flags & GPIO_V2_LINE_FLAG_EDGE_FALLING) == 0U);
  TEST_ASSERT(gpio.EnableInterrupt() == ErrorCode::OK);
  TEST_ASSERT((chip.last_v2_flags & GPIO_V2_LINE_FLAG_EDGE_FALLING) != 0U);
  chip.PushEvents(1U, GPIO_V2_LINE_EVENT_FALLING_EDGE);
  WaitUntil([&] { return cb2_calls.load(std::memory_order_acquire) == 1U; });
  TEST_ASSERT(cb2_calls.load(std::memory_order_acquire) == 1U);
  TEST_ASSERT(st.calls.load(std::memory_order_acquire) == 4U);

  // 5. 切换回 INPUT 时 Reopen 失败后 request fd 归零无泄漏，随后重试可恢复。
  // 5. Failed reopen back to INPUT leaves zero leaked request fds and later SetConfig
  // recovers.
  chip.fail_get_line = true;
  TEST_ASSERT(gpio.SetConfig({GPIO::Direction::INPUT, GPIO::Pull::NONE}) ==
              ErrorCode::FAILED);
  TEST_ASSERT(chip.open_request_fds.load() == 0);
  chip.fail_get_line = false;
  TEST_ASSERT(gpio.SetConfig({GPIO::Direction::INPUT, GPIO::Pull::NONE}) ==
              ErrorCode::OK);
  TEST_ASSERT(chip.open_request_fds.load() == 1);
#endif
}

void TestV1FallbackLifecycle()
{
  MockChip chip;
  chip.force_v1 = true;
  TestableLinuxGPIO gpio(chip);

  static std::atomic<size_t> calls{0U};
  calls.store(0U);
  static auto cb =
      GPIO::Callback::Create([](bool, std::atomic<size_t>* c)
                             { c->fetch_add(1U, std::memory_order_relaxed); }, &calls);
  gpio.RegisterCallback(cb);

  TEST_ASSERT(gpio.SetConfig({GPIO::Direction::OUTPUT_PUSH_PULL, GPIO::Pull::NONE}) ==
              ErrorCode::OK);
  TEST_ASSERT((chip.last_v1_handle_flags & GPIOHANDLE_REQUEST_OUTPUT) != 0U);
  gpio.Write(true);
  TEST_ASSERT(gpio.Read());

  TEST_ASSERT(gpio.SetConfig({GPIO::Direction::FALL_RISING_INTERRUPT,
                              GPIO::Pull::NONE}) == ErrorCode::OK);
  TEST_ASSERT(gpio.EnableInterrupt() == ErrorCode::OK);
  TEST_ASSERT(chip.v1_event_calls.load() == 1U);
  TEST_ASSERT(chip.last_v1_event_flags == GPIOEVENT_REQUEST_BOTH_EDGES);

  chip.PushEvents(1U, GPIOEVENT_EVENT_FALLING_EDGE);
  WaitUntil([&] { return calls.load(std::memory_order_acquire) == 1U; });
  TEST_ASSERT(gpio.DisableInterrupt() == ErrorCode::OK);
}

}  // namespace

void test_linux_gpio()
{
  TestUnavailableChipLifecycle("/dev/nonexistent_libxr_gpiochip", ErrorCode::INIT_ERR);
  TestUnavailableChipLifecycle("/dev/null", ErrorCode::FAILED);
  TestDestroyWhilePollingAndCallbackDisable();
  RunDisableQuiescenceCase(false);
  RunDisableQuiescenceCase(true);
  TestReconfigIsolatesStaleEventsAndRecoversErrors();
  TestV1FallbackLifecycle();
}
