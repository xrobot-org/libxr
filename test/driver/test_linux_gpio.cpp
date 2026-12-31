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
#include <functional>
#include <memory>
#include <mutex>
#include <unordered_map>
#include <vector>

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
  size_t fail_set_config_count = 0U;
  uint64_t fail_set_config_mask = 0U;
  bool line_value = false;
  uint64_t last_v2_flags = 0U;
  std::vector<uint64_t> v2_set_config_flags;
  std::function<void(uint64_t)> on_v2_set_config;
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
    TEST_ASSERT(count > 0U);
#if XR_TEST_GPIO_HAS_V2
    if (!force_v1)
    {
      std::vector<gpio_v2_line_event> ev(count);
      for (size_t i = 0U; i < count; ++i)
      {
        ev[i].id = event_id;
      }
      PushRawLocked(ev.data(), count * sizeof(gpio_v2_line_event));
      return;
    }
#endif
    std::vector<gpioevent_data> ev(count);
    for (size_t i = 0U; i < count; ++i)
    {
      ev[i].id = event_id;
    }
    PushRawLocked(ev.data(), count * sizeof(gpioevent_data));
  }
  void PushRawLocked(const void* data, size_t len)
  {
    int write_fd = -1;
    {
      std::lock_guard<std::mutex> lock(mutex);
      auto it = request_write_fds.find(active_request_read_fd);
      TEST_ASSERT(it != request_write_fds.end());
      write_fd = it->second;
    }
    const auto* ptr = static_cast<const uint8_t*>(data);
    size_t sent = 0U;
    while (sent < len)
    {
      const ssize_t n = ::write(write_fd, ptr + sent, len - sent);
      TEST_ASSERT(n > 0);
      sent += static_cast<size_t>(n);
    }
  }
  int CreateRequestPipe()
  {
    int fds[2] = {-1, -1};
    TEST_ASSERT(::pipe2(fds, O_NONBLOCK | O_CLOEXEC) == 0);
    std::lock_guard<std::mutex> lock(mutex);
    request_write_fds[active_request_read_fd = fds[0]] = fds[1];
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
    auto fail = [](int err)
    {
      errno = err;
      return -1;
    };
    switch (req)
    {
      case GPIO_GET_CHIPINFO_IOCTL:
        static_cast<gpiochip_info*>(arg)->lines = 4U;
        return 0;
#if XR_TEST_GPIO_HAS_V2
      case GPIO_V2_GET_LINEINFO_IOCTL:
        v2_lineinfo_probes.fetch_add(1U, std::memory_order_relaxed);
        return force_v1 ? fail(ENOTTY) : 0;
      case GPIO_V2_GET_LINE_IOCTL:
        v2_get_line_calls.fetch_add(1U, std::memory_order_relaxed);
        if (fail_get_line)
        {
          return fail(EBUSY);
        }
        last_v2_flags = static_cast<gpio_v2_line_request*>(arg)->config.flags;
        static_cast<gpio_v2_line_request*>(arg)->fd = CreateRequestPipe();
        return 0;
      case GPIO_V2_LINE_SET_CONFIG_IOCTL:
      {
        v2_set_config_calls.fetch_add(1U, std::memory_order_relaxed);
        const uint64_t req_flags = static_cast<gpio_v2_line_config*>(arg)->flags;
        const bool match_mask =
            (fail_set_config_mask != 0U) && ((req_flags & fail_set_config_mask) != 0U);
        if (fail_set_config || match_mask || (fail_set_config_count > 0U))
        {
          if (fail_set_config_count > 0U)
          {
            --fail_set_config_count;
          }
          return fail(EIO);
        }
        last_v2_flags = req_flags;
        v2_set_config_flags.push_back(req_flags);
        if (on_v2_set_config)
        {
          on_v2_set_config(req_flags);
        }
        return 0;
      }
      case GPIO_V2_LINE_GET_VALUES_IOCTL:
        static_cast<gpio_v2_line_values*>(arg)->bits = line_value ? 1ULL : 0ULL;
        return 0;
      case GPIO_V2_LINE_SET_VALUES_IOCTL:
        line_value = (static_cast<gpio_v2_line_values*>(arg)->bits & 1ULL) != 0ULL;
        return 0;
#endif
      case GPIO_GET_LINEEVENT_IOCTL:
      {
        v1_event_calls.fetch_add(1U, std::memory_order_relaxed);
        auto* ev = static_cast<gpioevent_request*>(arg);
        last_v1_handle_flags = ev->handleflags;
        last_v1_event_flags = ev->eventflags;
        ev->fd = CreateRequestPipe();
        return 0;
      }
      case GPIO_GET_LINEHANDLE_IOCTL:
        last_v1_handle_flags = static_cast<gpiohandle_request*>(arg)->flags;
        static_cast<gpiohandle_request*>(arg)->fd = CreateRequestPipe();
        return 0;
#if defined(GPIOHANDLE_SET_CONFIG_IOCTL)
      case GPIOHANDLE_SET_CONFIG_IOCTL:
        last_v1_handle_flags = static_cast<gpiohandle_config*>(arg)->flags;
        return 0;
#endif
      case GPIOHANDLE_GET_LINE_VALUES_IOCTL:
        static_cast<gpiohandle_data*>(arg)->values[0] = line_value ? 1U : 0U;
        return 0;
      case GPIOHANDLE_SET_LINE_VALUES_IOCTL:
        line_value = static_cast<gpiohandle_data*>(arg)->values[0] != 0U;
        return 0;
      default:
        return fail(ENOTTY);
    }
  }
};

class TestableLinuxGPIO : public LinuxGPIO
{
 public:
  static int OpenOp(void* c, const char* p, int f)
  {
    return static_cast<MockChip*>(c)->Open(p, f);
  }
  static int IoctlOp(void* c, int fd, unsigned long r, void* a)
  {
    return static_cast<MockChip*>(c)->Ioctl(fd, r, a);
  }
  static int CloseOp(void* c, int fd) { return static_cast<MockChip*>(c)->Close(fd); }
  static int PollOp(void* c, struct pollfd* fds, size_t nfds, int tmo)
  {
    return static_cast<MockChip*>(c)->Poll(fds, nfds, tmo);
  }
  TestableLinuxGPIO(MockChip& chip, unsigned int line = 0U)
      : LinuxGPIO("/dev/mock_gpiochip", line,
                  IoOps{OpenOp, IoctlOp, CloseOp, PollOp, &chip})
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
  TEST_ASSERT(gpio.EnableInterrupt() == ErrorCode::STATE_ERR &&
              gpio.DisableInterrupt() == ErrorCode::STATE_ERR &&
              gpio.SetConfig({GPIO::Direction::RISING_INTERRUPT, GPIO::Pull::NONE}) ==
                  expected_cfg_err &&
              gpio.EnableInterrupt() == ErrorCode::STATE_ERR);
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
    TEST_ASSERT(gpio->Read() &&
                gpio->SetConfig({GPIO::Direction::RISING_INTERRUPT, GPIO::Pull::UP}) ==
                    ErrorCode::OK &&
                gpio->EnableInterrupt() == ErrorCode::OK);
    for (auto [n_ev, exp_calls] : {std::pair{3U, 1U}, std::pair{1U, 2U}})
    {
      st.disable_done.store(0U, std::memory_order_release);
      if (exp_calls == 2U) TEST_ASSERT(gpio->EnableInterrupt() == ErrorCode::OK);
      chip.PushEvents(n_ev, GPIOEVENT_EVENT_RISING_EDGE);
      WaitUntil([&] { return st.disable_done.load(std::memory_order_acquire) == 1U; });
      TEST_ASSERT(st.calls.load(std::memory_order_acquire) == exp_calls);
    }
    const size_t polls = chip.poll_calls.load(std::memory_order_acquire);
    TEST_ASSERT(gpio->EnableInterrupt() == ErrorCode::OK);
    WaitUntil([&] { return chip.poll_calls.load(std::memory_order_acquire) > polls; });
    gpio.reset();
  }
  TEST_ASSERT(chip.open_request_fds.load() == 0 && chip.open_chip_fds.load() == 0);
}

void RunDisableQuiescenceCase(bool self_disable)
{
  MockChip chip;
  TestableLinuxGPIO gpio(chip);
  struct State
  {
    TestableLinuxGPIO* gpio = nullptr;
    MockChip* chip = nullptr;
    bool self_disable = false, entered = false, allow_exit = false;
    std::mutex m;
    std::condition_variable cv;
    std::atomic<uint32_t> exited{0U};
    std::atomic<size_t> a_calls{0U}, b_calls{0U};
  };
  static State st;
  st.gpio = &gpio;
  st.chip = &chip;
  st.self_disable = self_disable;
  st.entered = st.allow_exit = false;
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
          const size_t sc = s->chip->v2_set_config_calls.load(std::memory_order_relaxed),
                       gl = s->chip->v2_get_line_calls.load(std::memory_order_relaxed),
                       ev = s->chip->v1_event_calls.load(std::memory_order_relaxed);
          TEST_ASSERT(s->gpio->DisableInterrupt() == ErrorCode::OK &&
                      s->chip->v2_set_config_calls.load(std::memory_order_relaxed) ==
                          sc &&
                      s->chip->v2_get_line_calls.load(std::memory_order_relaxed) == gl &&
                      s->chip->v1_event_calls.load(std::memory_order_relaxed) == ev);
        }
        {
          std::lock_guard<std::mutex> lk(s->m);
          s->entered = true;
        }
        s->cv.notify_all();
        std::unique_lock<std::mutex> lk(s->m);
        TEST_ASSERT(
            s->cv.wait_for(lk, std::chrono::seconds(2), [s] { return s->allow_exit; }));
        s->exited.store(1U, std::memory_order_release);
      },
      &st);
  static auto cb_b = GPIO::Callback::Create(
      [](bool, State* s) { s->b_calls.fetch_add(1U, std::memory_order_relaxed); }, &st);

  gpio.RegisterCallback(cb_a);
  TEST_ASSERT(gpio.SetConfig({GPIO::Direction::RISING_INTERRUPT, GPIO::Pull::NONE}) ==
                  ErrorCode::OK &&
              gpio.EnableInterrupt() == ErrorCode::OK);
  chip.PushEvents(1U, GPIOEVENT_EVENT_RISING_EDGE);
  {
    std::unique_lock<std::mutex> lk(st.m);
    TEST_ASSERT(st.cv.wait_for(lk, std::chrono::seconds(2), [&] { return st.entered; }));
  }

  std::atomic<uint32_t> disable_done{0U};
  struct DisablerCtx
  {
    TestableLinuxGPIO* gpio;
    State* state;
    std::atomic<uint32_t>* done;
  } dctx{&gpio, &st, &disable_done};
  LibXR::Thread disabler;
  disabler.Create<DisablerCtx*>(
      &dctx,
      [](DisablerCtx* c)
      {
        TEST_ASSERT(c->gpio->DisableInterrupt() == ErrorCode::OK &&
                    c->state->exited.load(std::memory_order_acquire) == 1U);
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
  TEST_ASSERT(disabler.Join() == ErrorCode::OK &&
              disable_done.load(std::memory_order_acquire) == 1U &&
              gpio.RegisterCallback(cb_b) == ErrorCode::OK &&
              gpio.EnableInterrupt() == ErrorCode::OK);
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
        if (s->calls.fetch_add(1U, std::memory_order_acq_rel) == 0U)
        {
          s->chip->PushEvents(1U, GPIO_V2_LINE_EVENT_RISING_EDGE);
          TEST_ASSERT(s->gpio->SetConfig({GPIO::Direction::FALL_INTERRUPT,
                                          GPIO::Pull::NONE}) == ErrorCode::OK);
          s->reconfig_done.store(1U, std::memory_order_release);
        }
      },
      &st);
  auto wait_calls = [&](size_t target)
  { WaitUntil([&] { return st.calls.load(std::memory_order_acquire) == target; }); };
  auto set_cfg = [&](GPIO::Direction dir, GPIO::Pull pull = GPIO::Pull::NONE)
  { return gpio.SetConfig({dir, pull}); };
  auto push_and_wait = [&](uint32_t ev, size_t n)
  {
    chip.PushEvents(1U, ev);
    wait_calls(n);
  };
  auto expect_reopen_recover = [&](GPIO::Direction dir, uint64_t expected_flag)
  {
    chip.fail_get_line = true;
    TEST_ASSERT(set_cfg(dir) == ErrorCode::FAILED && chip.open_request_fds.load() == 0);
    chip.fail_get_line = false;
    TEST_ASSERT(set_cfg(dir) == ErrorCode::OK && chip.open_request_fds.load() == 1 &&
                (chip.last_v2_flags & expected_flag) != 0U);
  };

  gpio.RegisterCallback(cb);
  TEST_ASSERT(set_cfg(GPIO::Direction::RISING_INTERRUPT) == ErrorCode::OK &&
              gpio.EnableInterrupt() == ErrorCode::OK &&
              chip.v2_get_line_calls.load() == 2U &&
              (chip.last_v2_flags & GPIO_V2_LINE_FLAG_EDGE_RISING) != 0U &&
              (chip.last_v2_flags & GPIO_V2_LINE_FLAG_EDGE_FALLING) == 0U);

  chip.fail_set_config_count = 1U;
  TEST_ASSERT(set_cfg(GPIO::Direction::RISING_INTERRUPT, GPIO::Pull::UP) ==
                  ErrorCode::FAILED &&
              chip.open_request_fds.load() == 1 &&
              (chip.last_v2_flags & GPIO_V2_LINE_FLAG_EDGE_RISING) != 0U &&
              (chip.last_v2_flags & GPIO_V2_LINE_FLAG_BIAS_PULL_UP) == 0U);
  TEST_ASSERT(set_cfg(GPIO::Direction::RISING_INTERRUPT, GPIO::Pull::UP) ==
                  ErrorCode::OK &&
              chip.v2_set_config_calls.load() == 3U &&
              (chip.last_v2_flags & GPIO_V2_LINE_FLAG_BIAS_PULL_UP) != 0U);

  // 2. 触发事件并切换边沿方向：复用现有 request fd、先切回 INPUT 清空旧事件，再启用
  //    新边沿（且不吞掉新边沿安装时到达的事件）。
  // 2. Trigger edge-direction switch via v2 set-config: reuse request fd, detach edge
  //    and drain stale events first, then arm the new edge without draining post-arm
  //    events.
  chip.PushEvents(1U, GPIO_V2_LINE_EVENT_RISING_EDGE);
  WaitUntil([&] { return st.reconfig_done.load(std::memory_order_acquire) == 1U; });
  TEST_ASSERT(chip.v2_get_line_calls.load() == 2U &&
              chip.v2_set_config_calls.load() == 5U &&
              chip.open_request_fds.load() == 1 &&
              (chip.last_v2_flags & GPIO_V2_LINE_FLAG_EDGE_FALLING) != 0U &&
              (chip.last_v2_flags & GPIO_V2_LINE_FLAG_EDGE_RISING) == 0U);
  push_and_wait(GPIO_V2_LINE_EVENT_FALLING_EDGE, 2U);

  // 3. v2 切换边沿重配置失败但恢复旧配置成功：保留旧 request fd 与旧边沿监听，
  //    旧边沿事件仍可触发，随后重试切换成功。
  // 3. Failed v2 edge-switch where restoring current_config_ succeeds preserves
  //    request fd and old edge until a subsequent switch succeeds.
  chip.fail_set_config_count = 1U;
  TEST_ASSERT(set_cfg(GPIO::Direction::RISING_INTERRUPT) == ErrorCode::FAILED &&
              chip.open_request_fds.load() == 1 &&
              (chip.last_v2_flags & GPIO_V2_LINE_FLAG_EDGE_FALLING) != 0U &&
              (chip.last_v2_flags & GPIO_V2_LINE_FLAG_EDGE_RISING) == 0U);
  push_and_wait(GPIO_V2_LINE_EVENT_FALLING_EDGE, 3U);

  TEST_ASSERT(set_cfg(GPIO::Direction::RISING_INTERRUPT) == ErrorCode::OK &&
              chip.open_request_fds.load() == 1 && chip.v2_get_line_calls.load() == 2U &&
              chip.v2_set_config_calls.load() == 9U &&
              (chip.last_v2_flags & GPIO_V2_LINE_FLAG_EDGE_RISING) != 0U &&
              (chip.last_v2_flags & GPIO_V2_LINE_FLAG_EDGE_FALLING) == 0U);
  push_and_wait(GPIO_V2_LINE_EVENT_RISING_EDGE, 4U);

  // 4a. DisableInterrupt() 在重开失败时仍须清零逻辑使能态，防止后续 SetConfig
  //     意外恢复中断。
  // 4a. DisableInterrupt() clears logical IRQ enable even when reopen fails, preventing
  //     subsequent SetConfig() from accidentally re-enabling interrupts.
  chip.fail_get_line = true;
  TEST_ASSERT(gpio.DisableInterrupt() == ErrorCode::FAILED &&
              chip.open_request_fds.load() == 0);
  chip.fail_get_line = false;
  TEST_ASSERT(set_cfg(GPIO::Direction::RISING_INTERRUPT) == ErrorCode::OK &&
              chip.open_request_fds.load() == 1 &&
              (chip.last_v2_flags & GPIO_V2_LINE_FLAG_EDGE_RISING) == 0U &&
              gpio.EnableInterrupt() == ErrorCode::OK &&
              (chip.last_v2_flags & GPIO_V2_LINE_FLAG_EDGE_RISING) != 0U);
  push_and_wait(GPIO_V2_LINE_EVENT_RISING_EDGE, 5U);

  // 4b. SetConfig 在需要重开且失败留下 fd == -1 时，须同步清零逻辑使能态，后续切回
  //     中断方向不会误启用旧中断，且换绑回调 + EnableInterrupt() 可正常生效。
  // 4b. When a reopen-requiring SetConfig fails leaving fd == -1, logical IRQ enable is
  //     cleared so rebinding callback + SetConfig + EnableInterrupt() works cleanly.
  chip.fail_get_line = true;
  TEST_ASSERT(set_cfg(GPIO::Direction::INPUT) == ErrorCode::FAILED &&
              chip.open_request_fds.load() == 0 &&
              gpio.DisableInterrupt() == ErrorCode::STATE_ERR);
  static std::atomic<size_t> cb2_calls{0U};
  cb2_calls.store(0U);
  static auto cb2 = GPIO::Callback::Create(
      [](bool, std::atomic<size_t>* c) { c->fetch_add(1U, std::memory_order_release); },
      &cb2_calls);
  gpio.RegisterCallback(cb2);
  chip.fail_get_line = false;
  TEST_ASSERT(set_cfg(GPIO::Direction::FALL_INTERRUPT) == ErrorCode::OK &&
              (chip.last_v2_flags & GPIO_V2_LINE_FLAG_EDGE_FALLING) == 0U &&
              gpio.EnableInterrupt() == ErrorCode::OK &&
              (chip.last_v2_flags & GPIO_V2_LINE_FLAG_EDGE_FALLING) != 0U);
  chip.PushEvents(1U, GPIO_V2_LINE_EVENT_FALLING_EDGE);
  WaitUntil([&] { return cb2_calls.load(std::memory_order_acquire) == 1U; });
  TEST_ASSERT(st.calls.load(std::memory_order_acquire) == 5U);
  expect_reopen_recover(GPIO::Direction::INPUT, GPIO_V2_LINE_FLAG_INPUT);
#endif
}

void TestV2EdgeSwitchDrainAndRestoreFailure()
{
#if XR_TEST_GPIO_HAS_V2
  // 1. SET_CONFIG 在第二步安装新边沿失败但恢复 current_config_ 成功时，保留使能与旧边沿。
  {
    MockChip chip;
    TestableLinuxGPIO gpio(chip);
    static std::atomic<size_t> calls{0U};
    calls.store(0U);
    static auto cb =
        GPIO::Callback::Create([](bool, std::atomic<size_t>* c)
                               { c->fetch_add(1U, std::memory_order_release); }, &calls);
    gpio.RegisterCallback(cb);
    TEST_ASSERT(gpio.SetConfig({GPIO::Direction::RISING_INTERRUPT, GPIO::Pull::NONE}) ==
                    ErrorCode::OK &&
                gpio.EnableInterrupt() == ErrorCode::OK);

    chip.fail_set_config_mask = GPIO_V2_LINE_FLAG_EDGE_FALLING;
    TEST_ASSERT(gpio.SetConfig({GPIO::Direction::FALL_INTERRUPT, GPIO::Pull::NONE}) ==
                    ErrorCode::FAILED &&
                chip.open_request_fds.load() == 1 &&
                (chip.last_v2_flags & GPIO_V2_LINE_FLAG_EDGE_RISING) != 0U &&
                (chip.last_v2_flags & GPIO_V2_LINE_FLAG_EDGE_FALLING) == 0U);
    chip.fail_set_config_mask = 0U;
    chip.PushEvents(1U, GPIO_V2_LINE_EVENT_RISING_EDGE);
    WaitUntil([&] { return calls.load(std::memory_order_acquire) == 1U; });

    // 2. SET_CONFIG 与恢复 current_config_ 均失败时，关闭 request_fd_、清除使能态，
    //    随后 SetConfig + EnableInterrupt() 可重新建立中断。
    chip.fail_set_config = true;
    TEST_ASSERT(gpio.SetConfig({GPIO::Direction::FALL_INTERRUPT, GPIO::Pull::NONE}) ==
                    ErrorCode::FAILED &&
                chip.open_request_fds.load() == 0 &&
                gpio.EnableInterrupt() == ErrorCode::STATE_ERR &&
                gpio.DisableInterrupt() == ErrorCode::STATE_ERR);
    chip.fail_set_config = false;
    TEST_ASSERT(gpio.SetConfig({GPIO::Direction::FALL_INTERRUPT, GPIO::Pull::NONE}) ==
                    ErrorCode::OK &&
                chip.open_request_fds.load() == 1 &&
                (chip.last_v2_flags & GPIO_V2_LINE_FLAG_EDGE_FALLING) == 0U);
    chip.PushEvents(1U, GPIO_V2_LINE_EVENT_FALLING_EDGE);
    LibXR::Thread::Sleep(15);
    TEST_ASSERT(calls.load(std::memory_order_acquire) == 1U);
    TEST_ASSERT(gpio.EnableInterrupt() == ErrorCode::OK &&
                (chip.last_v2_flags & GPIO_V2_LINE_FLAG_EDGE_FALLING) != 0U);
    chip.PushEvents(1U, GPIO_V2_LINE_EVENT_FALLING_EDGE);
    WaitUntil([&] { return calls.load(std::memory_order_acquire) == 2U; });
  }

  // 3. 切换 RISING -> FALLING：先清边沿并排空旧队列（受 4x64=256 上界限制），再安装
  //    FALLING 且不吞掉安装时刻及之后到达的新事件。
  {
    MockChip chip;
    TestableLinuxGPIO gpio(chip);
    struct DrainState
    {
      TestableLinuxGPIO* gpio = nullptr;
      MockChip* chip = nullptr;
      std::atomic<size_t> calls{0U};
      std::atomic<uint32_t> switched{0U};
    };
    static DrainState st;
    st.gpio = &gpio;
    st.chip = &chip;
    st.calls.store(0U);
    st.switched.store(0U);

    static auto cb = GPIO::Callback::Create(
        [](bool, DrainState* s)
        {
          if (s->calls.fetch_add(1U, std::memory_order_acq_rel) == 0U)
          {
            // 写入 >256 个旧事件（260 * 48B < 64KB pipe 缓冲），并在启用 FALLING 时注入
            // 1 个新事件以验证既触发 256 上界又不吞新事件。
            s->chip->PushEvents(260U, GPIO_V2_LINE_EVENT_RISING_EDGE);
            s->chip->v2_set_config_flags.clear();
            s->chip->on_v2_set_config = [c = s->chip](uint64_t flags)
            {
              if ((flags & GPIO_V2_LINE_FLAG_EDGE_FALLING) != 0U)
              {
                c->on_v2_set_config = nullptr;
                c->PushEvents(1U, GPIO_V2_LINE_EVENT_FALLING_EDGE);
              }
            };
            TEST_ASSERT(s->gpio->SetConfig({GPIO::Direction::FALL_INTERRUPT,
                                            GPIO::Pull::NONE}) == ErrorCode::OK);
            s->switched.store(1U, std::memory_order_release);
          }
        },
        &st);

    gpio.RegisterCallback(cb);
    TEST_ASSERT(gpio.SetConfig({GPIO::Direction::RISING_INTERRUPT, GPIO::Pull::NONE}) ==
                    ErrorCode::OK &&
                gpio.EnableInterrupt() == ErrorCode::OK);
    chip.PushEvents(1U, GPIO_V2_LINE_EVENT_RISING_EDGE);
    WaitUntil([&] { return st.switched.load(std::memory_order_acquire) == 1U; });
    TEST_ASSERT(chip.v2_set_config_flags.size() == 2U);
    TEST_ASSERT((chip.v2_set_config_flags[0] & GPIO_V2_LINE_FLAG_INPUT) != 0U &&
                (chip.v2_set_config_flags[0] &
                 (GPIO_V2_LINE_FLAG_EDGE_RISING | GPIO_V2_LINE_FLAG_EDGE_FALLING)) == 0U);
    TEST_ASSERT((chip.v2_set_config_flags[1] & GPIO_V2_LINE_FLAG_EDGE_FALLING) != 0U &&
                (chip.v2_set_config_flags[1] & GPIO_V2_LINE_FLAG_EDGE_RISING) == 0U);
    // 260 旧事件被排空 256 个后剩 4 个 + 启用 FALLING 时注入的 1 个新事件 = 5 个，
    // 加上初始触发回调的 1 个，共 6 次回调。
    WaitUntil([&] { return st.calls.load(std::memory_order_acquire) == 6U; });
  }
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
                  ErrorCode::OK &&
              (chip.last_v1_handle_flags & GPIOHANDLE_REQUEST_OUTPUT) != 0U);
  gpio.Write(true);
  TEST_ASSERT(
      gpio.Read() &&
      gpio.SetConfig({GPIO::Direction::FALL_RISING_INTERRUPT, GPIO::Pull::NONE}) ==
          ErrorCode::OK &&
      gpio.EnableInterrupt() == ErrorCode::OK && chip.v1_event_calls.load() == 1U &&
      chip.last_v1_event_flags == GPIOEVENT_REQUEST_BOTH_EDGES);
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
  TestV2EdgeSwitchDrainAndRestoreFailure();
  TestV1FallbackLifecycle();
}
