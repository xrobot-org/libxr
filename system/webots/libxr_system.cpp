#include "libxr_system.hpp"

#include <poll.h>
#include <sys/ioctl.h>
#include <sys/select.h>
#include <sys/time.h>
#include <sys/types.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <list>

#include "libxr_def.hpp"
#include "libxr_rw.hpp"
#include "libxr_type.hpp"
#include "logger.hpp"
#include "thread.hpp"
#include "timer.hpp"
#include "webots/Robot.hpp"
#include "webots_timebase.hpp"

std::atomic<uint64_t> _libxr_webots_time_count{0};
std::atomic<uint32_t> _libxr_webots_poll_period_ms{1};
webots::Robot* _libxr_webots_robot_handle = nullptr;  // NOLINT
static uint32_t basic_time_step_ms = 1;
static uint64_t step_interval_ns = 1000000ULL;
LibXR::condition_var_handle* _libxr_webots_time_notify = nullptr;

// STDIO 线程不会退出，信号量须在进程退出期间保持有效。
// The STDIO threads never exit, so the semaphores stay valid during process exit.
static LibXR::Semaphore& stdo_sem = *new LibXR::Semaphore();
static LibXR::Semaphore& stdi_space_sem = *new LibXR::Semaphore();
static constexpr size_t HOST_STDIO_QUEUE_BYTES = 4096;

struct LibXR::WebotsRealtimeThreadRegistration
{
  bool started{false};
  bool parked{false};
  bool parked_on_step_wait{false};
  uint64_t parked_epoch{0};
};

namespace
{
// TLS 保存注册项地址，插入或删除其他项时须保持地址稳定。
// TLS holds entry addresses; inserting or removing other entries must preserve them.
std::list<LibXR::WebotsRealtimeThreadRegistration> webots_realtime_threads;
pthread_mutex_t webots_realtime_threads_mutex = PTHREAD_MUTEX_INITIALIZER;
pthread_cond_t webots_realtime_threads_cond = PTHREAD_COND_INITIALIZER;
uint64_t webots_step_epoch = 0;
thread_local LibXR::WebotsRealtimeThreadRegistration* current_realtime_thread = nullptr;

void RemoveWebotsRealtimeThreadUnlocked(
    LibXR::WebotsRealtimeThreadRegistration* registration)
{
  for (auto it = webots_realtime_threads.begin(); it != webots_realtime_threads.end();
       ++it)
  {
    if (&(*it) == registration)
    {
      webots_realtime_threads.erase(it);
      return;
    }
  }
}

bool AllWebotsRealtimeThreadsParkedUnlocked(
    const LibXR::WebotsRealtimeThreadRegistration* excluded)
{
  for (const auto& registration : webots_realtime_threads)
  {
    if (!registration.started)
    {
      continue;
    }

    if (&registration == excluded)
    {
      continue;
    }

    if (!registration.parked)
    {
      return false;
    }

    // Thread::Sleep 被仿真步唤醒后，须等本步处理完并重新挂起。
    // 其他等待不由仿真步唤醒，只需确认线程已挂起。
    // Step-woken sleepers must finish this step and park again. Other waits need
    // only be parked, since a simulation step does not wake them.
    if (registration.parked_on_step_wait &&
        registration.parked_epoch != webots_step_epoch)
    {
      return false;
    }
  }
  return true;
}
}  // namespace

namespace
{
class StdioReadPort final : public LibXR::ReadPort
{
 public:
  StdioReadPort(size_t size, LibXR::Semaphore& space_sem)
      : ReadPort(size), space_sem_(space_sem)
  {
  }

 protected:
  void OnReadQueueSpaceAvailable(bool in_isr) override
  {
    space_sem_.PostFromCallback(in_isr);
  }

 private:
  LibXR::Semaphore& space_sem_;
};
}  // namespace

void StdiThread(LibXR::ReadPort* read_port)
{
  static uint8_t read_buff[HOST_STDIO_QUEUE_BYTES];

  if (!isatty(STDIN_FILENO))
  {
    XR_LOG_WARN("STDIO.read_: stdin is not a TTY, parking thread forever");
    while (true)
    {
      LibXR::Thread::Sleep(UINT32_MAX);
    }
  }

  while (true)
  {
    fd_set rfds;
    FD_ZERO(&rfds);
    FD_SET(STDIN_FILENO, &rfds);

    int ret = select(STDIN_FILENO + 1, &rfds, NULL, NULL, NULL);

    if (ret > 0 && FD_ISSET(STDIN_FILENO, &rfds))
    {
      int ready = 0;
      if (ioctl(STDIN_FILENO, FIONREAD, &ready) != -1 && ready > 0)
      {
        auto queue = read_port->GetReadQueue(false);
        const size_t read_size = std::min(static_cast<size_t>(ready), queue.EmptySize());
        if (read_size == 0U)
        {
          queue.Publish();
          LibXR::ErrorCode wait_result = LibXR::ErrorCode::TIMEOUT;
          do
          {
            wait_result = stdi_space_sem.Wait(UINT32_MAX);
          } while (wait_result == LibXR::ErrorCode::TIMEOUT);
          REQUIRE(wait_result == LibXR::ErrorCode::OK);
          continue;
        }

        auto size = fread(read_buff, sizeof(char), read_size, stdin);
        if (size < 1)
        {
          queue.Publish();
          continue;
        }
        [[maybe_unused]] const auto push_batch_result = queue.PushBatch(read_buff, size);
        DEV_ASSERT(push_batch_result == LibXR::ErrorCode::OK);
        queue.Publish();
      }
    }
  }
}

void StdoThread(LibXR::WritePort* write_port)
{
  while (true)
  {
    if (stdo_sem.Wait() == LibXR::ErrorCode::OK)
    {
      for (;;)
      {
        bool failed = false;
        {
          auto queue = write_port->GetWriteQueue(false);
          if (queue.Empty())
          {
            break;
          }

          const size_t accepted = queue.PopWithWriter(
              queue.AvailableSize(),
              [&failed](const uint8_t* first, size_t first_size, const uint8_t* second,
                        size_t second_size) -> size_t
              {
                const size_t first_written =
                    fwrite(first, sizeof(char), first_size, stdout);
                if (first_written != first_size)
                {
                  failed = true;
                  return first_written;
                }

                const size_t second_written =
                    second_size == 0U ? 0U
                                      : fwrite(second, sizeof(char), second_size, stdout);
                if (second_written != second_size)
                {
                  failed = true;
                }
                return first_written + second_written;
              });
          UNUSED(accepted);
          UNUSED(fflush(stdout));
        }

        if (failed)
        {
          auto failed_queue = write_port->GetWriteQueue(false);
          if (!failed_queue.Empty())
          {
            failed_queue.FailFront(LibXR::ErrorCode::FAILED);
          }
        }
      }
    }
  }
}

namespace
{
uint64_t MonotonicNowNanoseconds()
{
  timespec ts = {};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL +
         static_cast<uint64_t>(ts.tv_nsec);
}

timespec NanosecondsToTimespec(uint64_t nanoseconds)
{
  timespec ts = {};
  ts.tv_sec = static_cast<time_t>(nanoseconds / 1000000000ULL);
  ts.tv_nsec = static_cast<long>(nanoseconds % 1000000000ULL);
  return ts;
}

void SleepUntilNanoseconds(uint64_t deadline_ns)
{
  const timespec ts = NanosecondsToTimespec(deadline_ns);
  while (true)
  {
    const int ans = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr);
    if (ans == 0)
    {
      return;
    }
    if (ans != EINTR)
    {
      return;
    }
  }
}
}  // namespace

void LibXR::PlatformInit(webots::Robot* robot, uint32_t timer_pri,
                         uint32_t timer_stack_depth, double sim_flow_rate)
{
  // 线程和 STDIO 初始化可能记录日志，须先准备全局时间基准。
  // Thread and STDIO setup may log; initialize the global timebase first.
  static LibXR::WebotsTimebase timebase;

  // Thread::Sleep 等待此条件变量，STDIO 读线程启动后可能立即调用它。
  // Thread::Sleep waits on this condition variable; the STDIO read thread may call it as
  // soon as it starts.
  _libxr_webots_time_notify = new condition_var_handle;
  pthread_mutex_init(&_libxr_webots_time_notify->mutex, nullptr);
  pthread_cond_init(&_libxr_webots_time_notify->cond, nullptr);

  LibXR::Timer::priority_ = static_cast<LibXR::Thread::Priority>(timer_pri);
  LibXR::Timer::stack_depth_ = timer_stack_depth;
  auto write_fun = [](WritePort& port, bool)
  {
    UNUSED(port);
    stdo_sem.Post();
  };

  (void)LibXR::STDIO::EnsureWriteMutex();

  auto* stdio_write = new LibXR::WritePort(32, HOST_STDIO_QUEUE_BYTES);
  *stdio_write = write_fun;
  LibXR::STDIO::write_.store(stdio_write, std::memory_order_release);

  auto* stdio_read = new StdioReadPort(HOST_STDIO_QUEUE_BYTES, stdi_space_sem);
  LibXR::STDIO::read_.store(stdio_read, std::memory_order_release);

  struct termios tty = {};
  if (isatty(STDIN_FILENO) && tcgetattr(STDIN_FILENO, &tty) == 0)
  {
    // 关闭规范输入模式和回显 / Disable canonical input and echo.
    tty.c_lflag &= ~(ICANON | ECHO);
    tcsetattr(STDIN_FILENO, TCSANOW, &tty);  // 立即生效 / Apply immediately.
  }

  if (robot == nullptr)
  {
    _libxr_webots_robot_handle = new webots::Robot();
  }
  else
  {
    _libxr_webots_robot_handle = robot;
  }

  if (_libxr_webots_robot_handle == nullptr)
  {
    std::fprintf(stderr, "webots robot handle is null.\n");
    std::exit(EXIT_FAILURE);
  }

  const double basic_time_step = _libxr_webots_robot_handle->getBasicTimeStep();
  if (basic_time_step <= 0.0)
  {
    std::fprintf(stderr, "webots basicTimeStep is invalid: %.3f.\n", basic_time_step);
    std::exit(EXIT_FAILURE);
  }

  if (sim_flow_rate <= 0.0)
  {
    std::fprintf(stderr, "webots sim_flow_rate %.6f is invalid, fallback to 1.0.\n",
                 sim_flow_rate);
    sim_flow_rate = 1.0;
  }

  _libxr_webots_time_count.store(0, std::memory_order_release);
  basic_time_step_ms =
      static_cast<uint32_t>(LibXR::max(1LL, std::llround(basic_time_step)));
  _libxr_webots_poll_period_ms.store(
      static_cast<uint32_t>(
          LibXR::max(1LL, std::llround(basic_time_step / sim_flow_rate))),
      std::memory_order_release);
  step_interval_ns = static_cast<uint64_t>(
      LibXR::max(1LL, std::llround(basic_time_step * 1000000.0 / sim_flow_rate)));

  LibXR::Thread stdi_thread, stdo_thread;
  stdi_thread.Create<LibXR::ReadPort*>(stdio_read, StdiThread, "STDIO.read_", 1024,
                                       LibXR::Thread::Priority::MEDIUM);

  stdo_thread.Create<LibXR::WritePort*>(stdio_write, StdoThread, "STDIO.write_", 1024,
                                        LibXR::Thread::Priority::MEDIUM);

  auto webots_timebase_thread_fun = [](void*)
  {
    uint64_t next_deadline_ns = MonotonicNowNanoseconds() + step_interval_ns;

    while (true)
    {
      SleepUntilNanoseconds(next_deadline_ns);
      next_deadline_ns += step_interval_ns;

      if (_libxr_webots_robot_handle->step(static_cast<int>(basic_time_step_ms)) < 0)
      {
        std::exit(EXIT_SUCCESS);
      }

      _libxr_webots_time_count.fetch_add(basic_time_step_ms, std::memory_order_release);
      LibXR::WebotsAdvanceStepEpoch();
      pthread_mutex_lock(&_libxr_webots_time_notify->mutex);
      pthread_cond_broadcast(&_libxr_webots_time_notify->cond);
      pthread_mutex_unlock(&_libxr_webots_time_notify->mutex);
      LibXR::WebotsWaitUntilRealtimeThreadsParked();
    }
  };

  LibXR::Thread webots_timebase_thread;
  webots_timebase_thread.Create<void*>(reinterpret_cast<void*>(0),
                                       webots_timebase_thread_fun, "webots_timebase",
                                       1024, Thread::Priority::REALTIME);
}

LibXR::WebotsRealtimeThreadRegistration* LibXR::WebotsRegisterRealtimeThread()
{
  pthread_mutex_lock(&webots_realtime_threads_mutex);
  webots_realtime_threads.emplace_back();
  auto* registration = &webots_realtime_threads.back();
  pthread_mutex_unlock(&webots_realtime_threads_mutex);
  pthread_cond_broadcast(&webots_realtime_threads_cond);
  return registration;
}

void LibXR::WebotsBindCurrentRealtimeThread(
    WebotsRealtimeThreadRegistration* registration)
{
  if (registration == nullptr)
  {
    return;
  }

  pthread_mutex_lock(&webots_realtime_threads_mutex);
  registration->started = true;
  registration->parked = false;
  current_realtime_thread = registration;
  pthread_mutex_unlock(&webots_realtime_threads_mutex);
  pthread_cond_broadcast(&webots_realtime_threads_cond);
}

void LibXR::WebotsReleaseRealtimeThread(WebotsRealtimeThreadRegistration* registration)
{
  if (registration == nullptr)
  {
    return;
  }

  pthread_mutex_lock(&webots_realtime_threads_mutex);
  if (current_realtime_thread == registration)
  {
    current_realtime_thread = nullptr;
  }
  RemoveWebotsRealtimeThreadUnlocked(registration);
  pthread_mutex_unlock(&webots_realtime_threads_mutex);
  pthread_cond_broadcast(&webots_realtime_threads_cond);
}

void LibXR::WebotsMarkCurrentRealtimeThreadRunning()
{
  if (current_realtime_thread == nullptr)
  {
    return;
  }

  pthread_mutex_lock(&webots_realtime_threads_mutex);
  current_realtime_thread->parked = false;
  current_realtime_thread->parked_on_step_wait = false;
  pthread_mutex_unlock(&webots_realtime_threads_mutex);
}

void LibXR::WebotsMarkCurrentRealtimeThreadParked(bool waiting_for_step)
{
  if (current_realtime_thread == nullptr)
  {
    return;
  }

  pthread_mutex_lock(&webots_realtime_threads_mutex);
  current_realtime_thread->parked = true;
  current_realtime_thread->parked_on_step_wait = waiting_for_step;
  current_realtime_thread->parked_epoch = webots_step_epoch;
  pthread_mutex_unlock(&webots_realtime_threads_mutex);
  pthread_cond_broadcast(&webots_realtime_threads_cond);
}

void LibXR::WebotsAdvanceStepEpoch()
{
  pthread_mutex_lock(&webots_realtime_threads_mutex);
  ++webots_step_epoch;
  pthread_mutex_unlock(&webots_realtime_threads_mutex);
}

void LibXR::WebotsWaitUntilRealtimeThreadsParked()
{
  pthread_mutex_lock(&webots_realtime_threads_mutex);
  while (!AllWebotsRealtimeThreadsParkedUnlocked(current_realtime_thread))
  {
    pthread_cond_wait(&webots_realtime_threads_cond, &webots_realtime_threads_mutex);
  }
  pthread_mutex_unlock(&webots_realtime_threads_mutex);
}
