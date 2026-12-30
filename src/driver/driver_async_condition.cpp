#include "driver_async_condition.hpp"

#include "libxr_assert.hpp"

using namespace LibXR;

#if defined(__GNUC__) || defined(__clang__)
extern "C" bool libxr_wrapped_tick_source_present() __attribute__((weak));
#endif

namespace
{
/// 已有显式节拍源登记；启动时写一次 / An explicit tick source has registered; written
/// once
std::atomic<uint32_t> tick_source_registered{0U};
/// OnTick 的调用次数；只有节拍源写（不可重入），所以用读加写而不是读改写
/// Number of OnTick calls; only the tick source writes it (not reentrant), hence a load
/// and a store instead of a read-modify-write
std::atomic<uint32_t> tick_count{0U};

bool HasWrappedTickSource()
{
#if defined(__GNUC__) || defined(__clang__)
  bool (*volatile wrapped)() = &libxr_wrapped_tick_source_present;
  return wrapped != nullptr && wrapped();
#else
  return false;
#endif
}
}  // namespace

void DriverAsyncCondition::RegisterTickSource()
{
  // 两个节拍源会让每个等待计两次、提前结束。
  // Two tick sources would count every wait twice and end it early.
  REQUIRE(!HasTickSource());
  tick_source_registered.store(1U, std::memory_order_release);
}

bool DriverAsyncCondition::HasTickSource()
{
  return HasWrappedTickSource() ||
         tick_source_registered.load(std::memory_order_acquire) != 0U;
}

uint32_t DriverAsyncCondition::TickCount()
{
  return tick_count.load(std::memory_order_relaxed);
}

DriverAsyncCondition::DriverAsyncCondition(CheckFun check, DoneFun done, void* arg)
    : check_(check), done_(done), arg_(arg)
{
  ASSERT(check != nullptr && done != nullptr);
  // 只在这里挂入，之后不移动：节拍遍历链表时不加锁。
  // Linked here once and never moved: the tick walks the list without a lock.
  DriverAsyncCondition* head = head_.load(std::memory_order_relaxed);
  do
  {
    next_ = head;
  } while (!head_.compare_exchange_weak(head, this, std::memory_order_release,
                                        std::memory_order_relaxed));
}

DriverAsyncCondition::~DriverAsyncCondition()
{
  // 只供主机测试，此时没有节拍在运行。
  // Host tests only, while no tick runs.
  DriverAsyncCondition* node = head_.load(std::memory_order_acquire);
  if (node == this)
  {
    head_.store(next_, std::memory_order_release);
    return;
  }
  for (; node != nullptr; node = node->next_)
  {
    if (node->next_ == this)
    {
      node->next_ = next_;
      return;
    }
  }
}

ErrorCode DriverAsyncCondition::Start(uint32_t min_ms, uint32_t max_ms)
{
  if (max_ms < min_ms || max_ms > MAX_WAIT_MS)
  {
    return ErrorCode::ARG_ERR;
  }
  uint32_t expected = MakeState(Phase::IDLE, 0U);
  if (!state_.compare_exchange_strong(expected, MakeState(Phase::SETUP, 0U),
                                      std::memory_order_acquire,
                                      std::memory_order_relaxed))
  {
    return ErrorCode::BUSY;
  }
  // 节拍看到 SETUP 时跳过本对象；上下限由下面的 release 写入一并发布。
  // The tick skips this object while it sees SETUP; the release store below publishes
  // the limits.
  min_ms_ = min_ms;
  max_ms_ = max_ms;
  state_.store(MakeState(Phase::WAITING, 0U), std::memory_order_release);
  return ErrorCode::OK;
}

void DriverAsyncCondition::OnTick(uint32_t elapsed_ms)
{
  tick_count.store(tick_count.load(std::memory_order_relaxed) + 1U,
                   std::memory_order_relaxed);
  for (DriverAsyncCondition* node = head_.load(std::memory_order_acquire);
       node != nullptr; node = node->next_)
  {
    node->Tick(elapsed_ms);
  }
}

void DriverAsyncCondition::Tick(uint32_t elapsed_ms)
{
  uint32_t state = state_.load(std::memory_order_acquire);
  if (GetPhase(state) != Phase::WAITING)
  {
    return;
  }
  const uint32_t prev = GetCount(state);
  // 第一个节拍可能紧跟在 Start() 之后，却记满一个间隔，所以上下限各多等一个间隔。
  // The first tick may come right after Start() and still counts a whole interval, so
  // both limits wait one interval more.
  bool finished = false;
  ErrorCode result = ErrorCode::OK;
  if (prev >= min_ms_)
  {
    if (check_(arg_))
    {
      finished = true;
    }
    else if (prev >= max_ms_)
    {
      finished = true;
      result = ErrorCode::TIMEOUT;
    }
  }
  if (!finished)
  {
    const uint32_t counted =
        (elapsed_ms >= MAX_COUNT - prev) ? MAX_COUNT : (prev + elapsed_ms);
    // 进行中的等待只由节拍修改。
    // Only the tick changes a running wait.
    (void)state_.compare_exchange_strong(state, MakeState(Phase::WAITING, counted),
                                         std::memory_order_acq_rel,
                                         std::memory_order_relaxed);
    return;
  }
  // 先回到 IDLE 再调用 done：done 可以对本对象再次调用 Start()。
  // Back to IDLE before done: done may call Start() on this object again.
  if (state_.compare_exchange_strong(state, MakeState(Phase::IDLE, 0U),
                                     std::memory_order_acq_rel,
                                     std::memory_order_relaxed))
  {
    done_(arg_, result);
  }
}
