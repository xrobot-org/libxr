/**
 * @file test_usb_ep_slots.cpp
 * @brief 端点槽记账的单线程与多线程检查 / Single- and multi-threaded EndpointSlots checks
 */

#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <thread>
#include <vector>

#include "ep_slots.hpp"
#include "libxr.hpp"
#include "test_assert.hpp"

namespace
{
using LibXR::ErrorCode;
using LibXR::USB::EndpointSlots;
using Lend = EndpointSlots::Lend;
using Request = EndpointSlots::Request;

constexpr uint8_t NO_SLOT = EndpointSlots::NO_SLOT;

Lend LendIn(EndpointSlots& slots, uint8_t expected)
{
  Lend lend;
  TEST_ASSERT(slots.LendForSending(lend) == ErrorCode::OK && lend.index == expected);
  return lend;
}

void ExpectTake(EndpointSlots& slots, uint8_t index, size_t length, bool zlp)
{
  const EndpointSlots::Queued queued = slots.TakeNext();
  TEST_ASSERT(queued.index == index && queued.request.length == length &&
              queued.request.zlp == zlp);
}

void CheckDisabledDirectionAndOrder()
{
  EndpointSlots slots(2U);
  Lend lend, claim;
  TEST_ASSERT(slots.LendForSending(lend) == ErrorCode::STATE_ERR &&
              slots.ClaimForReceiving(lend) == ErrorCode::STATE_ERR &&
              lend.index == NO_SLOT && slots.TakeNext().index == NO_SLOT &&
              slots.DropQueued() == 0U && slots.Disable() == 0U);
  slots.Enable(true);
  TEST_ASSERT(slots.ClaimForReceiving(lend) == ErrorCode::STATE_ERR);
  const Lend f0 = LendIn(slots, 0U), f1 = LendIn(slots, 1U);
  TEST_ASSERT(slots.LendForSending(lend) == ErrorCode::BUSY &&
              slots.Queue(f1, {11U, true}, true) == ErrorCode::OK &&
              slots.Queue(f0, {10U, false}, true) == ErrorCode::OK);
  ExpectTake(slots, 1U, 11U, true);
  slots.FinishFree(1U);
  ExpectTake(slots, 0U, 10U, false);
  slots.FinishFree(0U);
  TEST_ASSERT(slots.TakeNext().index == NO_SLOT && slots.Disable() == 0U &&
              slots.LendForSending(lend) == ErrorCode::STATE_ERR);
  slots.Enable(false);
  TEST_ASSERT(slots.LendForSending(lend) == ErrorCode::STATE_ERR &&
              slots.ClaimForReceiving(claim) == ErrorCode::OK && claim.index == 0U &&
              slots.Queue(claim, {64U, false}, true) == ErrorCode::STATE_ERR &&
              slots.TakeNext().index == NO_SLOT &&
              slots.Queue(claim, {64U, false}, false) == ErrorCode::OK);
  ExpectTake(slots, 0U, 64U, false);
  slots.FinishFree(0U);
  TEST_ASSERT(slots.Disable() == 0U &&
              slots.ClaimForReceiving(lend) == ErrorCode::STATE_ERR);
}

void CheckHandlesAndStamps()
{
  EndpointSlots slots(2U);
  slots.Enable(true);
  const Lend none;
  TEST_ASSERT(slots.Queue(none, {1U, false}, true) == ErrorCode::STATE_ERR &&
              slots.Release(none) == ErrorCode::STATE_ERR);
  const Lend queued = LendIn(slots, 0U);
  TEST_ASSERT(slots.Queue(queued, {5U, false}, true) == ErrorCode::OK &&
              slots.Queue(queued, {6U, true}, true) == ErrorCode::STATE_ERR &&
              slots.Release(queued) == ErrorCode::STATE_ERR);
  ExpectTake(slots, 0U, 5U, false);
  TEST_ASSERT(slots.Release(queued) == ErrorCode::STATE_ERR &&
              (slots.FinishFree(0U), slots.Release(queued) == ErrorCode::STATE_ERR));
  const Lend released = LendIn(slots, 0U);
  TEST_ASSERT(released.stamp != queued.stamp &&
              slots.Release(released) == ErrorCode::OK &&
              slots.Release(released) == ErrorCode::STATE_ERR &&
              slots.Queue(released, {7U, false}, true) == ErrorCode::STATE_ERR);
  const Lend a = LendIn(slots, 0U), b = LendIn(slots, 1U);
  TEST_ASSERT(
      (a.stamp == b.stamp || slots.Release({1U, a.stamp}) == ErrorCode::STATE_ERR) &&
      slots.Release(a) == ErrorCode::OK && slots.Release(b) == ErrorCode::OK);
  // 戳推进验证（Release / Queue+Take / DropQueued 三种归还方式）/ Stamp advance check
  const Lend old = LendIn(slots, 0U);
  TEST_ASSERT(slots.Release(old) == ErrorCode::OK);
  for (uint32_t i = 1U; i < 40U; ++i)
  {
    const Lend l = LendIn(slots, 0U), other = LendIn(slots, 1U);
    TEST_ASSERT(l.stamp == old.stamp + i &&
                slots.Queue(old, {1U, false}, true) == ErrorCode::STATE_ERR &&
                slots.Release(old) == ErrorCode::STATE_ERR &&
                slots.Release(other) == ErrorCode::OK);
    if (i % 3U == 0U)
    {
      TEST_ASSERT(slots.Release(l) == ErrorCode::OK);
    }
    else
    {
      TEST_ASSERT(slots.Queue(l, {i, false}, true) == ErrorCode::OK &&
                  (i % 3U != 1U ||
                   (ExpectTake(slots, 0U, i, false), slots.FinishFree(0U), true)) &&
                  (i % 3U == 1U || slots.DropQueued() == 1U));
    }
    TEST_ASSERT(slots.Release(l) == ErrorCode::STATE_ERR);
  }
}

void CheckDropDisableAndStale()
{
  EndpointSlots slots(2U);
  slots.Enable(true);
  Lend f0 = LendIn(slots, 0U), f1 = LendIn(slots, 1U), claim;
  TEST_ASSERT(slots.Queue(f0, {1U, false}, true) == ErrorCode::OK &&
              slots.Queue(f1, {2U, false}, true) == ErrorCode::OK &&
              slots.DropQueued() == 2U && slots.DropQueued() == 0U &&
              slots.TakeNext().index == NO_SLOT);
  f0 = LendIn(slots, 0U);
  f1 = LendIn(slots, 1U);
  TEST_ASSERT(slots.Queue(f0, {5U, false}, true) == ErrorCode::OK &&
              slots.Disable() == 1U && slots.TakeNext().index == NO_SLOT &&
              slots.Queue(f1, {6U, false}, true) == ErrorCode::ABORTED &&
              slots.Queue(f1, {6U, false}, true) == ErrorCode::STATE_ERR &&
              slots.Release(f1) == ErrorCode::STATE_ERR);
  slots.Enable(true);
  f0 = LendIn(slots, 0U);
  f1 = LendIn(slots, 1U);
  TEST_ASSERT(slots.Disable() == 0U && slots.Release(f0) == ErrorCode::ABORTED &&
              slots.Release(f0) == ErrorCode::STATE_ERR &&
              slots.Release(f1) == ErrorCode::ABORTED &&
              EndpointSlots(1U).Release({0U, 0U}) == ErrorCode::STATE_ERR);
  // 作废槽跨 Enable 只挡住自己，且作废先于方向检查 / Stale across Enable & precedes dir
  slots.Enable(true);
  const Lend stale = LendIn(slots, 0U);
  TEST_ASSERT(slots.Disable() == 0U && (slots.Enable(false), true));
  TEST_ASSERT(slots.ClaimForReceiving(claim) == ErrorCode::OK && claim.index == 1U &&
              slots.ClaimForReceiving(f0) == ErrorCode::BUSY &&
              slots.Queue(stale, {4U, false}, true) == ErrorCode::ABORTED &&
              slots.Queue(stale, {4U, false}, true) == ErrorCode::STATE_ERR &&
              slots.ClaimForReceiving(f0) == ErrorCode::OK && f0.index == 0U &&
              slots.Release(f0) == ErrorCode::OK &&
              slots.Release(claim) == ErrorCode::OK);
}

void CheckManySlots(uint8_t count)
{
  EndpointSlots slots(count);
  slots.Enable(true);
  Lend lends[EndpointSlots::MAX_SLOTS], lend;
  uint8_t order[EndpointSlots::MAX_SLOTS];
  for (uint8_t i = 0U; i < count; ++i)
  {
    lends[i] = LendIn(slots, i);
    order[i] = (count % 5U == 0U) ? static_cast<uint8_t>(count - 1U - i)
                                  : static_cast<uint8_t>((i * 5U + 3U) % count);
  }
  TEST_ASSERT(slots.LendForSending(lend) == ErrorCode::BUSY &&
              slots.Queue({count, 0U}, {1U, false}, true) == ErrorCode::STATE_ERR);
  for (uint8_t i = 0U; i < count; ++i)
  {
    TEST_ASSERT(slots.Queue(lends[order[i]], {100U + i, (i & 1U) != 0U}, true) ==
                ErrorCode::OK);
  }
  for (uint8_t i = 0U; i < count; ++i)
  {
    ExpectTake(slots, order[i], 100U + i, (i & 1U) != 0U);
    slots.FinishFree(order[i]);
    lends[order[i]] = LendIn(slots, order[i]);
    TEST_ASSERT(i + 1U == count ||
                slots.Queue(lends[order[i]], {1000U + i, false}, true) == ErrorCode::OK);
  }
  TEST_ASSERT(slots.DropQueued() == count - 1U &&
              slots.Queue(lends[order[count - 1U]], {7U, true}, true) == ErrorCode::OK);
  ExpectTake(slots, order[count - 1U], 7U, true);
  uint8_t held = NO_SLOT, waiting = 0U;
  for (uint8_t i = 0U; i < count; ++i)
  {
    if (i == order[count - 1U])
    {
      continue;
    }
    lends[i] = LendIn(slots, i);
    if (held == NO_SLOT)
    {
      held = i;
    }
    else if (slots.Queue(lends[i], {i, false}, true) == ErrorCode::OK)
    {
      ++waiting;
    }
  }
  TEST_ASSERT(slots.Disable() == waiting);
  slots.Enable(true);
  for (uint8_t i = 0U; i < waiting; ++i)
  {
    TEST_ASSERT(slots.LendForSending(lend) == ErrorCode::OK && lend.index != held &&
                lend.index != order[count - 1U]);
  }
  TEST_ASSERT(slots.LendForSending(lend) == ErrorCode::BUSY &&
              slots.Queue(lends[held], {1U, false}, true) == ErrorCode::ABORTED &&
              slots.LendForSending(lend) == ErrorCode::OK && lend.index == held);
  slots.FinishFree(order[count - 1U]);
  TEST_ASSERT(slots.LendForSending(lend) == ErrorCode::OK &&
              lend.index == order[count - 1U]);
}

#ifdef LIBXR_DEBUG_BUILD
constexpr int SLOTS_FATAL_EXIT = 43;

template <typename Func>
bool EndsFatally(Func&& func)
{
  std::fflush(nullptr);
  const pid_t child = fork();
  TEST_ASSERT(child >= 0);
  if (child == 0)
  {
    auto cb = LibXR::Assert::FatalCallback::Create(
        [](bool, int code, const char*, uint32_t) { _exit(code); }, SLOTS_FATAL_EXIT);
    LibXR::Assert::RegisterFatalErrorCallback(cb);
    func();
    _exit(0);
  }
  int status = 0;
  TEST_ASSERT(waitpid(child, &status, 0) == child && WIFEXITED(status));
  return WEXITSTATUS(status) == SLOTS_FATAL_EXIT;
}

void CheckEnableWithSlotInFlight(uint8_t count)
{
  EndpointSlots slots(count);
  slots.Enable(true);
  Lend lend = LendIn(slots, 0U);
  TEST_ASSERT(slots.Queue(lend, {1U, false}, true) == ErrorCode::OK);
  ExpectTake(slots, 0U, 1U, false);
  TEST_ASSERT(slots.Disable() == 0U && (slots.Enable(false), true));
  Lend claim;
  TEST_ASSERT((count != 2U ||
               (slots.ClaimForReceiving(claim) == ErrorCode::OK && claim.index == 1U)) &&
              slots.ClaimForReceiving(claim) == ErrorCode::BUSY);
  slots.FinishFree(0U);
  TEST_ASSERT(slots.ClaimForReceiving(claim) == ErrorCode::OK && claim.index == 0U &&
              EndsFatally([&slots]() { slots.FinishFree(0U); }));
}
#endif

void CheckFinishLentAndSingle()
{
  EndpointSlots s1(1U);
  s1.Enable(true);
  TEST_ASSERT(s1.Queue({1U, 0U}, {1U, false}, true) == ErrorCode::STATE_ERR &&
              s1.Queue(LendIn(s1, 0U), {2U, false}, true) == ErrorCode::OK);
  ExpectTake(s1, 0U, 2U, false);
  s1.FinishFree(0U);
  TEST_ASSERT(s1.Queue(LendIn(s1, 0U), {3U, true}, true) == ErrorCode::OK &&
              s1.Disable() == 1U);
  EndpointSlots slots(2U);
  slots.Enable(false);
  Lend claim;
  TEST_ASSERT(slots.ClaimForReceiving(claim) == ErrorCode::OK &&
              slots.Queue(claim, {512U, false}, false) == ErrorCode::OK);
  ExpectTake(slots, 0U, 512U, false);
  const Lend rec{0U, slots.FinishLent(0U)};
  TEST_ASSERT(
      rec.stamp == claim.stamp + 1U && slots.Release(claim) == ErrorCode::STATE_ERR &&
      slots.Release(rec) == ErrorCode::OK && slots.Release(rec) == ErrorCode::STATE_ERR &&
      slots.ClaimForReceiving(claim) == ErrorCode::OK &&
      slots.Queue(claim, {128U, true}, false) == ErrorCode::OK);
  ExpectTake(slots, 0U, 128U, true);
  const Lend last{0U, slots.FinishLent(0U)};
  TEST_ASSERT(slots.Disable() == 0U &&
              slots.Queue(last, {64U, false}, false) == ErrorCode::ABORTED);
#ifdef LIBXR_DEBUG_BUILD
  CheckEnableWithSlotInFlight(1U);
  CheckEnableWithSlotInFlight(2U);
  TEST_ASSERT(
      EndsFatally([]() { const EndpointSlots none(0U); }) &&
      EndsFatally([]() { const EndpointSlots m(EndpointSlots::MAX_SLOTS + 1U); }) &&
      !EndsFatally([]() { const EndpointSlots most(EndpointSlots::MAX_SLOTS); }));
#endif
}

inline uint32_t NextRandom(uint32_t& state)
{
  state ^= state << 13U;
  state ^= state >> 17U;
  return state ^= state << 5U;
}

inline Request MakeRequest(unsigned holder, unsigned serial)
{
  const size_t id = (static_cast<size_t>(holder + 1U) << 20U) | serial;
  return {id, ((id * 2654435761U) >> 7U & 1U) != 0U};
}

void CheckStress(uint8_t slot_count, size_t limit)
{
  constexpr unsigned HOLDERS = 3U, ROUNDS = 15000U;
  EndpointSlots slots(slot_count);
  slots.Enable(true);
  std::array<std::atomic<uint32_t>, EndpointSlots::MAX_SLOTS> marker{};
  std::atomic<unsigned> done{0U}, aborted{0U}, released{0U}, lent{0U};
  std::array<std::vector<size_t>, HOLDERS> per_holder;
  std::vector<size_t> taken;
  std::array<unsigned, HOLDERS> next_serial{};
  unsigned dropped = 0U;
  std::vector<std::thread> holders;
  for (unsigned h = 0U; h < HOLDERS; ++h)
  {
    holders.emplace_back(
        [&, h]()
        {
          uint32_t rng = 0x9E3779B9U * (h + 1U);
          unsigned a = 0U, rel = 0U, l = 0U;
          for (unsigned s = 0U; s < ROUNDS; ++s)
          {
            const bool send = (NextRandom(rng) & 1U) != 0U;
            Lend lend;
            const ErrorCode res =
                send ? slots.LendForSending(lend) : slots.ClaimForReceiving(lend);
            if (res != ErrorCode::OK)
            {
              TEST_ASSERT(res == ErrorCode::BUSY || res == ErrorCode::STATE_ERR);
              std::this_thread::yield();
              continue;
            }
            ++l;
            TEST_ASSERT(marker[lend.index].exchange(h + 1U) == 0U &&
                        marker[lend.index].exchange(0U) == h + 1U);
            if ((NextRandom(rng) & 3U) == 0U)
            {
              const ErrorCode r = slots.Release(lend);
              TEST_ASSERT(r == ErrorCode::OK || r == ErrorCode::ABORTED);
              ++rel;
              continue;
            }
            const Request req = MakeRequest(h, s);
            if (slots.Queue(lend, req, send) != ErrorCode::OK)
            {
              ++a;
              continue;
            }
            per_holder[h].push_back(req.length);
          }
          aborted += a, released += rel, lent += l;
          done.fetch_add(1U, std::memory_order_release);
        });
  }

  std::thread owner(
      [&]()
      {
        uint32_t rng = 0x2545F491U;
        bool enabled = true;
        std::vector<uint8_t> inflight;
        for (unsigned r = 1U; done.load(std::memory_order_acquire) < HOLDERS; ++r)
        {
          const uint32_t pick = NextRandom(rng);
          if (!inflight.empty() && (pick & 1U) != 0U)
          {
            const uint8_t idx = inflight.front();
            inflight.erase(inflight.begin());
            TEST_ASSERT(marker[idx].load() == 0U);
            if (!enabled || (pick & 6U) != 0U)
            {
              slots.FinishFree(idx);
              continue;
            }
            const Lend l{idx, slots.FinishLent(idx)};
            TEST_ASSERT(marker[idx].exchange(0xFFFFU) == 0U &&
                        marker[idx].exchange(0U) == 0xFFFFU &&
                        slots.Release(l) == ErrorCode::OK);
          }
          else if (!enabled && inflight.empty())
          {
            slots.Enable((pick & 8U) != 0U);
            enabled = true;
          }
          else if (enabled && (r % 257U == 0U || (pick & 126U) == 2U))
          {
            dropped += (r % 257U == 0U) ? (enabled = false, slots.Disable())
                                        : slots.DropQueued();
          }
          else if (enabled && inflight.size() < limit)
          {
            const auto q = slots.TakeNext();
            if (q.index != NO_SLOT)
            {
              const unsigned h = static_cast<unsigned>(q.request.length >> 20U) - 1U,
                             s = static_cast<unsigned>(q.request.length & 0xFFFFFU);
              TEST_ASSERT(marker[q.index].load() == 0U && h < HOLDERS &&
                          q.request.zlp == MakeRequest(h, s).zlp && s >= next_serial[h]);
              next_serial[h] = s + 1U;
              taken.push_back(q.request.length);
              inflight.push_back(q.index);
            }
          }
        }
        for (uint8_t idx : inflight)
        {
          slots.FinishFree(idx);
        }
        if (!enabled)
        {
          slots.Enable(true);
        }
        for (auto q = slots.TakeNext(); q.index != NO_SLOT; q = slots.TakeNext())
        {
          taken.push_back(q.request.length), slots.FinishFree(q.index);
        }
      });

  for (auto& h : holders)
  {
    h.join();
  }
  owner.join();
  std::vector<size_t> queued = std::move(per_holder[0]);
  for (unsigned h = 1U; h < HOLDERS; ++h)
  {
    queued.insert(queued.end(), per_holder[h].begin(), per_holder[h].end());
  }
  std::sort(queued.begin(), queued.end()), std::sort(taken.begin(), taken.end());
  TEST_ASSERT(std::adjacent_find(queued.begin(), queued.end()) == queued.end() &&
              std::adjacent_find(taken.begin(), taken.end()) == taken.end() &&
              std::includes(queued.begin(), queued.end(), taken.begin(), taken.end()) &&
              queued.size() == taken.size() + dropped &&
              lent.load() == queued.size() + aborted.load() + released.load() &&
              slots.Disable() == 0U);
}

void CheckDisableEnableBetweenLendAndQueue(bool same_dir)
{
  EndpointSlots slots(2U);
  slots.Enable(true);
  std::atomic<int> step{0};
  ErrorCode result = ErrorCode::OK;
  auto wait = [&step](int t)
  {
    while (step.load(std::memory_order_acquire) != t)
    {
      std::this_thread::yield();
    }
  };
  std::thread holder(
      [&]()
      {
        Lend lend = LendIn(slots, 0U);
        step.store(1, std::memory_order_release);
        wait(2);
        result = slots.Queue(lend, {32U, false}, true);
        step.store(3, std::memory_order_release);
      });
  wait(1);
  TEST_ASSERT(slots.Disable() == 0U);
  slots.Enable(same_dir);
  step.store(2, std::memory_order_release);
  wait(3);
  holder.join();
  Lend a, b, c;
  auto acq = [&](Lend& l)
  { return same_dir ? slots.LendForSending(l) : slots.ClaimForReceiving(l); };
  TEST_ASSERT(result == ErrorCode::ABORTED && slots.TakeNext().index == NO_SLOT &&
              acq(a) == ErrorCode::OK && acq(b) == ErrorCode::OK &&
              acq(c) == ErrorCode::BUSY && a.index == 0U && b.index == 1U);
}

}  // namespace

void test_usb_ep_slots()
{
  CheckDisabledDirectionAndOrder();
  CheckHandlesAndStamps();
  CheckDropDisableAndStale();
  CheckManySlots(2U);
  CheckManySlots(5U);
  CheckManySlots(EndpointSlots::MAX_SLOTS);
  CheckFinishLentAndSingle();
  CheckDisableEnableBetweenLendAndQueue(true);
  CheckDisableEnableBetweenLendAndQueue(false);
  CheckStress(1U, 1U);
  CheckStress(2U, 1U);
  CheckStress(EndpointSlots::MAX_SLOTS, EndpointSlots::MAX_SLOTS);
}
