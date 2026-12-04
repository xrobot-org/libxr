/**
 * @file test_shared_resource.cpp
 * @brief 索引化共享资源登记表与固定槽位共享中断分发表单元测试 /
 *        Unit tests for IndexedResourceRegistry and SharedIrqTable.
 *
 * 验证 constinit 零堆初始化、独占/共享资源并发安全登记与 REQUIRE 冲突拦截、固定槽位
 * 共享中断分发（`RegisterAt` 升序广播 `Dispatch` 与 $O(1)$ 直取 `DispatchAt`）、幂等重复
 * 登记及空指针/冲突覆盖/越界拦截边界。
 * Verifies constinit zero-heap instantiation, fatal REQUIRE trapping on ownership
 * conflicts and out-of-range indices, idempotent fixed-slot IRQ registration, ascending
 * broadcast dispatch and $O(1)$ `DispatchAt`, and fatal handling of null handlers and
 * conflicting replacements.
 */

#include <sys/wait.h>
#include <unistd.h>

#include <cstdint>
#include <cstdio>

#include "fatal_hook.hpp"
#include "shared_resource.hpp"
#include "test_assert.hpp"

namespace
{

constexpr int FATAL_EXIT = 77;

constinit LibXR::IndexedResourceRegistry<4U> g_global_indexed_registry{};
constinit LibXR::SharedIrqTable<4U> g_global_shared_irq{};

struct TraceState
{
  int ids[8]{};
  uint32_t count{0U};
  int alt_count{0};
};

TraceState g_trace{};

void Slot0Handler() { g_trace.ids[g_trace.count++] = 0; }
void Slot1Handler() { g_trace.ids[g_trace.count++] = 1; }
void Slot2Handler() { g_trace.ids[g_trace.count++] = 2; }
void AltHandler() { g_trace.alt_count += 1; }

void ResetTrace() { g_trace = TraceState{}; }

template <typename Func>
bool EndsFatally(Func&& func)
{
  std::fflush(nullptr);
  const pid_t CHILD = fork();
  TEST_ASSERT(CHILD >= 0);
  if (CHILD == 0)
  {
    LibXR::TestFatalHook::ArmExitOnFatal(FATAL_EXIT);
    func();
    _exit(0);
  }
  int status = 0;
  TEST_ASSERT(waitpid(CHILD, &status, 0) == CHILD);
  TEST_ASSERT(WIFEXITED(status));
  TEST_ASSERT(WEXITSTATUS(status) == 0 || WEXITSTATUS(status) == FATAL_EXIT);
  return WEXITSTATUS(status) == FATAL_EXIT;
}

void TestIndexedResourceRegistry()
{
  TEST_ASSERT(g_global_indexed_registry.Count() == 0U);
  TEST_ASSERT(!g_global_indexed_registry.IsClaimed(0U));
  TEST_ASSERT(!g_global_indexed_registry.IsClaimed(99U));

  LibXR::IndexedResourceRegistry<3U> reg{};
  reg.Claim(0U, LibXR::ResourceMode::EXCLUSIVE);
  TEST_ASSERT(reg.IsClaimed(0U));
  TEST_ASSERT(!reg.IsClaimed(1U));
  TEST_ASSERT(reg.Count() == 1U);

  // 共享模式允许同一索引多次 SHARED 登记 / Multiple SHARED claims on same index
  // succeed.
  reg.Claim(2U, LibXR::ResourceMode::SHARED);
  reg.Claim(2U, LibXR::ResourceMode::SHARED);
  TEST_ASSERT(reg.IsClaimed(2U));
  TEST_ASSERT(reg.Count() == 2U);

  // 独占冲突、共享+独占混用以及下标越界均触发 REQUIRE / Conflicts and out-of-range
  // indices fail fatally.
  TEST_ASSERT(EndsFatally([&]() { reg.Claim(0U, LibXR::ResourceMode::EXCLUSIVE); }));
  TEST_ASSERT(EndsFatally([&]() { reg.Claim(0U, LibXR::ResourceMode::SHARED); }));
  TEST_ASSERT(EndsFatally([&]() { reg.Claim(2U, LibXR::ResourceMode::EXCLUSIVE); }));
  TEST_ASSERT(EndsFatally([&]() { reg.Claim(3U, LibXR::ResourceMode::EXCLUSIVE); }));
  TEST_ASSERT(EndsFatally([&]() { reg.Claim(3U, LibXR::ResourceMode::SHARED); }));

  reg.Claim(1U, LibXR::ResourceMode::EXCLUSIVE);
  TEST_ASSERT(reg.Count() == 3U);
}

void TestSharedIrqTable()
{
  TEST_ASSERT(g_global_shared_irq.Count() == 0U);
  TEST_ASSERT(!g_global_shared_irq.DispatchAt(0U));
  TEST_ASSERT(!g_global_shared_irq.DispatchAt(99U));

  LibXR::SharedIrqTable<3U> table{};
  ResetTrace();

  // 空指针致命拦截 / Null handler is fatal.
  TEST_ASSERT(EndsFatally([&]() { table.RegisterAt(0U, nullptr); }));

  // 先注册槽 1（如 CAN1 / GPIOB），再注册槽 0（如 USB / GPIOA），广播仍严格 0 -> 1 /
  // Register slot 1 before slot 0; broadcast Dispatch() still runs slot 0 before slot 1.
  table.RegisterAt(1U, &Slot1Handler);
  table.RegisterAt(0U, &Slot0Handler);

  // 同槽重复注册相同函数保持幂等 / Duplicate same-slot registration is idempotent.
  table.RegisterAt(1U, &Slot1Handler);
  table.RegisterAt(0U, &Slot0Handler);
  TEST_ASSERT(table.Count() == 2U);

  // 广播分发（跳过未置位的槽 2） / Broadcast Dispatch() skips empty slot 2.
  table.Dispatch();
  TEST_ASSERT(g_trace.count == 2U);
  TEST_ASSERT(g_trace.ids[0] == 0);
  TEST_ASSERT(g_trace.ids[1] == 1);

  // O(1) DispatchAt 直取（命中/未注册空槽/越界槽） / O(1) DispatchAt hit, empty, OOB.
  ResetTrace();
  TEST_ASSERT(!table.DispatchAt(2U));
  TEST_ASSERT(!table.DispatchAt(3U));
  TEST_ASSERT(table.DispatchAt(1U));
  TEST_ASSERT(table.DispatchAt(0U));
  TEST_ASSERT(g_trace.count == 2U);
  TEST_ASSERT(g_trace.ids[0] == 1);
  TEST_ASSERT(g_trace.ids[1] == 0);

  // 向不同空闲槽位注册同一回调合法，并分别占有独立槽位 /
  // Distinct empty slots may register the same handler cleanly.
  table.RegisterAt(2U, &AltHandler);
  TEST_ASSERT(table.Count() == 3U);
  TEST_ASSERT(table.DispatchAt(2U));
  TEST_ASSERT(g_trace.alt_count == 1);

  // 同槽冲突替换与越界槽位均触发 REQUIRE / Conflicts and out-of-range slots fail fatally.
  TEST_ASSERT(EndsFatally([&]() { table.RegisterAt(0U, &AltHandler); }));
  TEST_ASSERT(EndsFatally([&]() { table.RegisterAt(1U, &Slot0Handler); }));
  TEST_ASSERT(EndsFatally([&]() { table.RegisterAt(3U, &Slot2Handler); }));
}

}  // namespace

void test_shared_resource()
{
  TestIndexedResourceRegistry();
  TestSharedIrqTable();
}
