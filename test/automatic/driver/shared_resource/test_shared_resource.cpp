/**
 * @file test_shared_resource.cpp
 * @brief 共享资源登记表与共享中断分发表单元测试 /
 *        Unit tests for ResourceRegistry, SharedIrqTable, and KeyedSharedIrqTable.
 *
 * 验证 constinit 零堆初始化、独占/共享资源冲突的 REQUIRE 致命拦截、广播与按键共享中断的
 * 幂等登记及顺序/键值分发、空指针/冲突覆盖/满表溢出拦截边界。
 * Verifies constinit zero-heap instantiation, fatal REQUIRE trapping on exclusive/mixed
 * ownership conflicts, idempotent shared-IRQ registration, broadcast and keyed dispatch,
 * and fatal handling of null handlers, key collisions, and capacity overflow.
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

constinit LibXR::ResourceRegistry<uint8_t, 4U> g_global_registry{};
constinit LibXR::IndexedResourceRegistry<4U> g_global_indexed_registry{};
constinit LibXR::SharedIrqTable<4U> g_global_shared_irq{};
constinit LibXR::KeyedSharedIrqTable<uint32_t, 4U> g_global_keyed_irq{};

struct TraceLog
{
  int ids[8]{};
  uint32_t count{0U};
};

void RecordHandler(void* ctx)
{
  auto* slot = static_cast<int*>(ctx);
  if (slot != nullptr)
  {
    *slot += 1;
  }
}

struct OrderedEntry
{
  TraceLog* log{nullptr};
  int id{0};
};

void OrderedHandler(void* ctx)
{
  auto* entry = static_cast<OrderedEntry*>(ctx);
  entry->log->ids[entry->log->count++] = entry->id;
}

void AltHandler(void* ctx) { RecordHandler(ctx); }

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

void TestResourceRegistry()
{
  TEST_ASSERT(g_global_registry.Count() == 0U);
  TEST_ASSERT(!g_global_registry.IsClaimed(0U));

  LibXR::ResourceRegistry<uint8_t, 3U> reg{};
  reg.Claim(1U, LibXR::ResourceMode::EXCLUSIVE);
  TEST_ASSERT(reg.IsClaimed(1U));
  TEST_ASSERT(!reg.IsClaimed(2U));
  TEST_ASSERT(reg.Count() == 1U);

  // 共享模式允许同一键多次 SHARED 登记 / Multiple SHARED claims on same key succeed.
  reg.Claim(2U, LibXR::ResourceMode::SHARED);
  reg.Claim(2U, LibXR::ResourceMode::SHARED);
  TEST_ASSERT(reg.IsClaimed(2U));
  TEST_ASSERT(reg.Count() == 2U);

  // 独占冲突、共享+独占混用以及满表溢出均触发致命错误 / Conflicts and overflow fail
  // fatally.
  TEST_ASSERT(EndsFatally([&]() { reg.Claim(1U, LibXR::ResourceMode::EXCLUSIVE); }));
  TEST_ASSERT(EndsFatally([&]() { reg.Claim(1U, LibXR::ResourceMode::SHARED); }));
  TEST_ASSERT(EndsFatally([&]() { reg.Claim(2U, LibXR::ResourceMode::EXCLUSIVE); }));

  reg.Claim(3U, LibXR::ResourceMode::EXCLUSIVE);
  TEST_ASSERT(reg.Count() == 3U);
  TEST_ASSERT(EndsFatally([&]() { reg.Claim(4U, LibXR::ResourceMode::EXCLUSIVE); }));
  TEST_ASSERT(EndsFatally([&]() { reg.Claim(4U, LibXR::ResourceMode::SHARED); }));
}

void TestSharedIrqTable()
{
  TEST_ASSERT(g_global_shared_irq.Count() == 0U);

  LibXR::SharedIrqTable<2U> table{};
  TraceLog log{};
  OrderedEntry first{&log, 10};
  OrderedEntry second{&log, 20};

  // 空指针致命拦截 / Null handler is fatal.
  TEST_ASSERT(EndsFatally([&]() { table.Register(nullptr, nullptr); }));

  table.Register(&OrderedHandler, &first);
  // 相同 (fn, ctx) 重复注册保持幂等 / Duplicate (fn, ctx) is idempotent.
  table.Register(&OrderedHandler, &first);
  TEST_ASSERT(table.Count() == 1U);

  // 相同 fn 不同 ctx 作为独立回调登记 / Distinct ctx with same fn registers a second
  // entry.
  table.Register(&OrderedHandler, &second);
  TEST_ASSERT(table.Count() == 2U);

  table.Dispatch();
  TEST_ASSERT(log.count == 2U);
  TEST_ASSERT(log.ids[0] == 10);
  TEST_ASSERT(log.ids[1] == 20);

  int extra = 0;
  TEST_ASSERT(EndsFatally([&]() { table.Register(&RecordHandler, &extra); }));
}

void TestSharedIrqTableFixedSlots()
{
  // 先注册槽位 1（如 CAN1），再注册槽位 0（如 USB），分发仍严格按 0 -> 1 顺序执行 /
  // Register slot 1 before slot 0; dispatch still runs slot 0 before slot 1.
  LibXR::SharedIrqTable<3U> fixed_table{};
  TraceLog log{};
  OrderedEntry usb_entry{&log, 0};
  OrderedEntry can_entry{&log, 1};
  OrderedEntry auto_entry{&log, 2};

  fixed_table.RegisterAt(1U, &OrderedHandler, &can_entry);
  fixed_table.RegisterAt(0U, &OrderedHandler, &usb_entry);
  // 同槽位重复相同 (fn, ctx) 保持幂等 / Idempotent duplicate registration on same slot.
  fixed_table.RegisterAt(1U, &OrderedHandler, &can_entry);
  fixed_table.RegisterAt(0U, &OrderedHandler, &usb_entry);
  TEST_ASSERT(fixed_table.Count() == 2U);

  fixed_table.Dispatch();
  TEST_ASSERT(log.count == 2U);
  TEST_ASSERT(log.ids[0] == 0);
  TEST_ASSERT(log.ids[1] == 1);

  // 同槽位冲突 fn/ctx、空指针及越界槽位均触发 REQUIRE / Conflicts, null handler, and
  // out-of-range slots fail fatally.
  TEST_ASSERT(
      EndsFatally([&]() { fixed_table.RegisterAt(0U, &AltHandler, &usb_entry); }));
  TEST_ASSERT(
      EndsFatally([&]() { fixed_table.RegisterAt(0U, &OrderedHandler, &can_entry); }));
  TEST_ASSERT(EndsFatally([&]() { fixed_table.RegisterAt(2U, nullptr, nullptr); }));
  TEST_ASSERT(
      EndsFatally([&]() { fixed_table.RegisterAt(3U, &OrderedHandler, &auto_entry); }));

  fixed_table.Register(&OrderedHandler, &auto_entry);
  TEST_ASSERT(fixed_table.Count() == 3U);

  // 混用 RegisterAt(1U) 与 Register() 时，Register() 自动落入最低空槽 0U 并先于 1U 分发 /
  // Mixing RegisterAt(1U) then Register() claims slot 0U and dispatches 0 -> 1.
  LibXR::SharedIrqTable<2U> mixed_table{};
  TraceLog mixed_log{};
  OrderedEntry m0{&mixed_log, 100};
  OrderedEntry m1{&mixed_log, 200};
  mixed_table.RegisterAt(1U, &OrderedHandler, &m1);
  mixed_table.Register(&OrderedHandler, &m0);
  // 满表情况下，已登记的 (fn, ctx) 在非 0 槽位仍保持幂等 /
  // Duplicate (fn, ctx) remains idempotent even when table is full.
  mixed_table.Register(&OrderedHandler, &m1);
  TEST_ASSERT(mixed_table.Count() == 2U);
  mixed_table.Dispatch();
  TEST_ASSERT(mixed_log.count == 2U);
  TEST_ASSERT(mixed_log.ids[0] == 100);
  TEST_ASSERT(mixed_log.ids[1] == 200);
}

void TestKeyedSharedIrqTable()
{
  TEST_ASSERT(g_global_keyed_irq.Count() == 0U);

  LibXR::KeyedSharedIrqTable<uint32_t, 2U> table{};
  int count_a = 0;
  int count_b = 0;

  TEST_ASSERT(EndsFatally([&]() { table.Register(1U, nullptr, nullptr); }));

  table.Register(1U, &RecordHandler, &count_a);
  // 同一键值重复注册完全相同的 (fn, ctx) 保持幂等 / Identical (key, fn, ctx) is
  // idempotent.
  table.Register(1U, &RecordHandler, &count_a);
  TEST_ASSERT(table.Count() == 1U);

  // 同一键值冲突回调或冲突上下文均触发 REQUIRE / Conflicting fn or ctx for same key fails
  // fatally.
  TEST_ASSERT(EndsFatally([&]() { table.Register(1U, &AltHandler, &count_a); }));
  TEST_ASSERT(EndsFatally([&]() { table.Register(1U, &RecordHandler, &count_b); }));

  table.Register(2U, &RecordHandler, &count_b);
  TEST_ASSERT(table.Count() == 2U);

  TEST_ASSERT(table.Dispatch(1U));
  TEST_ASSERT(table.Dispatch(2U));
  TEST_ASSERT(table.Dispatch(2U));
  TEST_ASSERT(!table.Dispatch(99U));
  TEST_ASSERT(count_a == 1);
  TEST_ASSERT(count_b == 2);

  TEST_ASSERT(EndsFatally([&]() { table.Register(3U, &RecordHandler, &count_a); }));
}

void TestKeyedSharedIrqTableFixedSlots()
{
  LibXR::KeyedSharedIrqTable<uint32_t, 3U> table{};
  int count_a = 0;
  int count_b = 0;

  // 先注册槽 1（GPIOB），再注册槽 0（GPIOA） / Register slot 1 before slot 0.
  table.RegisterAt(1U, 20U, &AltHandler, &count_b);
  table.RegisterAt(0U, 10U, &RecordHandler, &count_a);
  // 同槽相同 (key, fn, ctx) 保持幂等 / Idempotent duplicate registration on same slot.
  table.RegisterAt(1U, 20U, &AltHandler, &count_b);
  table.RegisterAt(0U, 10U, &RecordHandler, &count_a);
  TEST_ASSERT(table.Count() == 2U);

  // 同槽键/回调/上下文冲突、空指针及越界槽位均触发 REQUIRE /
  // Conflicts, null handler, and out-of-range slots fail fatally.
  TEST_ASSERT(
      EndsFatally([&]() { table.RegisterAt(0U, 99U, &RecordHandler, &count_a); }));
  TEST_ASSERT(EndsFatally([&]() { table.RegisterAt(0U, 10U, &AltHandler, &count_a); }));
  TEST_ASSERT(
      EndsFatally([&]() { table.RegisterAt(0U, 10U, &RecordHandler, &count_b); }));
  TEST_ASSERT(EndsFatally([&]() { table.RegisterAt(2U, 30U, nullptr, nullptr); }));
  TEST_ASSERT(
      EndsFatally([&]() { table.RegisterAt(3U, 30U, &RecordHandler, &count_a); }));

  TEST_ASSERT(table.Dispatch(10U));
  TEST_ASSERT(table.Dispatch(20U));
  TEST_ASSERT(!table.Dispatch(99U));
  TEST_ASSERT(count_a == 1);
  TEST_ASSERT(count_b == 1);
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

}  // namespace

void test_shared_resource()
{
  TestResourceRegistry();
  TestIndexedResourceRegistry();
  TestSharedIrqTable();
  TestSharedIrqTableFixedSlots();
  TestKeyedSharedIrqTable();
  TestKeyedSharedIrqTableFixedSlots();
}
