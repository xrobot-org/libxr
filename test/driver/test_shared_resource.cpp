/**
 * @file test_shared_resource.cpp
 * @brief Unit tests for IndexedResourceRegistry and SharedIrqTable.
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
constinit LibXR::IndexedResourceRegistry<4U> global_indexed_registry{};
constinit LibXR::SharedIrqTable<4U> global_shared_irq{};

struct TraceState
{
  int ids[8]{};
  uint32_t count{0U};
  int alt_count{0};
} trace{};

void Slot0Handler() { trace.ids[trace.count++] = 0; }
void Slot1Handler() { trace.ids[trace.count++] = 1; }
void Slot2Handler() { trace.ids[trace.count++] = 2; }
void AltHandler() { trace.alt_count += 1; }
void ResetTrace() { trace = TraceState{}; }

template <typename Func>
bool EndsFatally(Func&& func)
{
  std::fflush(nullptr);
  const pid_t child = fork();
  TEST_ASSERT(child >= 0);
  if (child == 0)
  {
    LibXR::TestFatalHook::ArmExitOnFatal(FATAL_EXIT);
    func();
    _exit(0);
  }
  int status = 0;
  TEST_ASSERT(waitpid(child, &status, 0) == child && WIFEXITED(status) &&
              (WEXITSTATUS(status) == 0 || WEXITSTATUS(status) == FATAL_EXIT));
  return WEXITSTATUS(status) == FATAL_EXIT;
}

void TestIndexedResourceRegistry()
{
  TEST_ASSERT(global_indexed_registry.Count() == 0U &&
              !global_indexed_registry.IsClaimed(0U) &&
              !global_indexed_registry.IsClaimed(99U));
  LibXR::IndexedResourceRegistry<3U> reg{};
  reg.Claim(0U, LibXR::ResourceMode::EXCLUSIVE);
  reg.Claim(2U, LibXR::ResourceMode::SHARED);
  reg.Claim(2U, LibXR::ResourceMode::SHARED);
  TEST_ASSERT(reg.IsClaimed(0U) && !reg.IsClaimed(1U) && reg.IsClaimed(2U) &&
              reg.Count() == 2U &&
              EndsFatally([&]() { reg.Claim(0U, LibXR::ResourceMode::EXCLUSIVE); }) &&
              EndsFatally([&]() { reg.Claim(0U, LibXR::ResourceMode::SHARED); }) &&
              EndsFatally([&]() { reg.Claim(2U, LibXR::ResourceMode::EXCLUSIVE); }) &&
              EndsFatally([&]() { reg.Claim(3U, LibXR::ResourceMode::EXCLUSIVE); }));
  reg.Claim(1U, LibXR::ResourceMode::EXCLUSIVE);
  TEST_ASSERT(reg.Count() == 3U);
}

void TestSharedIrqTable()
{
  TEST_ASSERT(global_shared_irq.Count() == 0U && !global_shared_irq.DispatchAt(0U));
  LibXR::SharedIrqTable<3U> table{};
  ResetTrace();
  TEST_ASSERT(EndsFatally([&]() { table.RegisterAt(0U, nullptr); }));
  table.RegisterAt(1U, &Slot1Handler);
  table.RegisterAt(0U, &Slot0Handler);
  table.RegisterAt(1U, &Slot1Handler);
  table.Dispatch();
  TEST_ASSERT(table.Count() == 2U && trace.count == 2U && trace.ids[0] == 0 &&
              trace.ids[1] == 1);

  ResetTrace();
  TEST_ASSERT(!table.DispatchAt(2U) && !table.DispatchAt(3U) && table.DispatchAt(1U) &&
              table.DispatchAt(0U) && trace.count == 2U && trace.ids[0] == 1 &&
              trace.ids[1] == 0);

  table.RegisterAt(2U, &AltHandler);
  TEST_ASSERT(table.Count() == 3U && table.DispatchAt(2U) && trace.alt_count == 1 &&
              EndsFatally([&]() { table.RegisterAt(0U, &AltHandler); }) &&
              EndsFatally([&]() { table.RegisterAt(3U, &Slot2Handler); }));
}
}  // namespace

void test_shared_resource()
{
  TestIndexedResourceRegistry();
  TestSharedIrqTable();
}
