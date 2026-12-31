/**
 * @file test_ramfs.cpp
 * @brief RamFS 节点与目录测试 / RamFS node and directory tests.
 */

#include <atomic>
#include <cstdio>
#include <latch>
#include <memory>
#include <thread>
#include <vector>

#include "libxr.hpp"
#include "libxr_def.hpp"
#include "test.hpp"
#include "test_assert.hpp"

void test_ramfs()
{
  auto ramfs = LibXR::RamFS();
  int ramfs_arg = 0;
  auto command = LibXR::RamFS::CreateFile<int*>(
      "test_command",
      [](int* arg, int, char**)
      {
        (*arg)++;
        return 0;
      },
      &ramfs_arg);
  auto file_1 = LibXR::RamFS::CreateFile("test_file1", ramfs_arg);
  TEST_ASSERT(command.IsExecutable() && !file_1.IsExecutable());

  static int plain_calls = 0, plain_argc = -1;
  static char* plain_argv0 = nullptr;
  auto plain = LibXR::RamFS::CreateCommand("plain",
                                           [](int argc, char** argv) -> int
                                           {
                                             plain_calls++;
                                             plain_argc = argc;
                                             plain_argv0 = argv[0];
                                             return 7;
                                           });
  char plain_name[] = "plain";
  char* plain_argv[] = {plain_name};
  TEST_ASSERT(plain.IsExecutable() && plain.Run(1, plain_argv) == 7 && plain_calls == 1 &&
              plain_argc == 1 && plain_argv0 == plain_name);
  ramfs.Add(plain);
  TEST_ASSERT(ramfs.FindFile("plain") == &plain);

  auto dir = LibXR::RamFS::CreateDir("test_dir"),
       nested_dir = LibXR::RamFS::CreateDir("nested_dir");
  for (int i = 1; i < 10; i++)
  {
    command.Run(0, nullptr);
    TEST_ASSERT(file_1.Data<const int>() == i);
  }
  file_1.Data<int>() = 42;
  TEST_ASSERT(ramfs_arg == 42);

  const uint32_t ro_value = 0x12345678;
  auto ro_file = LibXR::RamFS::CreateFile("ro_file", ro_value);
  const auto& ro_view = ro_file;
  TEST_ASSERT(ro_file.IsReadOnly() && ro_file.Data<const uint32_t>() == ro_value &&
              ro_view.Data().size_ == sizeof(ro_value));

  uint16_t nested_value = 0x55AA;
  auto nested_file = LibXR::RamFS::CreateFile("nested_file", nested_value);
  uint32_t custom_ctx = 0xA5A55A5A;
  auto custom = LibXR::RamFS::Custom("custom_node", 0x42, &custom_ctx);

  ramfs.Add(dir);
  ramfs.Add(file_1);
  dir.Add(command);
  dir.Add(ro_file);
  dir.Add(nested_dir);
  dir.Add(custom);
  nested_dir.Add(nested_file);

  TEST_ASSERT(ramfs.FindDir("test") == nullptr && ramfs.FindFile("test") == nullptr &&
              ramfs.FindCustom("test") == nullptr && dir.FindFile("test") == nullptr &&
              ramfs.FindDir("test_dir") == &dir &&
              ramfs.FindFile("test_file1") == &file_1 &&
              ramfs.FindFile("test_command") == &command &&
              ramfs.FindFile("nested_file") == &nested_file &&
              ramfs.FindCustom("custom_node") == &custom &&
              dir.FindFile("test_command") == &command &&
              dir.FindCustom("custom_node") == &custom &&
              dir.FindNode("custom_node") == &custom &&
              dir.FindFile("ro_file") == &ro_file && custom.kind_ == 0x42 &&
              custom.context_ == &custom_ctx && dir.FindDir(".") == &dir &&
              dir.FindDir("..") == &ramfs.root_ && nested_dir.FindDir("..") == &dir);

  uint32_t cnt = 0, f_cnt = 0, d_cnt = 0, c_cnt = 0, visited = 0;
  dir.Foreach(
      [&](LibXR::RamFS::FsNode& node)
      {
        cnt++;
        const auto t = node.GetNodeType();
        TEST_ASSERT(t == LibXR::RamFS::FsNodeType::FILE ||
                    t == LibXR::RamFS::FsNodeType::DIR ||
                    t == LibXR::RamFS::FsNodeType::CUSTOM);
        f_cnt += (t == LibXR::RamFS::FsNodeType::FILE);
        d_cnt += (t == LibXR::RamFS::FsNodeType::DIR);
        c_cnt += (t == LibXR::RamFS::FsNodeType::CUSTOM);
        return LibXR::ErrorCode::OK;
      });
  TEST_ASSERT(cnt == 4 && f_cnt == 2 && d_cnt == 1 && c_cnt == 1 &&
              dir.Foreach(
                  [&](LibXR::RamFS::FsNode&)
                  {
                    return ++visited == 2U ? LibXR::ErrorCode::BUSY
                                           : LibXR::ErrorCode::OK;
                  }) == LibXR::ErrorCode::BUSY &&
              visited == 2U);

  {
    int v = 1;
    auto d = LibXR::RamFS::CreateDir("order_a");
    auto c = LibXR::RamFS::CreateFile("child_a", v);
    d.Add(c);
    TEST_ASSERT(d.FindFile("child_a") == &c && d.FindDir(".") == &d);
  }
  {
    int v = 2;
    auto c = LibXR::RamFS::CreateFile("child_b", v);
    auto d = LibXR::RamFS::CreateDir("order_b");
    d.Add(c);
    TEST_ASSERT(d.FindFile("child_b") == &c);
  }

  auto race_parent = LibXR::RamFS::CreateDir("race_parent");
  ramfs.Add(race_parent);
  constexpr uint32_t ADD_THREADS = 2U, NODES = 16U;
  char names[ADD_THREADS][NODES][16]{};
  std::unique_ptr<LibXR::RamFS::Dir> subdirs[ADD_THREADS][NODES]{};
  for (uint32_t t = 0; t < ADD_THREADS; ++t)
  {
    for (uint32_t i = 0; i < NODES; ++i)
    {
      std::snprintf(names[t][i], 16, "d_%u_%u", t, i);
      subdirs[t][i].reset(new LibXR::RamFS::Dir(LibXR::RamFS::CreateDir(names[t][i])));
    }
  }

  std::latch gate(static_cast<std::ptrdiff_t>(ADD_THREADS + 1U));
  std::atomic<uint32_t> done{0U}, hits{0U};
  std::vector<std::thread> ths;
  for (uint32_t t = 0; t < ADD_THREADS; ++t)
  {
    ths.emplace_back(
        [&, t]()
        {
          gate.arrive_and_wait();
          for (uint32_t i = 0; i < NODES / 2U; ++i)
          {
            race_parent.Add(*subdirs[t][i]);
          }
          while (hits.load(std::memory_order_acquire) < 2U)
          {
            std::this_thread::yield();
          }
          for (uint32_t i = NODES / 2U; i < NODES; ++i)
          {
            race_parent.Add(*subdirs[t][i]);
          }
          done.fetch_add(1U, std::memory_order_release);
        });
  }
  ths.emplace_back(
      [&]()
      {
        gate.arrive_and_wait();
        while (done.load(std::memory_order_acquire) < ADD_THREADS)
        {
          for (uint32_t t = 0; t < ADD_THREADS; ++t)
          {
            for (uint32_t i = 0; i < NODES; ++i)
            {
              if (auto* f = race_parent.FindDir(names[t][i]))
              {
                TEST_ASSERT(f->FindDir("..") == &race_parent);
                hits.fetch_add(1U, std::memory_order_release);
              }
            }
          }
        }
      });
  for (auto& th : ths)
  {
    th.join();
  }
  TEST_ASSERT(hits.load(std::memory_order_acquire) >= 2U);

  for (uint32_t t = 0; t < ADD_THREADS; ++t)
  {
    for (uint32_t i = 0; i < NODES; ++i)
    {
      auto* f = race_parent.FindDir(names[t][i]);
      TEST_ASSERT(f == subdirs[t][i].get() && f->FindDir("..") == &race_parent);
    }
  }
}
