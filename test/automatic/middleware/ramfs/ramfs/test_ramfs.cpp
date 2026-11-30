/**
 * @file test_ramfs.cpp
 * @brief RamFS 节点与目录测试 / RamFS node and directory tests.
 *
 * 检查文件数据引用、只读属性、命令执行、节点查找、父目录关系和直接子节点遍历。
 * Check file references, read-only data, commands, lookup, parent links and direct-child
 * traversal.
 */

#include <atomic>
#include <cstdio>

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
      [](int* arg, int argc, char** argv)
      {
        UNUSED(argc);
        UNUSED(argv);
        *arg = *arg + 1;
        return 0;
      },
      &ramfs_arg);

  auto file_1 = LibXR::RamFS::CreateFile("test_file1", ramfs_arg);
  TEST_ASSERT(command.IsExecutable());
  TEST_ASSERT(!file_1.IsExecutable());

  // A command without an execution context.
  static int plain_calls = 0;
  static int plain_argc = -1;
  static char* plain_argv0 = nullptr;
  auto plain = LibXR::RamFS::CreateCommand("plain",
                                           [](int argc, char** argv) -> int
                                           {
                                             plain_calls++;
                                             plain_argc = argc;
                                             plain_argv0 = argv[0];
                                             return 7;
                                           });
  TEST_ASSERT(plain.IsExecutable());
  char plain_name[] = "plain";
  char* plain_argv[] = {plain_name};
  TEST_ASSERT(plain.Run(1, plain_argv) == 7);
  TEST_ASSERT(plain_calls == 1 && plain_argc == 1 && plain_argv0 == plain_name);
  ramfs.Add(plain);
  TEST_ASSERT(ramfs.FindFile("plain") == &plain);

  auto dir = LibXR::RamFS::CreateDir("test_dir");
  auto nested_dir = LibXR::RamFS::CreateDir("nested_dir");

  for (int i = 1; i < 10; i++)
  {
    command.Run(0, nullptr);
    TEST_ASSERT(file_1.Data<const int>() == i);
  }

  file_1.Data<int>() = 42;
  TEST_ASSERT(ramfs_arg == 42);

  const uint32_t ro_value = 0x12345678;
  auto ro_file = LibXR::RamFS::CreateFile("ro_file", ro_value);
  TEST_ASSERT(ro_file.IsReadOnly());
  TEST_ASSERT(ro_file.Data<const uint32_t>() == ro_value);
  const auto& ro_file_view = ro_file;
  TEST_ASSERT(ro_file_view.Data().size_ == sizeof(ro_value));

  uint16_t nested_value = 0x55AA;
  auto nested_file = LibXR::RamFS::CreateFile("nested_file", nested_value);

  uint32_t custom_context = 0xA5A55A5A;
  auto custom = LibXR::RamFS::Custom("custom_node", 0x42, &custom_context);

  ramfs.Add(dir);
  ramfs.Add(file_1);
  dir.Add(command);
  dir.Add(ro_file);
  dir.Add(nested_dir);
  dir.Add(custom);
  nested_dir.Add(nested_file);

  TEST_ASSERT(ramfs.FindDir("test") == nullptr);
  TEST_ASSERT(ramfs.FindFile("test") == nullptr);
  TEST_ASSERT(ramfs.FindCustom("test") == nullptr);
  TEST_ASSERT(dir.FindFile("test") == nullptr);

  TEST_ASSERT(ramfs.FindDir("test_dir") == &dir);
  TEST_ASSERT(ramfs.FindFile("test_file1") == &file_1);
  TEST_ASSERT(ramfs.FindFile("test_command") == &command);
  TEST_ASSERT(ramfs.FindFile("nested_file") == &nested_file);
  TEST_ASSERT(ramfs.FindCustom("custom_node") == &custom);
  TEST_ASSERT(dir.FindFile("test_command") == &command);
  TEST_ASSERT(dir.FindCustom("custom_node") == &custom);
  TEST_ASSERT(dir.FindNode("custom_node") == &custom);
  TEST_ASSERT(custom.kind_ == 0x42);
  TEST_ASSERT(custom.context_ == &custom_context);
  TEST_ASSERT(dir.FindFile("ro_file") == &ro_file);
  TEST_ASSERT(dir.FindDir(".") == &dir);
  TEST_ASSERT(dir.FindDir("..") == &ramfs.root_);
  TEST_ASSERT(nested_dir.FindDir("..") == &dir);

  uint32_t direct_child_count = 0;
  uint32_t direct_file_count = 0;
  uint32_t direct_dir_count = 0;
  uint32_t direct_custom_count = 0;
  dir.Foreach(
      [&](LibXR::RamFS::FsNode& node)
      {
        direct_child_count++;
        switch (node.GetNodeType())
        {
          case LibXR::RamFS::FsNodeType::FILE:
            direct_file_count++;
            break;
          case LibXR::RamFS::FsNodeType::DIR:
            direct_dir_count++;
            break;
          case LibXR::RamFS::FsNodeType::CUSTOM:
            direct_custom_count++;
            break;
          default:
            TEST_ASSERT(false);
            break;
        }
        return LibXR::ErrorCode::OK;
      });
  TEST_ASSERT(direct_child_count == 4);
  TEST_ASSERT(direct_file_count == 2);
  TEST_ASSERT(direct_dir_count == 1);
  TEST_ASSERT(direct_custom_count == 1);

  // Foreach 返回非 OK 时必须立即停止。
  // Foreach stops immediately when the callback returns non-OK.
  uint32_t visited = 0;
  TEST_ASSERT(dir.Foreach(
                  [&](LibXR::RamFS::FsNode&)
                  {
                    ++visited;
                    return visited == 2U ? LibXR::ErrorCode::BUSY : LibXR::ErrorCode::OK;
                  }) == LibXR::ErrorCode::BUSY);
  TEST_ASSERT(visited == 2U);

  // 不同挂接顺序（栈先声明目录还是先声明子节点）均可正确按声明逆序析构。
  // Both stack declaration orders destruct cleanly in reverse order.
  {
    int v_a = 1;
    auto order_dir_first = LibXR::RamFS::CreateDir("order_a");
    auto order_child = LibXR::RamFS::CreateFile("child_a", v_a);
    order_dir_first.Add(order_child);
    TEST_ASSERT(order_dir_first.FindFile("child_a") == &order_child);
    TEST_ASSERT(order_dir_first.FindDir(".") == &order_dir_first);
  }
  {
    int v_b = 2;
    auto order_child = LibXR::RamFS::CreateFile("child_b", v_b);
    auto order_dir_second = LibXR::RamFS::CreateDir("order_b");
    order_dir_second.Add(order_child);
    TEST_ASSERT(order_dir_second.FindFile("child_b") == &order_child);
  }

  // 并发向同一目录 Add 不同兄弟子节点，同时另一线程并发 FindNode / FindDir("..")。
  // Concurrent Add of distinct sibling nodes while another thread runs FindNode / "..".
  auto race_parent = LibXR::RamFS::CreateDir("race_parent");
  ramfs.Add(race_parent);
  constexpr uint32_t ADD_THREADS = 2U;
  constexpr uint32_t NODES_PER_THREAD = 16U;
  char names[ADD_THREADS][NODES_PER_THREAD][16]{};
  LibXR::RamFS::Dir* subdirs[ADD_THREADS][NODES_PER_THREAD]{};
  for (uint32_t t = 0; t < ADD_THREADS; ++t)
  {
    for (uint32_t i = 0; i < NODES_PER_THREAD; ++i)
    {
      std::snprintf(names[t][i], sizeof(names[t][i]), "d_%u_%u", t, i);
      subdirs[t][i] = new LibXR::RamFS::Dir(LibXR::RamFS::CreateDir(names[t][i]));
    }
  }

  std::atomic<uint32_t> ready{0U};
  std::atomic<uint32_t> start{0U};
  std::atomic<uint32_t> writers_done{0U};
  std::atomic<uint32_t> reader_hits{0U};

  struct AddCtx
  {
    uint32_t tid;
    LibXR::RamFS::Dir* parent;
    LibXR::RamFS::Dir* (*nodes)[NODES_PER_THREAD];
    std::atomic<uint32_t>* ready;
    std::atomic<uint32_t>* start;
    std::atomic<uint32_t>* reader_hits;
    std::atomic<uint32_t>* done;
  };
  AddCtx add_ctxs[ADD_THREADS]{};
  LibXR::Thread add_threads[ADD_THREADS];
  for (uint32_t t = 0; t < ADD_THREADS; ++t)
  {
    add_ctxs[t] =
        AddCtx{t, &race_parent, &subdirs[t], &ready, &start, &reader_hits, &writers_done};
    add_threads[t].Create<AddCtx*>(
        &add_ctxs[t],
        [](AddCtx* c)
        {
          c->ready->fetch_add(1U, std::memory_order_release);
          while (c->start->load(std::memory_order_acquire) == 0U)
          {
            LibXR::Thread::Yield();
          }
          constexpr uint32_t MID = NODES_PER_THREAD / 2U;
          for (uint32_t i = 0; i < MID; ++i)
          {
            c->parent->Add(*((*c->nodes)[i]));
          }
          while (c->reader_hits->load(std::memory_order_acquire) < 2U)
          {
            LibXR::Thread::Yield();
          }
          for (uint32_t i = MID; i < NODES_PER_THREAD; ++i)
          {
            c->parent->Add(*((*c->nodes)[i]));
          }
          c->done->fetch_add(1U, std::memory_order_release);
        },
        "ramfs_add", 4096, LibXR::Thread::Priority::MEDIUM);
  }

  struct ReaderCtx
  {
    LibXR::RamFS::Dir* parent;
    char (*names)[NODES_PER_THREAD][16];
    std::atomic<uint32_t>* ready;
    std::atomic<uint32_t>* start;
    std::atomic<uint32_t>* reader_hits;
    std::atomic<uint32_t>* done;
  };
  ReaderCtx reader_ctx{&race_parent, names, &ready, &start, &reader_hits, &writers_done};
  LibXR::Thread reader_thread;
  reader_thread.Create<ReaderCtx*>(
      &reader_ctx,
      [](ReaderCtx* c)
      {
        c->ready->fetch_add(1U, std::memory_order_release);
        while (c->start->load(std::memory_order_acquire) == 0U)
        {
          LibXR::Thread::Yield();
        }
        while (c->done->load(std::memory_order_acquire) < ADD_THREADS)
        {
          for (uint32_t t = 0; t < ADD_THREADS; ++t)
          {
            for (uint32_t i = 0; i < NODES_PER_THREAD; ++i)
            {
              auto* found = c->parent->FindDir(c->names[t][i]);
              if (found != nullptr)
              {
                TEST_ASSERT(found->FindDir("..") == c->parent);
                c->reader_hits->fetch_add(1U, std::memory_order_release);
              }
            }
          }
        }
      },
      "ramfs_read", 4096, LibXR::Thread::Priority::MEDIUM);

  while (ready.load(std::memory_order_acquire) != ADD_THREADS + 1U)
  {
    LibXR::Thread::Yield();
  }
  start.store(1U, std::memory_order_release);
  for (auto& th : add_threads)
  {
    TEST_ASSERT(th.Join() == LibXR::ErrorCode::OK);
  }
  TEST_ASSERT(reader_thread.Join() == LibXR::ErrorCode::OK);
  TEST_ASSERT(reader_hits.load(std::memory_order_acquire) >= 2U);
  for (uint32_t t = 0; t < ADD_THREADS; ++t)
  {
    for (uint32_t i = 0; i < NODES_PER_THREAD; ++i)
    {
      auto* found = race_parent.FindDir(names[t][i]);
      TEST_ASSERT(found == subdirs[t][i]);
      TEST_ASSERT(found->FindDir("..") == &race_parent);
    }
  }

  for (uint32_t t = 0; t < ADD_THREADS; ++t)
  {
    for (uint32_t i = 0; i < NODES_PER_THREAD; ++i)
    {
      delete subdirs[t][i];
    }
  }
}
