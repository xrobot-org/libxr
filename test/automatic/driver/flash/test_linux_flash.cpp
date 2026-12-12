/**
 * @file test_linux_flash.cpp
 * @brief LinuxBinaryFileFlash 原子持久化与失败回滚测试 /
 *        LinuxBinaryFileFlash atomic persistence and failure rollback tests.
 */

#include <dirent.h>
#include <fcntl.h>
#include <grp.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <sys/xattr.h>
#include <unistd.h>

#if defined(__linux__)
#include <linux/audit.h>
#include <linux/filter.h>
#include <linux/seccomp.h>
#include <sys/prctl.h>
#include <sys/syscall.h>
#endif

#include <algorithm>
#include <array>
#include <cerrno>
#include <climits>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

#include "linux_flash.hpp"
#include "test_assert.hpp"

namespace
{

constexpr size_t kFlashSize = 4096U;
constexpr size_t kEraseSize = 512U;
constexpr size_t kWriteSize = 16U;

std::vector<uint8_t> ReadRawDiskFile(const std::string& path)
{
  std::ifstream file(path, std::ios::binary | std::ios::ate);
  TEST_ASSERT(file.is_open());
  const std::streamsize size = file.tellg();
  TEST_ASSERT(size >= 0);
  file.seekg(0, std::ios::beg);
  std::vector<uint8_t> buf(static_cast<size_t>(size));
  if (size > 0)
  {
    TEST_ASSERT(file.read(reinterpret_cast<char*>(buf.data()), size).good());
  }
  return buf;
}

size_t CountTempArtifacts(const std::string& dir_path, const std::string&)
{
  DIR* dir = ::opendir(dir_path.c_str());
  TEST_ASSERT(dir != nullptr);
  size_t count = 0;
  const std::string prefix = ".libxr_flash_tmp.";
  while (struct dirent* ent = ::readdir(dir))
  {
    const std::string name(ent->d_name);
    if (name.rfind(prefix, 0) == 0)
    {
      ++count;
    }
  }
  ::closedir(dir);
  return count;
}

std::string MakeTempDir(const char* suffix)
{
  std::string tmpl = std::string("/tmp/libxr_flash_test_") + suffix + "_XXXXXX";
  char* created = ::mkdtemp(tmpl.data());
  TEST_ASSERT(created != nullptr);
  return tmpl;
}

void RemoveTempDir(const std::string& dir_path)
{
  DIR* dir = ::opendir(dir_path.c_str());
  if (dir != nullptr)
  {
    while (struct dirent* ent = ::readdir(dir))
    {
      const std::string name(ent->d_name);
      if (name != "." && name != "..")
      {
        (void)::unlink((dir_path + "/" + name).c_str());
      }
    }
    ::closedir(dir);
  }
  (void)::rmdir(dir_path.c_str());
}

void TestNormalPersistenceAndReopen()
{
  const std::string dir = MakeTempDir("persist");
  const std::string base = "flash.bin";
  const std::string path = dir + "/" + base;
  (void)::unlink(path.c_str());

  std::array<uint8_t, kFlashSize> expected{};
  expected.fill(0x00U);

  {
    LibXR::LinuxBinaryFileFlash<kFlashSize> flash(path, kEraseSize, kWriteSize, false,
                                                  true);
    TEST_ASSERT(flash.Erase(0U, kFlashSize) == LibXR::ErrorCode::OK);
    expected.fill(0xFFU);

    std::array<uint8_t, 64U> block_a{};
    for (size_t i = 0; i < block_a.size(); ++i)
    {
      block_a[i] = static_cast<uint8_t>(0xA0U ^ i);
    }
    TEST_ASSERT(flash.Write(512U, LibXR::ConstRawData{block_a.data(), block_a.size()}) ==
                LibXR::ErrorCode::OK);
    std::memcpy(expected.data() + 512U, block_a.data(), block_a.size());

    std::array<uint8_t, 32U> block_b{};
    for (size_t i = 0; i < block_b.size(); ++i)
    {
      block_b[i] = static_cast<uint8_t>(0x30U + i);
    }
    TEST_ASSERT(flash.Write(2048U, LibXR::ConstRawData{block_b.data(), block_b.size()}) ==
                LibXR::ErrorCode::OK);
    std::memcpy(expected.data() + 2048U, block_b.data(), block_b.size());

    std::array<uint8_t, kFlashSize> mem_read{};
    TEST_ASSERT(flash.Read(0U, LibXR::RawData{mem_read.data(), mem_read.size()}) ==
                LibXR::ErrorCode::OK);
    TEST_ASSERT(std::memcmp(mem_read.data(), expected.data(), kFlashSize) == 0);

    const std::vector<uint8_t> disk = ReadRawDiskFile(path);
    TEST_ASSERT(disk.size() == kFlashSize);
    TEST_ASSERT(std::memcmp(disk.data(), expected.data(), kFlashSize) == 0);
    TEST_ASSERT(CountTempArtifacts(dir, base) == 0U);
  }

  // 从磁盘重新打开并二次局部擦除，验证持久化与读写一致性。
  // Re-open from disk and erase one sector, verifying persistence and consistency.
  {
    LibXR::LinuxBinaryFileFlash<kFlashSize> reopened(path, kEraseSize, kWriteSize, false,
                                                     true);
    std::array<uint8_t, kFlashSize> mem_read{};
    TEST_ASSERT(reopened.Read(0U, LibXR::RawData{mem_read.data(), mem_read.size()}) ==
                LibXR::ErrorCode::OK);
    TEST_ASSERT(std::memcmp(mem_read.data(), expected.data(), kFlashSize) == 0);

    TEST_ASSERT(reopened.Erase(512U, kEraseSize) == LibXR::ErrorCode::OK);
    std::memset(expected.data() + 512U, 0xFF, kEraseSize);

    const std::vector<uint8_t> disk = ReadRawDiskFile(path);
    TEST_ASSERT(disk.size() == kFlashSize);
    TEST_ASSERT(std::memcmp(disk.data(), expected.data(), kFlashSize) == 0);
    TEST_ASSERT(CountTempArtifacts(dir, base) == 0U);
  }

  RemoveTempDir(dir);
}

void TestWriteFailurePreservesDiskAndMemory()
{
  // 1) 无效父路径（/dev/null 不是目录，对 root 也必定失败）。
  // 1) Invalid parent path (/dev/null is not a directory, fails even for root).
  {
    LibXR::LinuxBinaryFileFlash<kFlashSize> bad_flash("/dev/null/flash_bad.bin",
                                                      kEraseSize, kWriteSize);
    std::array<uint8_t, 16U> payload{};
    payload.fill(0x5AU);
    TEST_ASSERT(
        bad_flash.Write(0U, LibXR::ConstRawData{payload.data(), payload.size()}) ==
        LibXR::ErrorCode::FAILED);
    TEST_ASSERT(bad_flash.Erase(0U, kEraseSize) == LibXR::ErrorCode::FAILED);

    std::array<uint8_t, kFlashSize> mem_read{};
    TEST_ASSERT(bad_flash.Read(0U, LibXR::RawData{mem_read.data(), mem_read.size()}) ==
                LibXR::ErrorCode::OK);
    for (uint8_t b : mem_read)
    {
      TEST_ASSERT(b == 0x00U);
    }
  }

  // 2) 已有有效镜像：通过 RLIMIT_FSIZE 触发写入中途失败（root 下同样生效）。
  // 2) Existing valid image: trigger mid-write failure via RLIMIT_FSIZE (works as root).
  {
    const std::string dir = MakeTempDir("fail_rlimit");
    const std::string base = "flash.bin";
    const std::string path = dir + "/" + base;
    (void)::unlink(path.c_str());

    std::array<uint8_t, kFlashSize> baseline{};
    baseline.fill(0xFFU);

    {
      LibXR::LinuxBinaryFileFlash<kFlashSize> seed(path, kEraseSize, kWriteSize, false,
                                                   true);
      TEST_ASSERT(seed.Erase(0U, kFlashSize) == LibXR::ErrorCode::OK);
      std::array<uint8_t, 64U> initial{};
      for (size_t i = 0; i < initial.size(); ++i)
      {
        initial[i] = static_cast<uint8_t>(0x40U + i);
      }
      TEST_ASSERT(seed.Write(0U, LibXR::ConstRawData{initial.data(), initial.size()}) ==
                  LibXR::ErrorCode::OK);
      std::memcpy(baseline.data(), initial.data(), initial.size());
    }

    LibXR::LinuxBinaryFileFlash<kFlashSize> flash(path, kEraseSize, kWriteSize, false,
                                                  false);

    struct rlimit old_limit{};
    TEST_ASSERT(::getrlimit(RLIMIT_FSIZE, &old_limit) == 0);
    void (*old_sigxfsz)(int) = std::signal(SIGXFSZ, SIG_IGN);

    struct rlimit small_limit = old_limit;
    small_limit.rlim_cur = static_cast<rlim_t>(kFlashSize / 2U);
    TEST_ASSERT(::setrlimit(RLIMIT_FSIZE, &small_limit) == 0);

    std::array<uint8_t, 64U> new_data{};
    new_data.fill(0x12U);
    const LibXR::ErrorCode write_rc =
        flash.Write(1024U, LibXR::ConstRawData{new_data.data(), new_data.size()});
    const LibXR::ErrorCode erase_rc = flash.Erase(0U, kEraseSize);

    TEST_ASSERT(::setrlimit(RLIMIT_FSIZE, &old_limit) == 0);
    (void)std::signal(SIGXFSZ, old_sigxfsz);

    TEST_ASSERT(write_rc == LibXR::ErrorCode::FAILED);
    TEST_ASSERT(erase_rc == LibXR::ErrorCode::FAILED);
    TEST_ASSERT(CountTempArtifacts(dir, base) == 0U);

    // 内存与磁盘镜像均必须保持完全不变。
    // Both in-memory flash_area_ and on-disk image must remain completely intact.
    std::array<uint8_t, kFlashSize> mem_read{};
    TEST_ASSERT(flash.Read(0U, LibXR::RawData{mem_read.data(), mem_read.size()}) ==
                LibXR::ErrorCode::OK);
    TEST_ASSERT(std::memcmp(mem_read.data(), baseline.data(), kFlashSize) == 0);

    const std::vector<uint8_t> disk = ReadRawDiskFile(path);
    TEST_ASSERT(disk.size() == kFlashSize);
    TEST_ASSERT(std::memcmp(disk.data(), baseline.data(), kFlashSize) == 0);

    // 若非 root 进程，额外验证只读目录权限拒绝回滚。
    // For non-root runs, also verify read-only directory permission failure rollback.
    if (::geteuid() != 0)
    {
      TEST_ASSERT(::chmod(dir.c_str(), 0555) == 0);
      TEST_ASSERT(
          flash.Write(1024U, LibXR::ConstRawData{new_data.data(), new_data.size()}) ==
          LibXR::ErrorCode::FAILED);
      TEST_ASSERT(flash.Erase(0U, kEraseSize) == LibXR::ErrorCode::FAILED);
      TEST_ASSERT(::chmod(dir.c_str(), 0755) == 0);
      TEST_ASSERT(CountTempArtifacts(dir, base) == 0U);
      const std::vector<uint8_t> disk_after = ReadRawDiskFile(path);
      TEST_ASSERT(disk_after.size() == kFlashSize);
      TEST_ASSERT(std::memcmp(disk_after.data(), baseline.data(), kFlashSize) == 0);
    }

    RemoveTempDir(dir);
  }
}

void TestEdgeCasesAndConstructorReadState()
{
  const std::string dir = MakeTempDir("edges");
  const std::string partial_path = dir + "/partial.bin";

  // 构造时存在短于 FLASH_SIZE 的文件：前缀正确读取，剩余部分清零。
  // Existing file shorter than FLASH_SIZE: prefix loaded cleanly, tail stays zeroed.
  {
    std::ofstream out(partial_path, std::ios::binary | std::ios::trunc);
    TEST_ASSERT(out.is_open());
    const uint8_t hdr[4] = {0xDE, 0xAD, 0xBE, 0xEF};
    out.write(reinterpret_cast<const char*>(hdr), sizeof(hdr));
    out.close();

    LibXR::LinuxBinaryFileFlash<kFlashSize> flash(partial_path, kEraseSize, kWriteSize);
    std::array<uint8_t, 16U> head{};
    TEST_ASSERT(flash.Read(0U, LibXR::RawData{head.data(), head.size()}) ==
                LibXR::ErrorCode::OK);
    TEST_ASSERT(head[0] == 0xDE && head[1] == 0xAD && head[2] == 0xBE && head[3] == 0xEF);
    for (size_t i = 4U; i < head.size(); ++i)
    {
      TEST_ASSERT(head[i] == 0x00U);
    }

    // 越界与空指针边界检查 / Bounds and null-pointer checks.
    TEST_ASSERT(flash.Write(std::numeric_limits<size_t>::max() - 8U,
                            LibXR::ConstRawData{head.data(), 16U}) ==
                LibXR::ErrorCode::OUT_OF_RANGE);
    TEST_ASSERT(flash.Erase(std::numeric_limits<size_t>::max() - kEraseSize + 1U,
                            kEraseSize) == LibXR::ErrorCode::OUT_OF_RANGE);
    TEST_ASSERT(flash.Write(0U, LibXR::ConstRawData{nullptr, kWriteSize}) ==
                LibXR::ErrorCode::ARG_ERR);
  }

  // 把目录路径传给构造函数时，badbit 触发清零且不崩溃。
  // Passing a directory path to constructor resets flash_area_ cleanly without UB.
  {
    LibXR::LinuxBinaryFileFlash<kFlashSize> dir_flash(dir, kEraseSize, kWriteSize);
    std::array<uint8_t, kFlashSize> mem_read{};
    TEST_ASSERT(dir_flash.Read(0U, LibXR::RawData{mem_read.data(), mem_read.size()}) ==
                LibXR::ErrorCode::OK);
    for (uint8_t b : mem_read)
    {
      TEST_ASSERT(b == 0x00U);
    }
  }

  RemoveTempDir(dir);
}

void TestSymlinkAndPermissionsPreserved()
{
  const std::string dir = MakeTempDir("symlink_perm");
  const std::string real_path = dir + "/real.bin";
  const std::string link_path = dir + "/link.bin";
  const std::string dangling_target = dir + "/dangling_target.bin";
  const std::string dangling_link = dir + "/dangling_link.bin";

  // 1) 已有符号链接与自定义权限：写入后保持链接与权限不变。
  // 1) Existing symlink and custom permissions: both symlink and mode stay intact.
  {
    std::ofstream seed(real_path, std::ios::binary | std::ios::trunc);
    TEST_ASSERT(seed.is_open());
    std::array<uint8_t, kFlashSize> init_bytes{};
    init_bytes.fill(0xFFU);
    seed.write(reinterpret_cast<const char*>(init_bytes.data()),
               static_cast<std::streamsize>(init_bytes.size()));
    seed.close();
    TEST_ASSERT(::chmod(real_path.c_str(), 0640) == 0);
    TEST_ASSERT(::symlink(real_path.c_str(), link_path.c_str()) == 0);

    LibXR::LinuxBinaryFileFlash<kFlashSize> flash(link_path, kEraseSize, kWriteSize,
                                                  false, true);
    std::array<uint8_t, 16U> payload{};
    payload.fill(0x5CU);
    TEST_ASSERT(flash.Write(0U, LibXR::ConstRawData{payload.data(), payload.size()}) ==
                LibXR::ErrorCode::OK);

    struct stat link_st{};
    TEST_ASSERT(::lstat(link_path.c_str(), &link_st) == 0);
    TEST_ASSERT(S_ISLNK(link_st.st_mode));

    struct stat real_st{};
    TEST_ASSERT(::stat(real_path.c_str(), &real_st) == 0);
    TEST_ASSERT((real_st.st_mode & 07777) == 0640);

    const std::vector<uint8_t> disk = ReadRawDiskFile(real_path);
    TEST_ASSERT(disk.size() == kFlashSize);
    TEST_ASSERT(std::memcmp(disk.data(), payload.data(), payload.size()) == 0);
    TEST_ASSERT(CountTempArtifacts(dir, "real.bin") == 0U);
  }

  // 2) 悬空相对符号链接：写入在目标路径创建实体文件且不替换链接本身。
  // 2) Dangling relative symlink: creates target file without replacing the symlink.
  {
    TEST_ASSERT(::symlink("dangling_target.bin", dangling_link.c_str()) == 0);
    LibXR::LinuxBinaryFileFlash<kFlashSize> flash(dangling_link, kEraseSize, kWriteSize);
    std::array<uint8_t, 16U> payload{};
    payload.fill(0xA3U);
    TEST_ASSERT(flash.Write(16U, LibXR::ConstRawData{payload.data(), payload.size()}) ==
                LibXR::ErrorCode::OK);

    struct stat link_st{};
    TEST_ASSERT(::lstat(dangling_link.c_str(), &link_st) == 0);
    TEST_ASSERT(S_ISLNK(link_st.st_mode));

    const std::vector<uint8_t> disk = ReadRawDiskFile(dangling_target);
    TEST_ASSERT(disk.size() == kFlashSize);
    TEST_ASSERT(std::memcmp(disk.data() + 16U, payload.data(), payload.size()) == 0);
  }

  // 3) 非 root 进程：只读 0444 目标文件在可写目录中仍应拒绝覆写。
  // 3) Non-root run: read-only 0444 target in a writable directory rejects overwrite.
  if (::geteuid() != 0)
  {
    const std::string ro_path = dir + "/ro.bin";
    {
      LibXR::LinuxBinaryFileFlash<kFlashSize> seed(ro_path, kEraseSize, kWriteSize);
      TEST_ASSERT(seed.Erase(0U, kFlashSize) == LibXR::ErrorCode::OK);
    }
    TEST_ASSERT(::chmod(ro_path.c_str(), 0444) == 0);
    LibXR::LinuxBinaryFileFlash<kFlashSize> ro_flash(ro_path, kEraseSize, kWriteSize);
    std::array<uint8_t, 16U> payload{};
    payload.fill(0x11U);
    TEST_ASSERT(ro_flash.Write(0U, LibXR::ConstRawData{payload.data(), payload.size()}) ==
                LibXR::ErrorCode::FAILED);
    TEST_ASSERT(::chmod(ro_path.c_str(), 0644) == 0);
  }

  // 4) 255 字节最长合法目标文件名：短临时文件名可正常落盘更新。
  // 4) Max-length (255-byte) target filename: short temp basename persists cleanly.
  {
    const std::string long_name(255U, 'a');
    const std::string long_path = dir + "/" + long_name;
    LibXR::LinuxBinaryFileFlash<kFlashSize> long_flash(long_path, kEraseSize, kWriteSize);
    TEST_ASSERT(long_flash.Erase(0U, kFlashSize) == LibXR::ErrorCode::OK);
    std::array<uint8_t, 16U> payload{};
    payload.fill(0x7DU);
    TEST_ASSERT(
        long_flash.Write(0U, LibXR::ConstRawData{payload.data(), payload.size()}) ==
        LibXR::ErrorCode::OK);
    TEST_ASSERT(CountTempArtifacts(dir, long_name) == 0U);
  }

  // 5) 尾随 `/` 与 `/.` 目录语义不得被折叠掉，也不能覆盖同名普通文件。
  // 5) Trailing `/` and `/.` directory semantics must be preserved and must not overwrite
  // a file.
  {
    const std::string trail_file = dir + "/trail.bin";
    {
      LibXR::LinuxBinaryFileFlash<kFlashSize> seed(trail_file, kEraseSize, kWriteSize);
      TEST_ASSERT(seed.Erase(0U, kFlashSize) == LibXR::ErrorCode::OK);
      std::array<uint8_t, 16U> init{};
      init.fill(0x5AU);
      TEST_ASSERT(seed.Write(0U, LibXR::ConstRawData{init.data(), init.size()}) ==
                  LibXR::ErrorCode::OK);
    }
    std::array<uint8_t, 16U> bad{};
    bad.fill(0xE1U);
    LibXR::LinuxBinaryFileFlash<kFlashSize> slash_flash(trail_file + "/", kEraseSize,
                                                        kWriteSize);
    TEST_ASSERT(slash_flash.Erase(0U, kFlashSize) == LibXR::ErrorCode::FAILED);
    TEST_ASSERT(slash_flash.Write(0U, LibXR::ConstRawData{bad.data(), bad.size()}) ==
                LibXR::ErrorCode::FAILED);

    LibXR::LinuxBinaryFileFlash<kFlashSize> dot_flash(trail_file + "/.", kEraseSize,
                                                      kWriteSize);
    TEST_ASSERT(dot_flash.Erase(0U, kFlashSize) == LibXR::ErrorCode::FAILED);
    TEST_ASSERT(dot_flash.Write(0U, LibXR::ConstRawData{bad.data(), bad.size()}) ==
                LibXR::ErrorCode::FAILED);

    const std::vector<uint8_t> disk = ReadRawDiskFile(trail_file);
    TEST_ASSERT(disk.size() == kFlashSize);
    for (size_t i = 0; i < 16U; ++i)
    {
      TEST_ASSERT(disk[i] == 0x5AU);
    }
  }

  // 6) 多跳符号链接各跳包含大量 `./` 段（每跳 800 个）时仍可正确解析并持久化。
  // 6) Multi-hop symlinks with 800 `./` segments per hop still resolve and persist
  // cleanly.
  {
    std::string dot_prefix;
    dot_prefix.reserve(1600U);
    for (int i = 0; i < 800; ++i)
    {
      dot_prefix += "./";
    }
    const std::string real_hop = dir + "/real_hop.bin";
    const std::string hop1 = dir + "/hop1.bin";
    const std::string hop2 = dir + "/hop2.bin";
    const std::string hop3 = dir + "/hop3.bin";
    TEST_ASSERT(::symlink((dot_prefix + "real_hop.bin").c_str(), hop1.c_str()) == 0);
    TEST_ASSERT(::symlink((dot_prefix + "hop1.bin").c_str(), hop2.c_str()) == 0);
    TEST_ASSERT(::symlink((dot_prefix + "hop2.bin").c_str(), hop3.c_str()) == 0);

    LibXR::LinuxBinaryFileFlash<kFlashSize> hop_flash(hop3, kEraseSize, kWriteSize);
    TEST_ASSERT(hop_flash.Erase(0U, kFlashSize) == LibXR::ErrorCode::OK);
    std::array<uint8_t, 16U> payload{};
    payload.fill(0x3CU);
    TEST_ASSERT(
        hop_flash.Write(32U, LibXR::ConstRawData{payload.data(), payload.size()}) ==
        LibXR::ErrorCode::OK);

    struct stat hop_st{};
    TEST_ASSERT(::lstat(hop3.c_str(), &hop_st) == 0);
    TEST_ASSERT(S_ISLNK(hop_st.st_mode));
    const std::vector<uint8_t> disk = ReadRawDiskFile(real_hop);
    TEST_ASSERT(disk.size() == kFlashSize);
    TEST_ASSERT(std::memcmp(disk.data() + 32U, payload.data(), payload.size()) == 0);

    LibXR::LinuxBinaryFileFlash<kFlashSize> hop_reopen(hop3, kEraseSize, kWriteSize);
    std::array<uint8_t, 16U> readback{};
    TEST_ASSERT(hop_reopen.Read(32U, LibXR::RawData{readback.data(), readback.size()}) ==
                LibXR::ErrorCode::OK);
    TEST_ASSERT(std::memcmp(readback.data(), payload.data(), payload.size()) == 0);
  }

  // 7) 超长父目录（~4080 字节）：合法路径（< PATH_MAX，拼接临时后缀超出
  // PATH_MAX）可写且重开一致；
  //    目标路径本身 >= PATH_MAX 时拒绝提交，防止落盘后重开读不到镜像。
  // 7) Deep parent directory (~4080 bytes): valid target (< PATH_MAX, temp > PATH_MAX)
  //    persists and reopens cleanly; target >= PATH_MAX is rejected before commit.
  {
    std::string deep_parent = dir;
    std::vector<std::string> deep_dirs;
    const std::string seg(200U, 'd');
    while (deep_parent.size() + 1U + seg.size() < 4082U)
    {
      deep_parent += "/" + seg;
      TEST_ASSERT(::mkdir(deep_parent.c_str(), 0755) == 0);
      deep_dirs.push_back(deep_parent);
    }
    const size_t tail_len = 4080U - deep_parent.size() - 1U;
    if (tail_len > 0U && tail_len <= 200U)
    {
      deep_parent += "/" + std::string(tail_len, 'e');
      TEST_ASSERT(::mkdir(deep_parent.c_str(), 0755) == 0);
      deep_dirs.push_back(deep_parent);
    }
    TEST_ASSERT(deep_parent.size() == 4080U);
    TEST_ASSERT(deep_parent.size() + 30U > PATH_MAX);

    const std::string over_path = deep_parent + "/0123456789abcdef";
    TEST_ASSERT(over_path.size() >= PATH_MAX);
    {
      LibXR::LinuxBinaryFileFlash<kFlashSize> over_flash(over_path, kEraseSize,
                                                         kWriteSize);
      std::array<uint8_t, 16U> payload{};
      payload.fill(0x44U);
      TEST_ASSERT(over_flash.Erase(0U, kFlashSize) == LibXR::ErrorCode::FAILED);
      TEST_ASSERT(
          over_flash.Write(0U, LibXR::ConstRawData{payload.data(), payload.size()}) ==
          LibXR::ErrorCode::FAILED);
      TEST_ASSERT(CountTempArtifacts(deep_parent, "0123456789abcdef") == 0U);
    }

    const std::string deep_file = deep_parent + "/f";
    std::array<uint8_t, 16U> payload_a{};
    payload_a.fill(0x6BU);
    {
      LibXR::LinuxBinaryFileFlash<kFlashSize> deep_flash(deep_file, kEraseSize,
                                                         kWriteSize);
      TEST_ASSERT(deep_flash.Erase(0U, kFlashSize) == LibXR::ErrorCode::OK);
      TEST_ASSERT(
          deep_flash.Write(0U, LibXR::ConstRawData{payload_a.data(), payload_a.size()}) ==
          LibXR::ErrorCode::OK);
    }
    {
      LibXR::LinuxBinaryFileFlash<kFlashSize> deep_reopen(deep_file, kEraseSize,
                                                          kWriteSize);
      std::array<uint8_t, 32U> check_buf{};
      TEST_ASSERT(
          deep_reopen.Read(0U, LibXR::RawData{check_buf.data(), check_buf.size()}) ==
          LibXR::ErrorCode::OK);
      TEST_ASSERT(std::memcmp(check_buf.data(), payload_a.data(), 16U) == 0);
      for (size_t i = 16U; i < 32U; ++i)
      {
        TEST_ASSERT(check_buf[i] == 0xFFU);
      }
      std::array<uint8_t, 16U> payload_b{};
      payload_b.fill(0x9EU);
      TEST_ASSERT(deep_reopen.Write(
                      16U, LibXR::ConstRawData{payload_b.data(), payload_b.size()}) ==
                  LibXR::ErrorCode::OK);
      TEST_ASSERT(
          deep_reopen.Read(0U, LibXR::RawData{check_buf.data(), check_buf.size()}) ==
          LibXR::ErrorCode::OK);
      TEST_ASSERT(std::memcmp(check_buf.data(), payload_a.data(), 16U) == 0);
      TEST_ASSERT(std::memcmp(check_buf.data() + 16U, payload_b.data(), 16U) == 0);
    }

    // 在 4080 字节深目录中通过 16 字节短相对路径读写与重开（完整路径 4097 >= PATH_MAX）。
    // Access, chdir invariance, and reopen via 16-byte relative filename inside 4080-byte
    // cwd.
    {
      const int saved_cwd_fd = ::open(".", O_RDONLY | O_DIRECTORY);
      TEST_ASSERT(saved_cwd_fd >= 0);
      TEST_ASSERT(::chdir(deep_parent.c_str()) == 0);
      const std::string rel16 = "0123456789abcdef";
      std::array<uint8_t, 16U> rel_a{};
      rel_a.fill(0x52U);
      std::array<uint8_t, 16U> rel_b{};
      rel_b.fill(0xA7U);
      {
        LibXR::LinuxBinaryFileFlash<kFlashSize> rel_deep(rel16, kEraseSize, kWriteSize);
        TEST_ASSERT(rel_deep.Erase(0U, kFlashSize) == LibXR::ErrorCode::OK);
        TEST_ASSERT(rel_deep.Write(0U, LibXR::ConstRawData{rel_a.data(), rel_a.size()}) ==
                    LibXR::ErrorCode::OK);
        TEST_ASSERT(::fchdir(saved_cwd_fd) == 0);
        TEST_ASSERT(
            rel_deep.Write(16U, LibXR::ConstRawData{rel_b.data(), rel_b.size()}) ==
            LibXR::ErrorCode::OK);
      }
      TEST_ASSERT(::chdir(deep_parent.c_str()) == 0);
      {
        LibXR::LinuxBinaryFileFlash<kFlashSize> rel_reopen(rel16, kEraseSize, kWriteSize);
        std::array<uint8_t, 32U> check_rel{};
        TEST_ASSERT(
            rel_reopen.Read(0U, LibXR::RawData{check_rel.data(), check_rel.size()}) ==
            LibXR::ErrorCode::OK);
        TEST_ASSERT(std::memcmp(check_rel.data(), rel_a.data(), 16U) == 0);
        TEST_ASSERT(std::memcmp(check_rel.data() + 16U, rel_b.data(), 16U) == 0);
      }
      TEST_ASSERT(::unlink(rel16.c_str()) == 0);
      TEST_ASSERT(::fchdir(saved_cwd_fd) == 0);
      (void)::close(saved_cwd_fd);
    }

    TEST_ASSERT(CountTempArtifacts(deep_parent, "f") == 0U);
    TEST_ASSERT(::unlink(deep_file.c_str()) == 0);
    for (auto it = deep_dirs.rbegin(); it != deep_dirs.rend(); ++it)
    {
      TEST_ASSERT(::rmdir(it->c_str()) == 0);
    }
  }

  // 8) root 权限下：异主/异组 0260 既有文件替换后保持原
  // UID/GID/mode；降权子进程因无法保留原
  //    属主且 0260 无属主读权限而拒写回滚。
  // 8) Under root: existing 0260 target with alien UID/GID keeps uid/gid/mode;
  // dropped-priv
  //    child rejects and rolls back without corrupting the 0260 image.
  if (::geteuid() == 0)
  {
    const std::string uid_file = dir + "/uid_0260.bin";
    {
      LibXR::LinuxBinaryFileFlash<kFlashSize> seed(uid_file, kEraseSize, kWriteSize);
      TEST_ASSERT(seed.Erase(0U, kFlashSize) == LibXR::ErrorCode::OK);
    }
    if (::chown(uid_file.c_str(), 65534, 65534) == 0 &&
        ::chmod(uid_file.c_str(), 0260) == 0)
    {
      LibXR::LinuxBinaryFileFlash<kFlashSize> uid_flash(uid_file, kEraseSize, kWriteSize);
      std::array<uint8_t, 16U> payload{};
      payload.fill(0x9AU);
      TEST_ASSERT(
          uid_flash.Write(0U, LibXR::ConstRawData{payload.data(), payload.size()}) ==
          LibXR::ErrorCode::OK);
      struct stat uid_st{};
      TEST_ASSERT(::stat(uid_file.c_str(), &uid_st) == 0);
      TEST_ASSERT(uid_st.st_uid == 65534);
      TEST_ASSERT(uid_st.st_gid == 65534);
      TEST_ASSERT((uid_st.st_mode & 07777) == 0260);

      const std::string alien_dir = MakeTempDir("alien0260");
      if (::chown(alien_dir.c_str(), 65534, 65534) == 0 &&
          ::chmod(alien_dir.c_str(), 0755) == 0)
      {
        const std::string alien_file = alien_dir + "/alien_0260.bin";
        {
          std::ofstream out(alien_file, std::ios::binary | std::ios::trunc);
          TEST_ASSERT(out.is_open());
          std::array<uint8_t, kFlashSize> seed_bytes{};
          seed_bytes.fill(0x3CU);
          out.write(reinterpret_cast<const char*>(seed_bytes.data()),
                    static_cast<std::streamsize>(seed_bytes.size()));
          out.close();
        }
        TEST_ASSERT(::chown(alien_file.c_str(), 0, 65534) == 0);
        TEST_ASSERT(::chmod(alien_file.c_str(), 0260) == 0);

        const pid_t child = ::fork();
        TEST_ASSERT(child >= 0);
        if (child == 0)
        {
          (void)::setgroups(0, nullptr);
          if (::setgid(65534) != 0 || ::setuid(65534) != 0)
          {
            _exit(2);
          }
          LibXR::LinuxBinaryFileFlash<kFlashSize> child_flash(alien_file, kEraseSize,
                                                              kWriteSize);
          std::array<uint8_t, 16U> bad_write{};
          bad_write.fill(0xABU);
          const LibXR::ErrorCode rc = child_flash.Write(
              0U, LibXR::ConstRawData{bad_write.data(), bad_write.size()});
          _exit((rc == LibXR::ErrorCode::FAILED) ? 0 : 1);
        }
        int status = 0;
        TEST_ASSERT(::waitpid(child, &status, 0) == child);
        TEST_ASSERT(WIFEXITED(status) && WEXITSTATUS(status) == 0);
        TEST_ASSERT(CountTempArtifacts(alien_dir, "alien_0260.bin") == 0U);
        struct stat alien_st{};
        TEST_ASSERT(::stat(alien_file.c_str(), &alien_st) == 0);
        TEST_ASSERT(alien_st.st_uid == 0);
        TEST_ASSERT(alien_st.st_gid == 65534);
        TEST_ASSERT((alien_st.st_mode & 07777) == 0260);
        const std::vector<uint8_t> alien_disk = ReadRawDiskFile(alien_file);
        TEST_ASSERT(alien_disk.size() == kFlashSize);
        for (uint8_t b : alien_disk)
        {
          TEST_ASSERT(b == 0x3CU);
        }
      }
      RemoveTempDir(alien_dir);
    }
  }

  // 9)
  // 相对路径构造后切换当前工作目录（chdir）：后续局部写入仍落到原镜像而非新目录同名文件。
  // 9) Relative path constructed before chdir(): later writes update the original image.
  {
    const std::string dir_a = MakeTempDir("chdir_a");
    const std::string dir_b = MakeTempDir("chdir_b");
    char saved_cwd[PATH_MAX];
    TEST_ASSERT(::getcwd(saved_cwd, sizeof(saved_cwd)) != nullptr);

    {
      std::ofstream seed_b(dir_b + "/rel_flash.bin", std::ios::binary | std::ios::trunc);
      TEST_ASSERT(seed_b.is_open());
      std::array<uint8_t, kFlashSize> b_bytes{};
      b_bytes.fill(0x22U);
      seed_b.write(reinterpret_cast<const char*>(b_bytes.data()),
                   static_cast<std::streamsize>(b_bytes.size()));
      seed_b.close();
    }

    TEST_ASSERT(::chdir(dir_a.c_str()) == 0);
    LibXR::LinuxBinaryFileFlash<kFlashSize> rel_flash("rel_flash.bin", kEraseSize,
                                                      kWriteSize);
    TEST_ASSERT(rel_flash.Erase(0U, kFlashSize) == LibXR::ErrorCode::OK);
    std::array<uint8_t, 16U> part_a{};
    part_a.fill(0x71U);
    TEST_ASSERT(rel_flash.Write(0U, LibXR::ConstRawData{part_a.data(), part_a.size()}) ==
                LibXR::ErrorCode::OK);

    TEST_ASSERT(::chdir(dir_b.c_str()) == 0);
    std::array<uint8_t, 16U> part_b{};
    part_b.fill(0x83U);
    TEST_ASSERT(rel_flash.Write(16U, LibXR::ConstRawData{part_b.data(), part_b.size()}) ==
                LibXR::ErrorCode::OK);
    TEST_ASSERT(::chdir(saved_cwd) == 0);

    const std::vector<uint8_t> disk_a = ReadRawDiskFile(dir_a + "/rel_flash.bin");
    TEST_ASSERT(disk_a.size() == kFlashSize);
    TEST_ASSERT(std::memcmp(disk_a.data(), part_a.data(), 16U) == 0);
    TEST_ASSERT(std::memcmp(disk_a.data() + 16U, part_b.data(), 16U) == 0);
    const std::vector<uint8_t> disk_b = ReadRawDiskFile(dir_b + "/rel_flash.bin");
    TEST_ASSERT(disk_b.size() == kFlashSize);
    for (uint8_t b : disk_b)
    {
      TEST_ASSERT(b == 0x22U);
    }
    RemoveTempDir(dir_a);
    RemoveTempDir(dir_b);
  }

  // 10) 非特权进程在 umask 0466 下新建不可读镜像（0200）：提交前因 O_RDONLY
  // 校验失败而回滚。 10) Unprivileged caller with umask 0466 (0200 new file): rejected
  // before renameat.
  {
    const std::string umask_dir = MakeTempDir("umask0466");
    bool can_run_nonroot = (::geteuid() != 0);
    if (!can_run_nonroot)
    {
      can_run_nonroot = (::chown(umask_dir.c_str(), 65534, 65534) == 0 &&
                         ::chmod(umask_dir.c_str(), 0755) == 0);
    }
    if (can_run_nonroot)
    {
      const std::string umask_file = umask_dir + "/unreadable_new.bin";
      const pid_t child = ::fork();
      TEST_ASSERT(child >= 0);
      if (child == 0)
      {
        if (::geteuid() == 0)
        {
          (void)::setgroups(0, nullptr);
          if (::setgid(65534) != 0 || ::setuid(65534) != 0)
          {
            _exit(2);
          }
        }
        (void)::umask(0466);
        LibXR::LinuxBinaryFileFlash<kFlashSize> u_flash(umask_file, kEraseSize,
                                                        kWriteSize);
        const LibXR::ErrorCode rc = u_flash.Erase(0U, kFlashSize);
        _exit((rc == LibXR::ErrorCode::FAILED) ? 0 : 1);
      }
      int status = 0;
      TEST_ASSERT(::waitpid(child, &status, 0) == child);
      TEST_ASSERT(WIFEXITED(status) && WEXITSTATUS(status) == 0);
      struct stat st{};
      TEST_ASSERT(::lstat(umask_file.c_str(), &st) != 0 && errno == ENOENT);
      TEST_ASSERT(CountTempArtifacts(umask_dir, "unreadable_new.bin") == 0U);
    }
    RemoveTempDir(umask_dir);
  }

  // 11) 既有镜像带有 POSIX 访问 ACL（system.posix_acl_access）与 user.*
  // xattr：替换后保留。 11) Existing image with POSIX access ACL and user.* xattr
  // preserves them across Write().
  {
    const std::string acl_dir = MakeTempDir("posix_acl");
    TEST_ASSERT(::chmod(acl_dir.c_str(), 0755) == 0);
    const std::string acl_file = acl_dir + "/acl_flash.bin";
    {
      LibXR::LinuxBinaryFileFlash<kFlashSize> seed(acl_file, kEraseSize, kWriteSize);
      TEST_ASSERT(seed.Erase(0U, kFlashSize) == LibXR::ErrorCode::OK);
    }
    TEST_ASSERT(::chmod(acl_file.c_str(), 0600) == 0);

    // Linux posix_acl_xattr (little-endian): version=2, 5 entries granting uid 65534 r--.
    struct AclEntry
    {
      uint16_t tag;
      uint16_t perm;
      uint32_t id;
    };
    struct AclBlob
    {
      uint32_t version;
      AclEntry entries[5];
    };
    static_assert(sizeof(AclBlob) == 44U, "Unexpected POSIX ACL xattr layout");
    const AclBlob acl_blob = {
        2U,
        {
            {0x01U, 06U, 0xFFFFFFFFU},
            {0x02U, 04U, 65534U},
            {0x04U, 00U, 0xFFFFFFFFU},
            {0x10U, 04U, 0xFFFFFFFFU},
            {0x20U, 00U, 0xFFFFFFFFU},
        },
    };
    const char kUserTag[] = "libxr_xattr_v1";
    const bool user_xattr_set = (::setxattr(acl_file.c_str(), "user.libxr_tag", kUserTag,
                                            sizeof(kUserTag) - 1U, 0) == 0);
    if (!user_xattr_set)
    {
      TEST_ASSERT(errno == ENOTSUP || errno == EOPNOTSUPP || errno == ENOSYS);
    }
    const int set_acl_rc = ::setxattr(acl_file.c_str(), "system.posix_acl_access",
                                      &acl_blob, sizeof(acl_blob), 0);
    if (set_acl_rc != 0)
    {
      TEST_ASSERT(errno == ENOTSUP || errno == EOPNOTSUPP || errno == ENOSYS);
    }
    else
    {
      LibXR::LinuxBinaryFileFlash<kFlashSize> acl_flash(acl_file, kEraseSize, kWriteSize);
      std::array<uint8_t, 16U> payload{};
      payload.fill(0xC9U);
      TEST_ASSERT(
          acl_flash.Write(0U, LibXR::ConstRawData{payload.data(), payload.size()}) ==
          LibXR::ErrorCode::OK);

      AclBlob read_acl{};
      const ssize_t acl_n = ::getxattr(acl_file.c_str(), "system.posix_acl_access",
                                       &read_acl, sizeof(read_acl));
      TEST_ASSERT(acl_n == static_cast<ssize_t>(sizeof(acl_blob)));
      TEST_ASSERT(std::memcmp(&read_acl, &acl_blob, sizeof(acl_blob)) == 0);

      if (user_xattr_set)
      {
        char tag_buf[32] = {};
        const ssize_t tag_n =
            ::getxattr(acl_file.c_str(), "user.libxr_tag", tag_buf, sizeof(tag_buf));
        TEST_ASSERT(tag_n == static_cast<ssize_t>(sizeof(kUserTag) - 1U));
        TEST_ASSERT(std::memcmp(tag_buf, kUserTag, sizeof(kUserTag) - 1U) == 0);
      }

      if (::geteuid() == 0)
      {
        const pid_t child = ::fork();
        TEST_ASSERT(child >= 0);
        if (child == 0)
        {
          (void)::setgroups(0, nullptr);
          if (::setgid(65534) != 0 || ::setuid(65534) != 0)
          {
            _exit(2);
          }
          const int rfd = ::open(acl_file.c_str(), O_RDONLY);
          if (rfd < 0)
          {
            _exit(3);
          }
          uint8_t head[16] = {};
          const ssize_t rn = ::read(rfd, head, sizeof(head));
          (void)::close(rfd);
          _exit((rn == 16 && head[0] == 0xC9U) ? 0 : 4);
        }
        int status = 0;
        TEST_ASSERT(::waitpid(child, &status, 0) == child);
        TEST_ASSERT(WIFEXITED(status) && WEXITSTATUS(status) == 0);
      }

      // 11b) 父目录带默认 ACL（system.posix_acl_default），但原文件无扩展访问 ACL：
      //      替换时必须剥除临时文件继承的默认 ACL，且 fremovexattr
      //      失败（EIO）时必须回滚。
      // 11b) Parent directory has Default ACL while target file has no extended access
      //      ACL: replacement must strip inherited ACL, and roll back if fremovexattr
      //      fails with EIO.
      const std::string def_acl_dir = MakeTempDir("posix_def_acl");
      TEST_ASSERT(::chmod(def_acl_dir.c_str(), 0755) == 0);
      TEST_ASSERT(::setxattr(def_acl_dir.c_str(), "system.posix_acl_default", &acl_blob,
                             sizeof(acl_blob), 0) == 0);
      const std::string plain_file = def_acl_dir + "/plain.bin";
      {
        LibXR::LinuxBinaryFileFlash<kFlashSize> seed(plain_file, kEraseSize, kWriteSize);
        TEST_ASSERT(seed.Erase(0U, kFlashSize) == LibXR::ErrorCode::OK);
      }
      TEST_ASSERT(::removexattr(plain_file.c_str(), "system.posix_acl_access") == 0);
      TEST_ASSERT(::chmod(plain_file.c_str(), 0640) == 0);
      TEST_ASSERT(::getxattr(plain_file.c_str(), "system.posix_acl_access", nullptr, 0U) <
                      0 &&
                  errno == ENODATA);

      {
        LibXR::LinuxBinaryFileFlash<kFlashSize> plain_flash(plain_file, kEraseSize,
                                                            kWriteSize);
        std::array<uint8_t, 16U> payload_b{};
        payload_b.fill(0xB4U);
        TEST_ASSERT(plain_flash.Write(
                        0U, LibXR::ConstRawData{payload_b.data(), payload_b.size()}) ==
                    LibXR::ErrorCode::OK);
      }
      TEST_ASSERT(::getxattr(plain_file.c_str(), "system.posix_acl_access", nullptr, 0U) <
                      0 &&
                  errno == ENODATA);
      struct stat plain_st{};
      TEST_ASSERT(::lstat(plain_file.c_str(), &plain_st) == 0);
      TEST_ASSERT((plain_st.st_mode & 07777) == 0640);

      if (::geteuid() == 0)
      {
        const pid_t child = ::fork();
        TEST_ASSERT(child >= 0);
        if (child == 0)
        {
          (void)::setgroups(0, nullptr);
          if (::setgid(65534) != 0 || ::setuid(65534) != 0)
          {
            _exit(2);
          }
          const int rfd = ::open(plain_file.c_str(), O_RDONLY);
          if (rfd >= 0)
          {
            (void)::close(rfd);
            _exit(3);
          }
          _exit((errno == EACCES) ? 0 : 4);
        }
        int status = 0;
        TEST_ASSERT(::waitpid(child, &status, 0) == child);
        TEST_ASSERT(WIFEXITED(status) && WEXITSTATUS(status) == 0);
      }

#if defined(__linux__) && defined(__NR_fremovexattr) && defined(PR_SET_NO_NEW_PRIVS) && \
    defined(SECCOMP_MODE_FILTER) &&                                                     \
    ((defined(__x86_64__) && !defined(__ILP32__)) || defined(__aarch64__))
      {
        const pid_t child = ::fork();
        TEST_ASSERT(child >= 0);
        if (child == 0)
        {
          LibXR::LinuxBinaryFileFlash<kFlashSize> fail_flash(plain_file, kEraseSize,
                                                             kWriteSize);
#if defined(__x86_64__) && !defined(__ILP32__)
          constexpr uint32_t kSeccompArch = AUDIT_ARCH_X86_64;
#else
          constexpr uint32_t kSeccompArch = AUDIT_ARCH_AARCH64;
#endif
          struct sock_filter filter[] = {
              BPF_STMT(BPF_LD | BPF_W | BPF_ABS,
                       static_cast<uint32_t>(offsetof(struct seccomp_data, arch))),
              BPF_JUMP(BPF_JMP | BPF_JEQ | BPF_K, kSeccompArch, 0, 3),
              BPF_STMT(BPF_LD | BPF_W | BPF_ABS,
                       static_cast<uint32_t>(offsetof(struct seccomp_data, nr))),
              BPF_JUMP(BPF_JMP | BPF_JEQ | BPF_K,
                       static_cast<uint32_t>(__NR_fremovexattr), 0, 1),
              BPF_STMT(BPF_RET | BPF_K, SECCOMP_RET_ERRNO | (EIO & SECCOMP_RET_DATA)),
              BPF_STMT(BPF_RET | BPF_K, SECCOMP_RET_ALLOW),
          };
          struct sock_fprog prog = {
              static_cast<unsigned short>(sizeof(filter) / sizeof(filter[0])),
              filter,
          };
          if (::prctl(PR_SET_NO_NEW_PRIVS, 1, 0, 0, 0) != 0 ||
              ::prctl(PR_SET_SECCOMP, SECCOMP_MODE_FILTER, &prog) != 0)
          {
            _exit((errno == ENOSYS || errno == EINVAL || errno == EACCES) ? 77 : 2);
          }
          std::array<uint8_t, 16U> bad_payload{};
          bad_payload.fill(0x11U);
          std::array<uint8_t, 16U> expected_b{};
          expected_b.fill(0xB4U);
          const LibXR::ErrorCode rc = fail_flash.Write(
              0U, LibXR::ConstRawData{bad_payload.data(), bad_payload.size()});
          std::array<uint8_t, 16U> mem_head{};
          if (rc != LibXR::ErrorCode::FAILED ||
              fail_flash.Read(0U, LibXR::RawData{mem_head.data(), mem_head.size()}) !=
                  LibXR::ErrorCode::OK ||
              std::memcmp(mem_head.data(), expected_b.data(), expected_b.size()) != 0)
          {
            _exit(3);
          }
          _exit(0);
        }
        int status = 0;
        TEST_ASSERT(::waitpid(child, &status, 0) == child);
        TEST_ASSERT(WIFEXITED(status) &&
                    (WEXITSTATUS(status) == 0 || WEXITSTATUS(status) == 77));
        TEST_ASSERT(CountTempArtifacts(def_acl_dir, "plain.bin") == 0U);
        TEST_ASSERT(
            ::getxattr(plain_file.c_str(), "system.posix_acl_access", nullptr, 0U) < 0 &&
            errno == ENODATA);
        const std::vector<uint8_t> disk_after = ReadRawDiskFile(plain_file);
        std::array<uint8_t, 16U> expected_b{};
        expected_b.fill(0xB4U);
        TEST_ASSERT(
            disk_after.size() == kFlashSize &&
            std::memcmp(disk_after.data(), expected_b.data(), expected_b.size()) == 0);
      }
#endif

#if defined(__linux__) && defined(__NR_fchown) && defined(PR_SET_NO_NEW_PRIVS) && \
    defined(SECCOMP_MODE_FILTER) &&                                               \
    ((defined(__x86_64__) && !defined(__ILP32__)) || defined(__aarch64__))
      // 11d) fchown() 返回 EIO（非 EPERM）时严禁进入异主降级提交，必须回滚并保留原属主。
      // 11d) fchown() failing with EIO (not EPERM) must roll back instead of falling
      //      back to caller-UID replacement.
      if (::geteuid() == 0)
      {
        const std::string chown_file = def_acl_dir + "/chown_eio.bin";
        {
          LibXR::LinuxBinaryFileFlash<kFlashSize> seed(chown_file, kEraseSize,
                                                       kWriteSize);
          TEST_ASSERT(seed.Erase(0U, kFlashSize) == LibXR::ErrorCode::OK);
        }
        TEST_ASSERT(::removexattr(chown_file.c_str(), "system.posix_acl_access") == 0);
        TEST_ASSERT(::chmod(chown_file.c_str(), 0640) == 0);
        TEST_ASSERT(::chown(chown_file.c_str(), 65534U, ::getegid()) == 0);

        const pid_t child = ::fork();
        TEST_ASSERT(child >= 0);
        if (child == 0)
        {
          LibXR::LinuxBinaryFileFlash<kFlashSize> fail_flash(chown_file, kEraseSize,
                                                             kWriteSize);
#if defined(__x86_64__) && !defined(__ILP32__)
          constexpr uint32_t kSeccompArch = AUDIT_ARCH_X86_64;
#else
          constexpr uint32_t kSeccompArch = AUDIT_ARCH_AARCH64;
#endif
          struct sock_filter filter[] = {
              BPF_STMT(BPF_LD | BPF_W | BPF_ABS,
                       static_cast<uint32_t>(offsetof(struct seccomp_data, arch))),
              BPF_JUMP(BPF_JMP | BPF_JEQ | BPF_K, kSeccompArch, 0, 4),
              BPF_STMT(BPF_LD | BPF_W | BPF_ABS,
                       static_cast<uint32_t>(offsetof(struct seccomp_data, nr))),
              BPF_JUMP(BPF_JMP | BPF_JEQ | BPF_K, static_cast<uint32_t>(__NR_fchown), 1,
                       0),
              BPF_JUMP(BPF_JMP | BPF_JEQ | BPF_K, static_cast<uint32_t>(__NR_fchownat), 0,
                       1),
              BPF_STMT(BPF_RET | BPF_K, SECCOMP_RET_ERRNO | (EIO & SECCOMP_RET_DATA)),
              BPF_STMT(BPF_RET | BPF_K, SECCOMP_RET_ALLOW),
          };
          struct sock_fprog prog = {
              static_cast<unsigned short>(sizeof(filter) / sizeof(filter[0])),
              filter,
          };
          if (::prctl(PR_SET_NO_NEW_PRIVS, 1, 0, 0, 0) != 0 ||
              ::prctl(PR_SET_SECCOMP, SECCOMP_MODE_FILTER, &prog) != 0)
          {
            _exit((errno == ENOSYS || errno == EINVAL || errno == EACCES) ? 77 : 2);
          }
          std::array<uint8_t, 16U> bad_payload{};
          bad_payload.fill(0x22U);
          std::array<uint8_t, 16U> expected_ff{};
          expected_ff.fill(0xFFU);
          const LibXR::ErrorCode rc = fail_flash.Write(
              0U, LibXR::ConstRawData{bad_payload.data(), bad_payload.size()});
          std::array<uint8_t, 16U> mem_head{};
          if (rc != LibXR::ErrorCode::FAILED ||
              fail_flash.Read(0U, LibXR::RawData{mem_head.data(), mem_head.size()}) !=
                  LibXR::ErrorCode::OK ||
              std::memcmp(mem_head.data(), expected_ff.data(), expected_ff.size()) != 0)
          {
            _exit(3);
          }
          _exit(0);
        }
        int status = 0;
        TEST_ASSERT(::waitpid(child, &status, 0) == child);
        TEST_ASSERT(WIFEXITED(status) &&
                    (WEXITSTATUS(status) == 0 || WEXITSTATUS(status) == 77));
        TEST_ASSERT(CountTempArtifacts(def_acl_dir, "chown_eio.bin") == 0U);
        struct stat chown_st{};
        TEST_ASSERT(::lstat(chown_file.c_str(), &chown_st) == 0);
        TEST_ASSERT(chown_st.st_uid == 65534U);
        TEST_ASSERT((chown_st.st_mode & 07777) == 0640);
        const std::vector<uint8_t> chown_disk = ReadRawDiskFile(chown_file);
        std::array<uint8_t, 16U> expected_ff{};
        expected_ff.fill(0xFFU);
        TEST_ASSERT(
            chown_disk.size() == kFlashSize &&
            std::memcmp(chown_disk.data(), expected_ff.data(), expected_ff.size()) == 0);
      }
#endif
      RemoveTempDir(def_acl_dir);
    }
    RemoveTempDir(acl_dir);
  }

  RemoveTempDir(dir);
}

}  // namespace

void test_linux_flash()
{
  TestNormalPersistenceAndReopen();
  TestWriteFailurePreservesDiskAndMemory();
  TestEdgeCasesAndConstructorReadState();
  TestSymlinkAndPermissionsPreserved();
}
