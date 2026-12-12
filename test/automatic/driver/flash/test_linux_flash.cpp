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
#include <unistd.h>

#include <array>
#include <climits>
#include <csignal>
#include <cstddef>
#include <cstdint>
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

size_t CountTempArtifacts(const std::string& dir_path)
{
  DIR* dir = ::opendir(dir_path.c_str());
  TEST_ASSERT(dir != nullptr);
  size_t count = 0U;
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
  const std::string path = dir + "/flash.bin";
  std::array<uint8_t, kFlashSize> expected{};
  expected.fill(0x00U);

  {
    LibXR::LinuxBinaryFileFlash<kFlashSize> flash(path, kEraseSize, kWriteSize, false,
                                                  true);
    TEST_ASSERT(flash.Erase(0U, kFlashSize) == LibXR::ErrorCode::OK);
    expected.fill(0xFFU);

    std::array<uint8_t, 64U> block_a{};
    for (size_t i = 0U; i < block_a.size(); ++i)
    {
      block_a[i] = static_cast<uint8_t>(0xA0U ^ i);
    }
    TEST_ASSERT(flash.Write(512U, LibXR::ConstRawData{block_a.data(), block_a.size()}) ==
                LibXR::ErrorCode::OK);
    std::memcpy(expected.data() + 512U, block_a.data(), block_a.size());

    // write_as_one_check 开启时把 0 写回 1 须失败并回滚 / Writing 1 over 0 must fail.
    std::array<uint8_t, 16U> bad_flip{};
    bad_flip.fill(0xFFU);
    TEST_ASSERT(
        flash.Write(512U, LibXR::ConstRawData{bad_flip.data(), bad_flip.size()}) ==
        LibXR::ErrorCode::FAILED);

    std::array<uint8_t, kFlashSize> mem_read{};
    TEST_ASSERT(flash.Read(0U, LibXR::RawData{mem_read.data(), mem_read.size()}) ==
                LibXR::ErrorCode::OK);
    TEST_ASSERT(std::memcmp(mem_read.data(), expected.data(), kFlashSize) == 0);

    const std::vector<uint8_t> disk = ReadRawDiskFile(path);
    TEST_ASSERT(disk.size() == kFlashSize);
    TEST_ASSERT(std::memcmp(disk.data(), expected.data(), kFlashSize) == 0);
    TEST_ASSERT(CountTempArtifacts(dir) == 0U);
  }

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
    TEST_ASSERT(CountTempArtifacts(dir) == 0U);
  }

  RemoveTempDir(dir);
}

void TestFailuresBoundsAndReadOnlyTarget()
{
  // 1) 参数边界、未对齐写入与无效父目录拒绝 / Bounds, alignment, and invalid parent.
  {
    const std::string dir = MakeTempDir("bounds");
    const std::string path = dir + "/bounds.bin";
    LibXR::LinuxBinaryFileFlash<kFlashSize> flash(path, kEraseSize, kWriteSize);
    TEST_ASSERT(flash.Erase(0U, kFlashSize) == LibXR::ErrorCode::OK);

    std::array<uint8_t, kWriteSize> buf{};
    buf.fill(0x5AU);
    TEST_ASSERT(flash.Write(std::numeric_limits<size_t>::max() - 8U,
                            LibXR::ConstRawData{buf.data(), kWriteSize}) ==
                LibXR::ErrorCode::OUT_OF_RANGE);
    TEST_ASSERT(flash.Erase(std::numeric_limits<size_t>::max() - kEraseSize + 1U,
                            kEraseSize) == LibXR::ErrorCode::OUT_OF_RANGE);
    TEST_ASSERT(flash.Write(0U, LibXR::ConstRawData{nullptr, kWriteSize}) ==
                LibXR::ErrorCode::ARG_ERR);
    TEST_ASSERT(flash.Write(1U, LibXR::ConstRawData{buf.data(), kWriteSize}) ==
                LibXR::ErrorCode::FAILED);

    const std::vector<uint8_t> disk = ReadRawDiskFile(path);
    TEST_ASSERT(disk.size() == kFlashSize);
    for (uint8_t b : disk)
    {
      TEST_ASSERT(b == 0xFFU);
    }

    LibXR::LinuxBinaryFileFlash<kFlashSize> bad_flash("/dev/null/flash_bad.bin",
                                                      kEraseSize, kWriteSize);
    std::array<uint8_t, kWriteSize> rbuf{};
    TEST_ASSERT(bad_flash.Read(0U, LibXR::RawData{rbuf.data(), rbuf.size()}) ==
                LibXR::ErrorCode::FAILED);
    TEST_ASSERT(bad_flash.Write(0U, LibXR::ConstRawData{buf.data(), buf.size()}) ==
                LibXR::ErrorCode::FAILED);
    TEST_ASSERT(bad_flash.Erase(0U, kEraseSize) == LibXR::ErrorCode::FAILED);
    RemoveTempDir(dir);
  }

  // 2) RLIMIT_FSIZE 写入中途失败：磁盘与内存均保持回滚前内容且无残留临时文件。
  {
    const std::string dir = MakeTempDir("rlimit");
    const std::string path = dir + "/rlimit.bin";
    std::array<uint8_t, kFlashSize> baseline{};
    baseline.fill(0xFFU);
    {
      LibXR::LinuxBinaryFileFlash<kFlashSize> seed(path, kEraseSize, kWriteSize);
      TEST_ASSERT(seed.Erase(0U, kFlashSize) == LibXR::ErrorCode::OK);
      std::array<uint8_t, 64U> initial{};
      for (size_t i = 0U; i < initial.size(); ++i)
      {
        initial[i] = static_cast<uint8_t>(0x40U + i);
      }
      TEST_ASSERT(seed.Write(0U, LibXR::ConstRawData{initial.data(), initial.size()}) ==
                  LibXR::ErrorCode::OK);
      std::memcpy(baseline.data(), initial.data(), initial.size());
    }

    LibXR::LinuxBinaryFileFlash<kFlashSize> flash(path, kEraseSize, kWriteSize);
    struct rlimit old_limit{};
    TEST_ASSERT(::getrlimit(RLIMIT_FSIZE, &old_limit) == 0);
    void (*old_sigxfsz)(int) = std::signal(SIGXFSZ, SIG_IGN);
    struct rlimit small_limit = old_limit;
    small_limit.rlim_cur = static_cast<rlim_t>(kFlashSize / 2U);
    TEST_ASSERT(::setrlimit(RLIMIT_FSIZE, &small_limit) == 0);

    std::array<uint8_t, 64U> new_data{};
    new_data.fill(0x12U);
    const LibXR::ErrorCode w_rc =
        flash.Write(1024U, LibXR::ConstRawData{new_data.data(), new_data.size()});
    const LibXR::ErrorCode e_rc = flash.Erase(0U, kEraseSize);

    TEST_ASSERT(::setrlimit(RLIMIT_FSIZE, &old_limit) == 0);
    (void)std::signal(SIGXFSZ, old_sigxfsz);

    TEST_ASSERT(w_rc == LibXR::ErrorCode::FAILED);
    TEST_ASSERT(e_rc == LibXR::ErrorCode::FAILED);
    TEST_ASSERT(CountTempArtifacts(dir) == 0U);

    std::array<uint8_t, kFlashSize> mem_read{};
    TEST_ASSERT(flash.Read(0U, LibXR::RawData{mem_read.data(), mem_read.size()}) ==
                LibXR::ErrorCode::OK);
    TEST_ASSERT(std::memcmp(mem_read.data(), baseline.data(), kFlashSize) == 0);
    const std::vector<uint8_t> disk = ReadRawDiskFile(path);
    TEST_ASSERT(disk.size() == kFlashSize);
    TEST_ASSERT(std::memcmp(disk.data(), baseline.data(), kFlashSize) == 0);
    RemoveTempDir(dir);
  }

  // 3) 非特权只读 0444 目标文件拒绝覆写且不残留临时文件（root 下短暂降权测试）。
  {
    const std::string dir = MakeTempDir("readonly");
    const std::string ro_path = dir + "/ro.bin";
    {
      LibXR::LinuxBinaryFileFlash<kFlashSize> seed(ro_path, kEraseSize, kWriteSize);
      TEST_ASSERT(seed.Erase(0U, kFlashSize) == LibXR::ErrorCode::OK);
    }
    TEST_ASSERT(::chmod(dir.c_str(), 0777) == 0);
    TEST_ASSERT(::chmod(ro_path.c_str(), 0444) == 0);

    const pid_t child = ::fork();
    TEST_ASSERT(child >= 0);
    if (child == 0)
    {
      if (::geteuid() == 0)
      {
        (void)::setgroups(0U, nullptr);
        if (::setgid(65534) != 0 || ::setuid(65534) != 0)
        {
          _exit(2);
        }
      }
      LibXR::LinuxBinaryFileFlash<kFlashSize> ro_flash(ro_path, kEraseSize, kWriteSize);
      std::array<uint8_t, kWriteSize> payload{};
      payload.fill(0x11U);
      const LibXR::ErrorCode rc =
          ro_flash.Write(0U, LibXR::ConstRawData{payload.data(), payload.size()});
      _exit((rc == LibXR::ErrorCode::FAILED) ? 0 : 1);
    }
    int status = 0;
    TEST_ASSERT(::waitpid(child, &status, 0) == child);
    TEST_ASSERT(WIFEXITED(status) && WEXITSTATUS(status) == 0);
    TEST_ASSERT(CountTempArtifacts(dir) == 0U);
    TEST_ASSERT(::chmod(ro_path.c_str(), 0644) == 0);
    RemoveTempDir(dir);
  }
}

void TestPathsSymlinksAndModes()
{
  const std::string dir = MakeTempDir("paths_modes");

  // 1) 限制性 umask(0077) 下保持既有 0640 权限位。
  {
    const std::string path = dir + "/mode.bin";
    {
      LibXR::LinuxBinaryFileFlash<kFlashSize> seed(path, kEraseSize, kWriteSize);
      TEST_ASSERT(seed.Erase(0U, kFlashSize) == LibXR::ErrorCode::OK);
    }
    TEST_ASSERT(::chmod(path.c_str(), 0640) == 0);
    const mode_t old_mask = ::umask(0077);
    LibXR::LinuxBinaryFileFlash<kFlashSize> flash(path, kEraseSize, kWriteSize);
    std::array<uint8_t, kWriteSize> payload{};
    payload.fill(0x2BU);
    TEST_ASSERT(flash.Write(0U, LibXR::ConstRawData{payload.data(), payload.size()}) ==
                LibXR::ErrorCode::OK);
    (void)::umask(old_mask);

    struct stat st{};
    TEST_ASSERT(::stat(path.c_str(), &st) == 0);
    TEST_ASSERT((st.st_mode & 07777) == 0640);
  }

  // 2) 接近 NAME_MAX 的 250 字节长文件名读写与擦除。
  {
    const std::string long_name(250U, 'a');
    const std::string long_path = dir + "/" + long_name;
    LibXR::LinuxBinaryFileFlash<kFlashSize> long_flash(long_path, kEraseSize, kWriteSize);
    TEST_ASSERT(long_flash.Erase(0U, kFlashSize) == LibXR::ErrorCode::OK);
    std::array<uint8_t, kWriteSize> payload{};
    payload.fill(0x7DU);
    TEST_ASSERT(
        long_flash.Write(0U, LibXR::ConstRawData{payload.data(), payload.size()}) ==
        LibXR::ErrorCode::OK);
    TEST_ASSERT(CountTempArtifacts(dir) == 0U);
  }

  // 3) 指向既有常规文件的绝对/相对符号链接（保持链接不断，更新目标文件）。
  {
    const std::string real_path = dir + "/real.bin";
    const std::string abs_link = dir + "/abs_link.bin";
    const std::string rel_link = dir + "/rel_link.bin";
    {
      LibXR::LinuxBinaryFileFlash<kFlashSize> seed(real_path, kEraseSize, kWriteSize);
      TEST_ASSERT(seed.Erase(0U, kFlashSize) == LibXR::ErrorCode::OK);
    }
    TEST_ASSERT(::symlink(real_path.c_str(), abs_link.c_str()) == 0);
    TEST_ASSERT(::symlink("real.bin", rel_link.c_str()) == 0);

    std::array<uint8_t, kWriteSize> p1{};
    p1.fill(0x5CU);
    LibXR::LinuxBinaryFileFlash<kFlashSize> f_abs(abs_link, kEraseSize, kWriteSize);
    TEST_ASSERT(f_abs.Write(0U, LibXR::ConstRawData{p1.data(), p1.size()}) ==
                LibXR::ErrorCode::OK);

    std::array<uint8_t, kWriteSize> p2{};
    p2.fill(0x9EU);
    LibXR::LinuxBinaryFileFlash<kFlashSize> f_rel(rel_link, kEraseSize, kWriteSize);
    TEST_ASSERT(f_rel.Write(kWriteSize, LibXR::ConstRawData{p2.data(), p2.size()}) ==
                LibXR::ErrorCode::OK);

    struct stat lst{};
    TEST_ASSERT(::lstat(abs_link.c_str(), &lst) == 0 && S_ISLNK(lst.st_mode));
    TEST_ASSERT(::lstat(rel_link.c_str(), &lst) == 0 && S_ISLNK(lst.st_mode));
    const std::vector<uint8_t> disk = ReadRawDiskFile(real_path);
    TEST_ASSERT(disk.size() == kFlashSize);
    TEST_ASSERT(std::memcmp(disk.data(), p1.data(), p1.size()) == 0);
    TEST_ASSERT(std::memcmp(disk.data() + kWriteSize, p2.data(), p2.size()) == 0);
  }

  // 4) 悬空符号链接、目录、尾随 `/` 与 `/.`、`..` 均安全返回 FAILED。
  {
    const std::string dangling = dir + "/dangling.bin";
    TEST_ASSERT(::symlink("missing_target.bin", dangling.c_str()) == 0);
    const std::string regular = dir + "/keep.bin";
    {
      LibXR::LinuxBinaryFileFlash<kFlashSize> seed(regular, kEraseSize, kWriteSize);
      TEST_ASSERT(seed.Erase(0U, kFlashSize) == LibXR::ErrorCode::OK);
    }
    std::array<uint8_t, kWriteSize> payload{};
    payload.fill(0x33U);
    const std::array<std::string, 5> bad_paths = {
        dangling, dir, regular + "/", regular + "/.", dir + "/..",
    };
    for (const auto& p : bad_paths)
    {
      LibXR::LinuxBinaryFileFlash<kFlashSize> bad(p, kEraseSize, kWriteSize);
      TEST_ASSERT(bad.Erase(0U, kFlashSize) == LibXR::ErrorCode::FAILED);
      TEST_ASSERT(bad.Write(0U, LibXR::ConstRawData{payload.data(), payload.size()}) ==
                  LibXR::ErrorCode::FAILED);
    }
    struct stat lst{};
    TEST_ASSERT(::lstat((dir + "/missing_target.bin").c_str(), &lst) != 0 &&
                errno == ENOENT);
  }

  // 5) 构造后 chdir() 不漂移，始终写入原父目录中的目标镜像。
  {
    const std::string dir_a = MakeTempDir("chdir_a");
    const std::string dir_b = MakeTempDir("chdir_b");
    char saved_cwd[PATH_MAX];
    TEST_ASSERT(::getcwd(saved_cwd, sizeof(saved_cwd)) != nullptr);

    TEST_ASSERT(::chdir(dir_a.c_str()) == 0);
    LibXR::LinuxBinaryFileFlash<kFlashSize> rel_flash("rel.bin", kEraseSize, kWriteSize);
    TEST_ASSERT(rel_flash.Erase(0U, kFlashSize) == LibXR::ErrorCode::OK);

    TEST_ASSERT(::chdir(dir_b.c_str()) == 0);
    std::array<uint8_t, kWriteSize> payload{};
    payload.fill(0x83U);
    TEST_ASSERT(
        rel_flash.Write(0U, LibXR::ConstRawData{payload.data(), payload.size()}) ==
        LibXR::ErrorCode::OK);
    TEST_ASSERT(::chdir(saved_cwd) == 0);

    const std::vector<uint8_t> disk_a = ReadRawDiskFile(dir_a + "/rel.bin");
    TEST_ASSERT(disk_a.size() == kFlashSize);
    TEST_ASSERT(std::memcmp(disk_a.data(), payload.data(), payload.size()) == 0);
    struct stat st_b{};
    TEST_ASSERT(::lstat((dir_b + "/rel.bin").c_str(), &st_b) != 0 && errno == ENOENT);
    RemoveTempDir(dir_a);
    RemoveTempDir(dir_b);
  }

  // 6) setgid 目录内保留原属组，不因冗余 fchown
  // 误报错；仅执行+写(0300)父目录可读/写既有镜像。
  {
    const std::string sgid_dir = MakeTempDir("sgid");
    gid_t dir_gid = 0U;
    struct stat d_st{};
    TEST_ASSERT(::stat(sgid_dir.c_str(), &d_st) == 0);
    dir_gid = d_st.st_gid;
    TEST_ASSERT(::chmod(sgid_dir.c_str(), 02755) == 0);

    const std::string sgid_file = sgid_dir + "/sgid.bin";
    LibXR::LinuxBinaryFileFlash<kFlashSize> flash(sgid_file, kEraseSize, kWriteSize);
    TEST_ASSERT(flash.Erase(0U, kFlashSize) == LibXR::ErrorCode::OK);
    std::array<uint8_t, kWriteSize> payload{};
    payload.fill(0x4DU);
    TEST_ASSERT(flash.Write(0U, LibXR::ConstRawData{payload.data(), payload.size()}) ==
                LibXR::ErrorCode::OK);

    struct stat f_st{};
    TEST_ASSERT(::stat(sgid_file.c_str(), &f_st) == 0);
    TEST_ASSERT(f_st.st_gid == dir_gid);

    const std::string xw_dir = MakeTempDir("xw0300");
    const std::string xw_file = xw_dir + "/xw.bin";
    {
      LibXR::LinuxBinaryFileFlash<kFlashSize> seed(xw_file, kEraseSize, kWriteSize);
      TEST_ASSERT(seed.Erase(0U, kFlashSize) == LibXR::ErrorCode::OK);
    }
    TEST_ASSERT(::chmod(xw_dir.c_str(), 0755) == 0);
    if (::geteuid() == 0)
    {
      (void)::chown(xw_dir.c_str(), 65534, 65534);
      (void)::chown(xw_file.c_str(), 65534, 65534);
    }
    TEST_ASSERT(::chmod(xw_file.c_str(), 0600) == 0);
    TEST_ASSERT(::chmod(xw_dir.c_str(), 0300) == 0);

    const pid_t child = ::fork();
    TEST_ASSERT(child >= 0);
    if (child == 0)
    {
      if (::geteuid() == 0)
      {
        (void)::setgroups(0U, nullptr);
        if (::setgid(65534) != 0 || ::setuid(65534) != 0)
        {
          _exit(2);
        }
      }
      LibXR::LinuxBinaryFileFlash<kFlashSize> xw_flash(xw_file, kEraseSize, kWriteSize);
      std::array<uint8_t, kWriteSize> xw_buf{};
      if (xw_flash.Read(0U, LibXR::RawData{xw_buf.data(), xw_buf.size()}) !=
          LibXR::ErrorCode::OK)
      {
        _exit(3);
      }
      for (uint8_t b : xw_buf)
      {
        if (b != 0xFFU)
        {
          _exit(4);
        }
      }
      xw_buf.fill(0x6AU);
      if (xw_flash.Write(0U, LibXR::ConstRawData{xw_buf.data(), xw_buf.size()}) !=
          LibXR::ErrorCode::OK)
      {
        _exit(5);
      }
      _exit(0);
    }
    int status = 0;
    TEST_ASSERT(::waitpid(child, &status, 0) == child);
    TEST_ASSERT(::chmod(xw_dir.c_str(), 0755) == 0);
    TEST_ASSERT(WIFEXITED(status) && WEXITSTATUS(status) == 0);
    RemoveTempDir(xw_dir);
    RemoveTempDir(sgid_dir);
  }

  RemoveTempDir(dir);
}

}  // namespace

void test_linux_flash()
{
  TestNormalPersistenceAndReopen();
  TestFailuresBoundsAndReadOnlyTarget();
  TestPathsSymlinksAndModes();
}
