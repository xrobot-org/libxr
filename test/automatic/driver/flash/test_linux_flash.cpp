/**
 * @file test_linux_flash.cpp
 * @brief LinuxBinaryFileFlash 原子持久化与失败回滚测试 /
 *        LinuxBinaryFileFlash atomic persistence and failure rollback tests.
 */

#include <dirent.h>
#include <grp.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <array>
#include <cerrno>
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

constexpr size_t FLASH_SIZE = 4096U;
constexpr size_t ERASE_SIZE = 512U;
constexpr size_t WRITE_SIZE = 16U;

struct TempDir
{
  std::string path;

  explicit TempDir(const char* suffix)
      : path(std::string("/tmp/libxr_flash_test_") + suffix + "_XXXXXX")
  {
    TEST_ASSERT(::mkdtemp(path.data()) != nullptr);
  }

  ~TempDir()
  {
    if (DIR* dir = ::opendir(path.c_str()))
    {
      while (struct dirent* ent = ::readdir(dir))
      {
        const std::string name(ent->d_name);
        if (name != "." && name != "..")
        {
          (void)::unlink((path + "/" + name).c_str());
        }
      }
      ::closedir(dir);
    }
    (void)::rmdir(path.c_str());
  }
};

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
  while (struct dirent* ent = ::readdir(dir))
  {
    if (std::string(ent->d_name).rfind(".libxr_flash_tmp.", 0) == 0)
    {
      ++count;
    }
  }
  ::closedir(dir);
  return count;
}

void SeedErasedFlash(const std::string& path)
{
  LibXR::LinuxBinaryFileFlash<FLASH_SIZE> seed(path, ERASE_SIZE, WRITE_SIZE);
  TEST_ASSERT(seed.Erase(0U, FLASH_SIZE) == LibXR::ErrorCode::OK);
}

LibXR::ErrorCode WriteFilled(LibXR::Flash& flash, size_t offset, size_t len, uint8_t val)
{
  std::vector<uint8_t> buf(len, val);
  return flash.Write(offset, LibXR::ConstRawData{buf.data(), buf.size()});
}

std::array<uint8_t, FLASH_SIZE> MakeErasedImage()
{
  std::array<uint8_t, FLASH_SIZE> img{};
  img.fill(0xFFU);
  return img;
}

void ExpectImageMatches(LibXR::Flash& flash, const std::string& path,
                        const uint8_t* expected)
{
  std::array<uint8_t, FLASH_SIZE> mem{};
  TEST_ASSERT(flash.Read(0U, LibXR::RawData{mem.data(), mem.size()}) ==
              LibXR::ErrorCode::OK);
  TEST_ASSERT(std::memcmp(mem.data(), expected, FLASH_SIZE) == 0);
  const std::vector<uint8_t> disk = ReadRawDiskFile(path);
  TEST_ASSERT(disk.size() == FLASH_SIZE);
  TEST_ASSERT(std::memcmp(disk.data(), expected, FLASH_SIZE) == 0);
}

void ExpectReadFilled(LibXR::Flash& flash, size_t offset, size_t len, uint8_t val)
{
  std::vector<uint8_t> rd(len, 0U);
  TEST_ASSERT(flash.Read(offset, LibXR::RawData{rd.data(), rd.size()}) ==
              LibXR::ErrorCode::OK);
  for (uint8_t b : rd)
  {
    TEST_ASSERT(b == val);
  }
}

template <typename Fn>
int RunUnprivilegedChild(Fn&& fn)
{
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
    _exit(fn());
  }
  int status = 0;
  TEST_ASSERT(::waitpid(child, &status, 0) == child);
  TEST_ASSERT(WIFEXITED(status));
  return WEXITSTATUS(status);
}

void TestNormalPersistenceAndReopen()
{
  TempDir dir("persist");
  const std::string path = dir.path + "/flash.bin";
  std::array<uint8_t, FLASH_SIZE> expected = MakeErasedImage();

  {
    LibXR::LinuxBinaryFileFlash<FLASH_SIZE> flash(path, ERASE_SIZE, WRITE_SIZE, false,
                                                  true);
    TEST_ASSERT(flash.Erase(0U, FLASH_SIZE) == LibXR::ErrorCode::OK);

    std::array<uint8_t, 64U> block_a{};
    for (size_t i = 0U; i < block_a.size(); ++i)
    {
      block_a[i] = static_cast<uint8_t>(0xA0U ^ i);
    }
    TEST_ASSERT(flash.Write(512U, LibXR::ConstRawData{block_a.data(), block_a.size()}) ==
                LibXR::ErrorCode::OK);
    std::memcpy(expected.data() + 512U, block_a.data(), block_a.size());

    // write_as_one_check 开启时把 0 写回 1 须失败并回滚 / Writing 1 over 0 must fail.
    TEST_ASSERT(WriteFilled(flash, 512U, 16U, 0xFFU) == LibXR::ErrorCode::FAILED);
    ExpectImageMatches(flash, path, expected.data());
    TEST_ASSERT(CountTempArtifacts(dir.path) == 0U);
  }

  {
    LibXR::LinuxBinaryFileFlash<FLASH_SIZE> reopened(path, ERASE_SIZE, WRITE_SIZE, false,
                                                     true);
    ExpectImageMatches(reopened, path, expected.data());
    TEST_ASSERT(reopened.Erase(512U, ERASE_SIZE) == LibXR::ErrorCode::OK);
    std::memset(expected.data() + 512U, 0xFF, ERASE_SIZE);
    ExpectImageMatches(reopened, path, expected.data());
    TEST_ASSERT(CountTempArtifacts(dir.path) == 0U);
  }
}

void TestFailuresBoundsAndReadOnlyTarget()
{
  // 1) 参数边界、未对齐写入与无效父目录拒绝 / Bounds, alignment, and invalid parent.
  {
    TempDir dir("bounds");
    const std::string path = dir.path + "/bounds.bin";
    LibXR::LinuxBinaryFileFlash<FLASH_SIZE> flash(path, ERASE_SIZE, WRITE_SIZE);
    TEST_ASSERT(flash.Erase(0U, FLASH_SIZE) == LibXR::ErrorCode::OK);

    TEST_ASSERT(WriteFilled(flash, std::numeric_limits<size_t>::max() - 8U, WRITE_SIZE,
                            0x5AU) == LibXR::ErrorCode::OUT_OF_RANGE);
    TEST_ASSERT(flash.Erase(std::numeric_limits<size_t>::max() - ERASE_SIZE + 1U,
                            ERASE_SIZE) == LibXR::ErrorCode::OUT_OF_RANGE);
    TEST_ASSERT(flash.Write(0U, LibXR::ConstRawData{nullptr, WRITE_SIZE}) ==
                LibXR::ErrorCode::ARG_ERR);
    TEST_ASSERT(WriteFilled(flash, 1U, WRITE_SIZE, 0x5AU) == LibXR::ErrorCode::FAILED);
    TEST_ASSERT(WriteFilled(flash, 0U, WRITE_SIZE - 1U, 0x5AU) ==
                LibXR::ErrorCode::FAILED);
    std::array<uint8_t, WRITE_SIZE> rbuf{};
    TEST_ASSERT(flash.Read(std::numeric_limits<size_t>::max() - 8U,
                           LibXR::RawData{rbuf.data(), WRITE_SIZE}) ==
                LibXR::ErrorCode::OUT_OF_RANGE);
    TEST_ASSERT(flash.Read(FLASH_SIZE, LibXR::RawData{rbuf.data(), WRITE_SIZE}) ==
                LibXR::ErrorCode::OUT_OF_RANGE);
    TEST_ASSERT(flash.Read(0U, LibXR::RawData{nullptr, WRITE_SIZE}) ==
                LibXR::ErrorCode::ARG_ERR);
    TEST_ASSERT(flash.Read(0U, LibXR::RawData{nullptr, 0U}) == LibXR::ErrorCode::OK);

    const std::array<uint8_t, FLASH_SIZE> all_ff = MakeErasedImage();
    ExpectImageMatches(flash, path, all_ff.data());

    LibXR::LinuxBinaryFileFlash<FLASH_SIZE> bad_flash("/dev/null/flash_bad.bin",
                                                      ERASE_SIZE, WRITE_SIZE);
    TEST_ASSERT(bad_flash.Read(0U, LibXR::RawData{rbuf.data(), rbuf.size()}) ==
                LibXR::ErrorCode::FAILED);
    TEST_ASSERT(WriteFilled(bad_flash, 0U, WRITE_SIZE, 0x5AU) ==
                LibXR::ErrorCode::FAILED);
    TEST_ASSERT(bad_flash.Erase(0U, ERASE_SIZE) == LibXR::ErrorCode::FAILED);
  }

  // 2) RLIMIT_FSIZE 写入中途失败：磁盘与内存均保持回滚前内容且无残留临时文件。
  {
    TempDir dir("rlimit");
    const std::string path = dir.path + "/rlimit.bin";
    std::array<uint8_t, FLASH_SIZE> baseline = MakeErasedImage();
    SeedErasedFlash(path);
    {
      LibXR::LinuxBinaryFileFlash<FLASH_SIZE> seed(path, ERASE_SIZE, WRITE_SIZE);
      TEST_ASSERT(WriteFilled(seed, 0U, 64U, 0x42U) == LibXR::ErrorCode::OK);
      std::memset(baseline.data(), 0x42, 64U);
    }

    LibXR::LinuxBinaryFileFlash<FLASH_SIZE> flash(path, ERASE_SIZE, WRITE_SIZE);
    struct rlimit old_limit{};
    TEST_ASSERT(::getrlimit(RLIMIT_FSIZE, &old_limit) == 0);
    void (*old_sigxfsz)(int) = std::signal(SIGXFSZ, SIG_IGN);
    struct rlimit small_limit = old_limit;
    small_limit.rlim_cur = static_cast<rlim_t>(FLASH_SIZE / 2U);
    TEST_ASSERT(::setrlimit(RLIMIT_FSIZE, &small_limit) == 0);

    const LibXR::ErrorCode w_rc = WriteFilled(flash, 1024U, 64U, 0x12U);
    const LibXR::ErrorCode e_rc = flash.Erase(0U, ERASE_SIZE);
    TEST_ASSERT(::setrlimit(RLIMIT_FSIZE, &old_limit) == 0);
    (void)std::signal(SIGXFSZ, old_sigxfsz);

    TEST_ASSERT(w_rc == LibXR::ErrorCode::FAILED);
    TEST_ASSERT(e_rc == LibXR::ErrorCode::FAILED);
    TEST_ASSERT(CountTempArtifacts(dir.path) == 0U);
    ExpectImageMatches(flash, path, baseline.data());
  }

  // 3) 非特权只读 0444 目标文件拒绝覆写且不残留临时文件（root 下短暂降权测试）。
  {
    TempDir dir("readonly");
    const std::string ro_path = dir.path + "/ro.bin";
    SeedErasedFlash(ro_path);
    TEST_ASSERT(::chmod(dir.path.c_str(), 0777) == 0);
    TEST_ASSERT(::chmod(ro_path.c_str(), 0444) == 0);

    const int rc = RunUnprivilegedChild(
        [&]() -> int
        {
          LibXR::LinuxBinaryFileFlash<FLASH_SIZE> ro_flash(ro_path, ERASE_SIZE,
                                                           WRITE_SIZE);
          return (WriteFilled(ro_flash, 0U, WRITE_SIZE, 0x11U) ==
                  LibXR::ErrorCode::FAILED)
                     ? 0
                     : 1;
        });
    TEST_ASSERT(rc == 0);
    TEST_ASSERT(CountTempArtifacts(dir.path) == 0U);
    TEST_ASSERT(::chmod(ro_path.c_str(), 0644) == 0);
  }
}

void TestPathsSymlinksAndModes()
{
  TempDir dir("paths_modes");

  // 1) 限制性 umask(0077) 下保持既有 0640 权限位。
  {
    const std::string path = dir.path + "/mode.bin";
    SeedErasedFlash(path);
    TEST_ASSERT(::chmod(path.c_str(), 0640) == 0);
    const mode_t old_mask = ::umask(0077);
    LibXR::LinuxBinaryFileFlash<FLASH_SIZE> flash(path, ERASE_SIZE, WRITE_SIZE);
    TEST_ASSERT(WriteFilled(flash, 0U, WRITE_SIZE, 0x2BU) == LibXR::ErrorCode::OK);
    (void)::umask(old_mask);

    struct stat st{};
    TEST_ASSERT(::stat(path.c_str(), &st) == 0);
    TEST_ASSERT((st.st_mode & 07777) == 0640);
  }

  // 2) 接近 NAME_MAX 的 250 字节长文件名读写与擦除。
  {
    const std::string long_path = dir.path + "/" + std::string(250U, 'a');
    LibXR::LinuxBinaryFileFlash<FLASH_SIZE> long_flash(long_path, ERASE_SIZE, WRITE_SIZE);
    TEST_ASSERT(long_flash.Erase(0U, FLASH_SIZE) == LibXR::ErrorCode::OK);
    TEST_ASSERT(WriteFilled(long_flash, 0U, WRITE_SIZE, 0x7DU) == LibXR::ErrorCode::OK);
    ExpectReadFilled(long_flash, 0U, WRITE_SIZE, 0x7DU);
    TEST_ASSERT(CountTempArtifacts(dir.path) == 0U);
  }

  // 3) 指向既有常规文件的绝对/相对符号链接（保持链接不断，更新目标文件）。
  {
    const std::string real_path = dir.path + "/real.bin";
    const std::string abs_link = dir.path + "/abs_link.bin";
    const std::string rel_link = dir.path + "/rel_link.bin";
    SeedErasedFlash(real_path);
    TEST_ASSERT(::symlink(real_path.c_str(), abs_link.c_str()) == 0);
    TEST_ASSERT(::symlink("real.bin", rel_link.c_str()) == 0);

    LibXR::LinuxBinaryFileFlash<FLASH_SIZE> f_abs(abs_link, ERASE_SIZE, WRITE_SIZE);
    TEST_ASSERT(WriteFilled(f_abs, 0U, WRITE_SIZE, 0x5CU) == LibXR::ErrorCode::OK);
    LibXR::LinuxBinaryFileFlash<FLASH_SIZE> f_rel(rel_link, ERASE_SIZE, WRITE_SIZE);
    TEST_ASSERT(WriteFilled(f_rel, WRITE_SIZE, WRITE_SIZE, 0x9EU) ==
                LibXR::ErrorCode::OK);

    struct stat lst{};
    TEST_ASSERT(::lstat(abs_link.c_str(), &lst) == 0 && S_ISLNK(lst.st_mode));
    TEST_ASSERT(::lstat(rel_link.c_str(), &lst) == 0 && S_ISLNK(lst.st_mode));
    std::array<uint8_t, FLASH_SIZE> expected = MakeErasedImage();
    std::memset(expected.data(), 0x5C, WRITE_SIZE);
    std::memset(expected.data() + WRITE_SIZE, 0x9E, WRITE_SIZE);
    ExpectImageMatches(f_rel, real_path, expected.data());
  }

  // 4) 悬空符号链接、目录、尾随 `/` 与 `/.`、`..` 均安全返回 FAILED。
  {
    const std::string dangling = dir.path + "/dangling.bin";
    TEST_ASSERT(::symlink("missing_target.bin", dangling.c_str()) == 0);
    const std::string regular = dir.path + "/keep.bin";
    SeedErasedFlash(regular);
    const std::string bad_paths[] = {
        dangling, dir.path, regular + "/", regular + "/.", dir.path + "/..",
    };
    for (const auto& p : bad_paths)
    {
      LibXR::LinuxBinaryFileFlash<FLASH_SIZE> bad(p, ERASE_SIZE, WRITE_SIZE);
      TEST_ASSERT(bad.Erase(0U, FLASH_SIZE) == LibXR::ErrorCode::FAILED);
      TEST_ASSERT(WriteFilled(bad, 0U, WRITE_SIZE, 0x33U) == LibXR::ErrorCode::FAILED);
    }
    struct stat lst{};
    TEST_ASSERT(::lstat((dir.path + "/missing_target.bin").c_str(), &lst) != 0 &&
                errno == ENOENT);
  }

  // 5) 构造后 chdir() 不漂移，始终写入原父目录中的目标镜像。
  {
    TempDir dir_a("chdir_a");
    TempDir dir_b("chdir_b");
    char saved_cwd[PATH_MAX];
    TEST_ASSERT(::getcwd(saved_cwd, sizeof(saved_cwd)) != nullptr);

    TEST_ASSERT(::chdir(dir_a.path.c_str()) == 0);
    LibXR::LinuxBinaryFileFlash<FLASH_SIZE> rel_flash("rel.bin", ERASE_SIZE, WRITE_SIZE);
    TEST_ASSERT(rel_flash.Erase(0U, FLASH_SIZE) == LibXR::ErrorCode::OK);

    TEST_ASSERT(::chdir(dir_b.path.c_str()) == 0);
    TEST_ASSERT(WriteFilled(rel_flash, 0U, WRITE_SIZE, 0x83U) == LibXR::ErrorCode::OK);
    TEST_ASSERT(::chdir(saved_cwd) == 0);

    std::array<uint8_t, FLASH_SIZE> expected = MakeErasedImage();
    std::memset(expected.data(), 0x83, WRITE_SIZE);
    ExpectImageMatches(rel_flash, dir_a.path + "/rel.bin", expected.data());
    struct stat st_b{};
    TEST_ASSERT(::lstat((dir_b.path + "/rel.bin").c_str(), &st_b) != 0 &&
                errno == ENOENT);
  }

  // 6) setgid 目录保留原属组；仅执行+写(0300)父目录可读/写既有镜像。
  {
    TempDir sgid_dir("sgid");
    struct stat d_st{};
    TEST_ASSERT(::stat(sgid_dir.path.c_str(), &d_st) == 0);
    TEST_ASSERT(::chmod(sgid_dir.path.c_str(), 02755) == 0);

    const std::string sgid_file = sgid_dir.path + "/sgid.bin";
    LibXR::LinuxBinaryFileFlash<FLASH_SIZE> flash(sgid_file, ERASE_SIZE, WRITE_SIZE);
    TEST_ASSERT(flash.Erase(0U, FLASH_SIZE) == LibXR::ErrorCode::OK);
    TEST_ASSERT(WriteFilled(flash, 0U, WRITE_SIZE, 0x4DU) == LibXR::ErrorCode::OK);
    struct stat f_st{};
    TEST_ASSERT(::stat(sgid_file.c_str(), &f_st) == 0);
    TEST_ASSERT(f_st.st_gid == d_st.st_gid);

    TempDir xw_dir("xw0300");
    const std::string xw_file = xw_dir.path + "/xw.bin";
    SeedErasedFlash(xw_file);
    TEST_ASSERT(::chmod(xw_dir.path.c_str(), 0755) == 0);
    if (::geteuid() == 0)
    {
      [[maybe_unused]] const int dir_chown_result =
          ::chown(xw_dir.path.c_str(), 65534, 65534);
      [[maybe_unused]] const int file_chown_result =
          ::chown(xw_file.c_str(), 65534, 65534);
    }
    TEST_ASSERT(::chmod(xw_file.c_str(), 0600) == 0);
    TEST_ASSERT(::chmod(xw_dir.path.c_str(), 0300) == 0);

    const int rc = RunUnprivilegedChild(
        [&]() -> int
        {
          LibXR::LinuxBinaryFileFlash<FLASH_SIZE> xw_flash(xw_file, ERASE_SIZE,
                                                           WRITE_SIZE);
          std::array<uint8_t, WRITE_SIZE> xw_buf{};
          if (xw_flash.Read(0U, LibXR::RawData{xw_buf.data(), xw_buf.size()}) !=
              LibXR::ErrorCode::OK)
          {
            return 3;
          }
          for (uint8_t b : xw_buf)
          {
            if (b != 0xFFU)
            {
              return 4;
            }
          }
          return (WriteFilled(xw_flash, 0U, WRITE_SIZE, 0x6AU) == LibXR::ErrorCode::OK)
                     ? 0
                     : 5;
        });
    TEST_ASSERT(::chmod(xw_dir.path.c_str(), 0755) == 0);
    TEST_ASSERT(rc == 0);
  }
}

}  // namespace

void test_linux_flash()
{
  TestNormalPersistenceAndReopen();
  TestFailuresBoundsAndReadOnlyTarget();
  TestPathsSymlinksAndModes();
}
