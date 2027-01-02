/**
 * @file test_linux_flash.cpp
 * @brief LinuxBinaryFileFlash atomic persistence and failure rollback tests.
 */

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
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

#include "linux_flash.hpp"
#include "test_assert.hpp"

namespace
{
constexpr size_t FLASH_SIZE = 4096U, ERASE_SIZE = 512U, WRITE_SIZE = 16U;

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
    std::error_code ec;
    std::filesystem::remove_all(path, ec);
  }
};

std::vector<uint8_t> ReadRawDiskFile(const std::string& path)
{
  std::ifstream file(path, std::ios::binary | std::ios::ate);
  TEST_ASSERT(file.is_open() && file.tellg() >= 0);
  std::vector<uint8_t> buf(static_cast<size_t>(file.tellg()));
  file.seekg(0, std::ios::beg);
  TEST_ASSERT(buf.empty() || file.read(reinterpret_cast<char*>(buf.data()),
                                       static_cast<std::streamsize>(buf.size()))
                                 .good());
  return buf;
}

size_t CountTempArtifacts(const std::string& dir_path)
{
  size_t count = 0U;
  for (const auto& e : std::filesystem::directory_iterator(dir_path))
  {
    count += (e.path().filename().string().rfind(".libxr_flash_tmp.", 0) == 0) ? 1U : 0U;
  }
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
                  LibXR::ErrorCode::OK &&
              std::memcmp(mem.data(), expected, FLASH_SIZE) == 0);
  const std::vector<uint8_t> disk = ReadRawDiskFile(path);
  TEST_ASSERT(disk.size() == FLASH_SIZE &&
              std::memcmp(disk.data(), expected, FLASH_SIZE) == 0);
}

void ExpectReadFilled(LibXR::Flash& flash, size_t offset, size_t len, uint8_t val)
{
  std::vector<uint8_t> rd(len, 0U);
  TEST_ASSERT(flash.Read(offset, LibXR::RawData{rd.data(), rd.size()}) ==
              LibXR::ErrorCode::OK);
  TEST_ASSERT(rd == std::vector<uint8_t>(len, val));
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
  TEST_ASSERT(::waitpid(child, &status, 0) == child && WIFEXITED(status));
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
    std::array<uint8_t, 64U> block_a{};
    for (size_t i = 0U; i < 64U; ++i)
    {
      block_a[i] = static_cast<uint8_t>(0xA0U ^ i);
    }
    TEST_ASSERT(flash.Erase(0U, FLASH_SIZE) == LibXR::ErrorCode::OK &&
                flash.Write(512U, LibXR::ConstRawData{block_a.data(), 64U}) ==
                    LibXR::ErrorCode::OK);
    std::memcpy(expected.data() + 512U, block_a.data(), 64U);
    TEST_ASSERT(WriteFilled(flash, 512U, 16U, 0xFFU) == LibXR::ErrorCode::FAILED);
    ExpectImageMatches(flash, path, expected.data());
    TEST_ASSERT(CountTempArtifacts(dir.path) == 0U);
  }
  LibXR::LinuxBinaryFileFlash<FLASH_SIZE> reopened(path, ERASE_SIZE, WRITE_SIZE, false,
                                                   true);
  ExpectImageMatches(reopened, path, expected.data());
  TEST_ASSERT(reopened.Erase(512U, ERASE_SIZE) == LibXR::ErrorCode::OK);
  std::memset(expected.data() + 512U, 0xFF, ERASE_SIZE);
  ExpectImageMatches(reopened, path, expected.data());
  TEST_ASSERT(CountTempArtifacts(dir.path) == 0U);
}

void TestFailuresBoundsAndReadOnlyTarget()
{
  std::array<uint8_t, WRITE_SIZE> rbuf{};
  {
    TempDir dir("bounds");
    const std::string path = dir.path + "/bounds.bin";
    LibXR::LinuxBinaryFileFlash<FLASH_SIZE> flash(path, ERASE_SIZE, WRITE_SIZE);
    const size_t max_sz = std::numeric_limits<size_t>::max();
    TEST_ASSERT(flash.Erase(0U, FLASH_SIZE) == LibXR::ErrorCode::OK &&
                WriteFilled(flash, max_sz - 8U, WRITE_SIZE, 0x5AU) ==
                    LibXR::ErrorCode::OUT_OF_RANGE &&
                flash.Erase(max_sz - ERASE_SIZE + 1U, ERASE_SIZE) ==
                    LibXR::ErrorCode::OUT_OF_RANGE &&
                flash.Write(0U, LibXR::ConstRawData{nullptr, WRITE_SIZE}) ==
                    LibXR::ErrorCode::ARG_ERR &&
                WriteFilled(flash, 1U, WRITE_SIZE, 0x5AU) == LibXR::ErrorCode::FAILED &&
                WriteFilled(flash, 0U, WRITE_SIZE - 1U, 0x5AU) ==
                    LibXR::ErrorCode::FAILED &&
                flash.Read(max_sz - 8U, LibXR::RawData{rbuf.data(), WRITE_SIZE}) ==
                    LibXR::ErrorCode::OUT_OF_RANGE &&
                flash.Read(FLASH_SIZE, LibXR::RawData{rbuf.data(), WRITE_SIZE}) ==
                    LibXR::ErrorCode::OUT_OF_RANGE &&
                flash.Read(0U, LibXR::RawData{nullptr, WRITE_SIZE}) ==
                    LibXR::ErrorCode::ARG_ERR &&
                flash.Read(0U, LibXR::RawData{nullptr, 0U}) == LibXR::ErrorCode::OK);
    ExpectImageMatches(flash, path, MakeErasedImage().data());
    LibXR::LinuxBinaryFileFlash<FLASH_SIZE> bad("/dev/null/flash_bad.bin", ERASE_SIZE,
                                                WRITE_SIZE);
    TEST_ASSERT(bad.Read(0U, LibXR::RawData{rbuf.data(), rbuf.size()}) ==
                    LibXR::ErrorCode::FAILED &&
                WriteFilled(bad, 0U, WRITE_SIZE, 0x5AU) == LibXR::ErrorCode::FAILED &&
                bad.Erase(0U, ERASE_SIZE) == LibXR::ErrorCode::FAILED);
  }
  {
    TempDir dir("rlimit");
    const std::string path = dir.path + "/rlimit.bin";
    std::array<uint8_t, FLASH_SIZE> base = MakeErasedImage();
    SeedErasedFlash(path);
    {
      LibXR::LinuxBinaryFileFlash<FLASH_SIZE> seed(path, ERASE_SIZE, WRITE_SIZE);
      TEST_ASSERT(WriteFilled(seed, 0U, 64U, 0x42U) == LibXR::ErrorCode::OK);
    }
    std::memset(base.data(), 0x42, 64U);
    LibXR::LinuxBinaryFileFlash<FLASH_SIZE> flash(path, ERASE_SIZE, WRITE_SIZE);
    struct rlimit old_lim{}, small_lim{};
    TEST_ASSERT(::getrlimit(RLIMIT_FSIZE, &old_lim) == 0);
    auto* old_sig = std::signal(SIGXFSZ, SIG_IGN);
    small_lim = old_lim;
    small_lim.rlim_cur = static_cast<rlim_t>(FLASH_SIZE / 2U);
    TEST_ASSERT(::setrlimit(RLIMIT_FSIZE, &small_lim) == 0);
    const auto w_rc = WriteFilled(flash, 1024U, 64U, 0x12U),
               e_rc = flash.Erase(0U, ERASE_SIZE);
    TEST_ASSERT(::setrlimit(RLIMIT_FSIZE, &old_lim) == 0);
    (void)std::signal(SIGXFSZ, old_sig);
    TEST_ASSERT(w_rc == LibXR::ErrorCode::FAILED && e_rc == LibXR::ErrorCode::FAILED &&
                CountTempArtifacts(dir.path) == 0U);
    ExpectImageMatches(flash, path, base.data());
  }
  {
    TempDir dir("readonly");
    const std::string ro_path = dir.path + "/ro.bin";
    SeedErasedFlash(ro_path);
    TEST_ASSERT(::chmod(dir.path.c_str(), 0777) == 0 &&
                ::chmod(ro_path.c_str(), 0444) == 0);
    const int rc = RunUnprivilegedChild(
        [&]() -> int
        {
          LibXR::LinuxBinaryFileFlash<FLASH_SIZE> f(ro_path, ERASE_SIZE, WRITE_SIZE);
          return WriteFilled(f, 0U, WRITE_SIZE, 0x11U) == LibXR::ErrorCode::FAILED ? 0
                                                                                   : 1;
        });
    TEST_ASSERT(rc == 0 && CountTempArtifacts(dir.path) == 0U &&
                ::chmod(ro_path.c_str(), 0644) == 0);
  }
}

void TestPathsSymlinksAndModes()
{
  TempDir dir("paths_modes");
  {
    const std::string path = dir.path + "/mode.bin";
    SeedErasedFlash(path);
    TEST_ASSERT(::chmod(path.c_str(), 0640) == 0);
    const mode_t old_mask = ::umask(0077);
    LibXR::LinuxBinaryFileFlash<FLASH_SIZE> flash(path, ERASE_SIZE, WRITE_SIZE);
    TEST_ASSERT(WriteFilled(flash, 0U, WRITE_SIZE, 0x2BU) == LibXR::ErrorCode::OK);
    (void)::umask(old_mask);
    struct stat st{};
    TEST_ASSERT(::stat(path.c_str(), &st) == 0 && (st.st_mode & 07777) == 0640);
  }
  {
    const std::string long_path = dir.path + "/" + std::string(250U, 'a');
    LibXR::LinuxBinaryFileFlash<FLASH_SIZE> f(long_path, ERASE_SIZE, WRITE_SIZE);
    TEST_ASSERT(f.Erase(0U, FLASH_SIZE) == LibXR::ErrorCode::OK &&
                WriteFilled(f, 0U, WRITE_SIZE, 0x7DU) == LibXR::ErrorCode::OK);
    ExpectReadFilled(f, 0U, WRITE_SIZE, 0x7DU);
    TEST_ASSERT(CountTempArtifacts(dir.path) == 0U);
  }
  {
    const std::string real = dir.path + "/real.bin", al = dir.path + "/abs_link.bin",
                      rl = dir.path + "/rel_link.bin";
    SeedErasedFlash(real);
    TEST_ASSERT(::symlink(real.c_str(), al.c_str()) == 0 &&
                ::symlink("real.bin", rl.c_str()) == 0);
    LibXR::LinuxBinaryFileFlash<FLASH_SIZE> fa(al, ERASE_SIZE, WRITE_SIZE);
    TEST_ASSERT(WriteFilled(fa, 0U, WRITE_SIZE, 0x5CU) == LibXR::ErrorCode::OK);
    LibXR::LinuxBinaryFileFlash<FLASH_SIZE> fr(rl, ERASE_SIZE, WRITE_SIZE);
    struct stat lst{};
    TEST_ASSERT(WriteFilled(fr, WRITE_SIZE, WRITE_SIZE, 0x9EU) == LibXR::ErrorCode::OK &&
                ::lstat(al.c_str(), &lst) == 0 && S_ISLNK(lst.st_mode) &&
                ::lstat(rl.c_str(), &lst) == 0 && S_ISLNK(lst.st_mode));
    auto exp = MakeErasedImage();
    std::memset(exp.data(), 0x5C, WRITE_SIZE);
    std::memset(exp.data() + WRITE_SIZE, 0x9E, WRITE_SIZE);
    ExpectImageMatches(fr, real, exp.data());
  }
  {
    const std::string dang = dir.path + "/dangling.bin", reg = dir.path + "/keep.bin";
    TEST_ASSERT(::symlink("missing_target.bin", dang.c_str()) == 0);
    SeedErasedFlash(reg);
    for (const std::string& p : {dang, dir.path, reg + "/", reg + "/.", dir.path + "/.."})
    {
      LibXR::LinuxBinaryFileFlash<FLASH_SIZE> bad(p, ERASE_SIZE, WRITE_SIZE);
      TEST_ASSERT(bad.Erase(0U, FLASH_SIZE) == LibXR::ErrorCode::FAILED &&
                  WriteFilled(bad, 0U, WRITE_SIZE, 0x33U) == LibXR::ErrorCode::FAILED);
    }
    struct stat lst{};
    TEST_ASSERT(::lstat((dir.path + "/missing_target.bin").c_str(), &lst) != 0 &&
                errno == ENOENT);
  }
  {
    TempDir dir_a("chdir_a"), dir_b("chdir_b");
    char saved_cwd[PATH_MAX];
    TEST_ASSERT(::getcwd(saved_cwd, sizeof(saved_cwd)) != nullptr &&
                ::chdir(dir_a.path.c_str()) == 0);
    LibXR::LinuxBinaryFileFlash<FLASH_SIZE> rel_f("rel.bin", ERASE_SIZE, WRITE_SIZE);
    TEST_ASSERT(rel_f.Erase(0U, FLASH_SIZE) == LibXR::ErrorCode::OK &&
                ::chdir(dir_b.path.c_str()) == 0 &&
                WriteFilled(rel_f, 0U, WRITE_SIZE, 0x83U) == LibXR::ErrorCode::OK &&
                ::chdir(saved_cwd) == 0);
    auto exp = MakeErasedImage();
    std::memset(exp.data(), 0x83, WRITE_SIZE);
    ExpectImageMatches(rel_f, dir_a.path + "/rel.bin", exp.data());
    struct stat st_b{};
    TEST_ASSERT(::lstat((dir_b.path + "/rel.bin").c_str(), &st_b) != 0 &&
                errno == ENOENT);
  }
  {
    TempDir sgid_dir("sgid"), xw_dir("xw0300");
    struct stat d_st{}, f_st{};
    const std::string sgid_file = sgid_dir.path + "/sgid.bin",
                      xw_file = xw_dir.path + "/xw.bin";
    TEST_ASSERT(::stat(sgid_dir.path.c_str(), &d_st) == 0 &&
                ::chmod(sgid_dir.path.c_str(), 02755) == 0);
    LibXR::LinuxBinaryFileFlash<FLASH_SIZE> flash(sgid_file, ERASE_SIZE, WRITE_SIZE);
    TEST_ASSERT(flash.Erase(0U, FLASH_SIZE) == LibXR::ErrorCode::OK &&
                WriteFilled(flash, 0U, WRITE_SIZE, 0x4DU) == LibXR::ErrorCode::OK &&
                ::stat(sgid_file.c_str(), &f_st) == 0 && f_st.st_gid == d_st.st_gid);

    SeedErasedFlash(xw_file);
    TEST_ASSERT(::chmod(xw_dir.path.c_str(), 0755) == 0);
    if (::geteuid() == 0)
    {
      [[maybe_unused]] const int dc = ::chown(xw_dir.path.c_str(), 65534, 65534),
                                 fc = ::chown(xw_file.c_str(), 65534, 65534);
    }
    TEST_ASSERT(::chmod(xw_file.c_str(), 0600) == 0 &&
                ::chmod(xw_dir.path.c_str(), 0300) == 0);
    const int rc = RunUnprivilegedChild(
        [&]() -> int
        {
          LibXR::LinuxBinaryFileFlash<FLASH_SIZE> xf(xw_file, ERASE_SIZE, WRITE_SIZE);
          std::array<uint8_t, WRITE_SIZE> xb{};
          if (xf.Read(0U, LibXR::RawData{xb.data(), WRITE_SIZE}) != LibXR::ErrorCode::OK)
            return 3;
          for (uint8_t b : xb)
            if (b != 0xFFU) return 4;
          return WriteFilled(xf, 0U, WRITE_SIZE, 0x6AU) == LibXR::ErrorCode::OK ? 0 : 5;
        });
    TEST_ASSERT(::chmod(xw_dir.path.c_str(), 0755) == 0 && rc == 0);
  }
}

}  // namespace

void test_linux_flash()
{
  TestNormalPersistenceAndReopen();
  TestFailuresBoundsAndReadOnlyTarget();
  TestPathsSymlinksAndModes();
}
