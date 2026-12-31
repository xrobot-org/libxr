/**
 * @file linux_database_test_common.hpp
 * @brief 数据库测试辅助代码 / Database test helpers.
 */

#pragma once

#include <sys/mman.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <array>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>
#include <memory>
#include <new>
#include <string>
#include <tuple>
#include <vector>

#include "database.hpp"
#include "libxr_def.hpp"
#include "linux_flash.hpp"
#include "test_assert.hpp"
#include "thread.hpp"
#include "timebase.hpp"

namespace LinuxDatabaseTestCommon
{

using namespace LibXR;

struct DbTempDir
{
  std::string dir;
  std::vector<std::unique_ptr<std::string>> paths;

  DbTempDir()
  {
    const char* base = std::getenv("TMPDIR");
    if (!base || !*base)
    {
      base = "/tmp";
    }
    std::string tmpl = std::string(base) + "/libxr_db_test_XXXXXX";
    char* created = ::mkdtemp(tmpl.data());
    TEST_ASSERT(created != nullptr);
    dir = created;
  }

  ~DbTempDir()
  {
    for (const auto& p : paths)
    {
      ::unlink(p->c_str());
    }
    if (!dir.empty())
    {
      ::rmdir(dir.c_str());
    }
  }

  const char* Path(const char* name)
  {
    paths.push_back(std::make_unique<std::string>(dir + "/" + name));
    return paths.back()->c_str();
  }
};

constexpr size_t XR_DB_FLASH_SIZE = 4096, XR_DB_MIN_ERASE_SIZE = 512,
                 XR_DB_MIN_WRITE_SIZE = 16, XR_DB_BLOCK_SIZE = XR_DB_FLASH_SIZE / 2,
                 XR_DB_CHECKSUM_OFFSET = XR_DB_BLOCK_SIZE - XR_DB_MIN_WRITE_SIZE,
                 XR_DB_RAW_KEYINFO_ALIGNED_SIZE = XR_DB_MIN_WRITE_SIZE * 4,
                 XR_DB_RAW_SENTINEL_KEY_OFFSET = XR_DB_MIN_WRITE_SIZE,
                 XR_DB_RAW_FIRST_KEY_OFFSET =
                     XR_DB_RAW_SENTINEL_KEY_OFFSET + XR_DB_RAW_KEYINFO_ALIGNED_SIZE,
                 XR_DB_RAW_AVAILABLE_FLAG_OFFSET =
                     XR_DB_RAW_FIRST_KEY_OFFSET + XR_DB_MIN_WRITE_SIZE,
                 XR_DB_RAW_UNINIT_FLAG_LAST_BYTE_OFFSET =
                     XR_DB_RAW_FIRST_KEY_OFFSET + XR_DB_MIN_WRITE_SIZE * 3 - 1,
                 XR_DB_RAW_FIRST_KEY_RAW_INFO_OFFSET =
                     XR_DB_RAW_FIRST_KEY_OFFSET + XR_DB_MIN_WRITE_SIZE * 3;
constexpr uint32_t XR_DB_FLASH_HEADER = 0x12345678 + LIBXR_DATABASE_VERSION,
                   XR_DB_CHECKSUM = 0x9abcedf0;
constexpr uint8_t XR_DB_SEQ_CHECKSUM = 0x56;
constexpr int XR_DB_FATAL_KEY_ADD = 97, XR_DB_FATAL_SEQ_READ = 91,
              XR_DB_FATAL_SEQ_WRITE = 92, XR_DB_FATAL_SEQ_ERASE = 93,
              XR_DB_FATAL_RAW_READ = 94, XR_DB_FATAL_RAW_WRITE = 95,
              XR_DB_FATAL_RAW_ERASE = 96;

struct FailingFlashStorage
{
  std::array<uint8_t, XR_DB_FLASH_SIZE> buf_{};
};

class FailingFlash : private FailingFlashStorage, public Flash
{
 public:
  enum class FailOp
  {
    NONE,
    READ,
    WRITE,
    ERASE,
    ABORT
  };
  explicit FailingFlash(size_t min_erase = 512, size_t min_write = 8, size_t seq_sz = 256,
                        bool init_empty = true, size_t area_sz = XR_DB_FLASH_SIZE)
      : Flash(min_erase, min_write, RawData(buf_.data(), area_sz))
  {
    buf_.fill(0xFF);
    if (init_empty)
    {
      const uint32_t empty_key = 0;
      for (size_t base : {size_t{0}, buf_.size() / 2})
      {
        std::memcpy(buf_.data() + base, &XR_DB_FLASH_HEADER, 4);
        std::memcpy(buf_.data() + base + 4, &empty_key, 4);
        buf_[base + seq_sz - 1] = XR_DB_SEQ_CHECKSUM;
      }
    }
  }
  void SetFailOp(FailOp op) { fail_op_ = op; }
  ErrorCode Erase(size_t off, size_t sz) override
  {
    if (fail_op_ == FailOp::ABORT)
    {
      _exit(2);
    }
    if (fail_op_ == FailOp::ERASE)
    {
      return ErrorCode::FAILED;
    }
    TEST_ASSERT(off + sz <= buf_.size());
    std::memset(buf_.data() + off, 0xFF, sz);
    return ErrorCode::OK;
  }
  ErrorCode Write(size_t off, ConstRawData d) override
  {
    if (fail_op_ == FailOp::ABORT)
    {
      _exit(2);
    }
    if (fail_op_ == FailOp::WRITE)
    {
      return ErrorCode::FAILED;
    }
    TEST_ASSERT(off + d.size_ <= buf_.size());
    std::memcpy(buf_.data() + off, d.addr_, d.size_);
    return ErrorCode::OK;
  }
  ErrorCode Read(size_t off, RawData d) override
  {
    if (fail_op_ == FailOp::ABORT)
    {
      _exit(2);
    }
    return (fail_op_ == FailOp::READ) ? ErrorCode::FAILED : Flash::Read(off, d);
  }

 private:
  FailOp fail_op_ = FailOp::NONE;
};

template <typename Func>
void ExpectFatalExit(int exit_code, Func&& func)
{
  pid_t child = fork();
  TEST_ASSERT(child >= 0);
  if (child == 0)
  {
    auto cb = LibXR::Assert::FatalCallback::Create(
        [](bool, int code, const char*, uint32_t) { _exit(code); }, exit_code);
    LibXR::Assert::RegisterFatalErrorCallback(cb);
    func();
    _exit(0);
  }
  int st = 0;
  TEST_ASSERT(waitpid(child, &st, 0) == child && WIFEXITED(st) &&
              WEXITSTATUS(st) == exit_code);
}

[[nodiscard]] inline uint32_t ReadLe32(const std::vector<uint8_t>& b, size_t off)
{
  return uint32_t(b[off]) | (uint32_t(b[off + 1]) << 8) | (uint32_t(b[off + 2]) << 16) |
         (uint32_t(b[off + 3]) << 24);
}

inline void WriteLe32(std::vector<uint8_t>& b, size_t off, uint32_t v)
{
  for (size_t i = 0; i < 4; ++i)
  {
    b[off + i] = static_cast<uint8_t>((v >> (i * 8)) & 0xFF);
  }
}

[[nodiscard]] inline std::vector<uint8_t> ReadAllBytes(const char* path)
{
  std::ifstream f(path, std::ios::binary);
  std::vector<uint8_t> bytes(XR_DB_FLASH_SIZE, 0);
  TEST_ASSERT(static_cast<bool>(f));
  f.read(reinterpret_cast<char*>(bytes.data()),
         static_cast<std::streamsize>(bytes.size()));
  TEST_ASSERT(f.gcount() == static_cast<std::streamsize>(bytes.size()));
  return bytes;
}

inline void WriteAllBytes(const char* path, const std::vector<uint8_t>& bytes)
{
  std::ofstream f(path, std::ios::binary | std::ios::trunc);
  TEST_ASSERT(static_cast<bool>(f));
  f.write(reinterpret_cast<const char*>(bytes.data()),
          static_cast<std::streamsize>(bytes.size()));
  TEST_ASSERT(static_cast<bool>(f));
}

[[nodiscard]] inline uint32_t ReopenDatabaseValue(const char* path, uint32_t def_val,
                                                  const char* key_name = "key",
                                                  bool sequential = false)
{
  if (sequential)
  {
    LinuxBinaryFileFlash<XR_DB_FLASH_SIZE> flash(path, 512, 8, true, true);
    DatabaseRawSequential db(flash);
    return DatabaseRawSequential::Key<uint32_t>(db, key_name, def_val).data_;
  }
  LinuxBinaryFileFlash<XR_DB_FLASH_SIZE> flash(path, XR_DB_MIN_ERASE_SIZE,
                                               XR_DB_MIN_WRITE_SIZE, false, true);
  DatabaseRaw<16> db(flash, 5);
  return DatabaseRaw<16>::Key<uint32_t>(db, key_name, def_val).data_;
}

template <typename DbType>
void RunFourKeyChurnSmoke(DbType& db, bool check_timebase)
{
  std::array<uint32_t, 1> d1{1};
  std::array<uint32_t, 2> d2{11, 22};
  std::array<uint32_t, 3> d3{111, 222, 333};
  std::array<uint32_t, 4> d4{1111, 2222, 3333, 4444};
  typename DbType::template Key<std::array<uint32_t, 1>> k1(db, "key1", d1);
  typename DbType::template Key<std::array<uint32_t, 2>> k2(db, "key2", d2);
  typename DbType::template Key<std::array<uint32_t, 3>> k3(db, "key3", d3);
  typename DbType::template Key<std::array<uint32_t, 4>> k4(db, "key4", d4);
  auto verify = [&]()
  {
    k1.Load();
    k2.Load();
    k3.Load();
    k4.Load();
    TEST_ASSERT(k1.data_ == d1 && k2.data_ == d2 && k3.data_ == d3 && k4.data_ == d4);
  };
  d4[1] = 1234567;
  k1 = d1;
  k2 = d2;
  k3 = d3;
  k4 = d4;
  verify();
  for (int i = 0; i < 1000; i++)
  {
    auto churn = [](auto& arr, auto& key)
    {
      for (uint32_t j = 0; j < Thread::GetTime() % 100; j++)
      {
        arr[0] = Thread::GetTime() + j;
        key = arr;
      }
    };
    churn(d1, k1);
    churn(d2, k2);
    churn(d3, k3);
    churn(d4, k4);
    if (check_timebase)
    {
      for (uint32_t j = 0; j < Thread::GetTime() % 100; j++)
      {
        d2 = {static_cast<uint32_t>(LibXR::Timebase::GetMicroseconds()),
              static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds())};
        k2 = d2;
        k2.Load();
        TEST_ASSERT(k2.data_ == d2);
      }
    }
    verify();
  }
}

template <typename DbType>
void CheckKeyNameBoundaries(DbType& db, const char* utf8_name, size_t huge_shift,
                            uint32_t max_init, uint32_t max_upd, uint32_t utf_init,
                            uint32_t utf_upd)
{
  const std::string max_name(DbType::MAX_KEY_NAME_LENGTH, 'k'),
      too_long(DbType::MAX_KEY_NAME_LENGTH + 1U, 'x');
  typename DbType::template Key<uint32_t> k_max(db, max_name.c_str(), max_init),
      k_utf8(db, utf8_name, utf_init);
  TEST_ASSERT(k_max.Set(max_upd) == ErrorCode::OK &&
              k_utf8.Set(utf_upd) == ErrorCode::OK);

  uint32_t dummy = 0U;
  Database::KeyBase bad(too_long.c_str(), RawData(dummy)),
      null_zero("null_zero", RawData(nullptr, 0U)),
      huge("huge", RawData(&dummy, (1ULL << huge_shift)));
  TEST_ASSERT(db.Get(bad) == ErrorCode::NOT_FOUND && db.Add(bad) == ErrorCode::ARG_ERR &&
              db.Set(bad, RawData(dummy)) == ErrorCode::ARG_ERR);
  for (Database::KeyBase k : {Database::KeyBase(nullptr, RawData(dummy)),
                              Database::KeyBase("null_bad", RawData(nullptr, 4U))})
  {
    TEST_ASSERT(db.Get(k) == ErrorCode::ARG_ERR && db.Add(k) == ErrorCode::ARG_ERR &&
                db.Set(k, k.raw_data_) == ErrorCode::ARG_ERR);
  }
  TEST_ASSERT(db.Add(null_zero) == ErrorCode::OK &&
              db.Set(null_zero, RawData(nullptr, 0U)) == ErrorCode::OK &&
              db.Get(null_zero) == ErrorCode::OK && db.Add(huge) == ErrorCode::ARG_ERR &&
              db.Set(huge, RawData(&dummy, (1ULL << huge_shift))) == ErrorCode::ARG_ERR &&
              k_max.Load() == ErrorCode::OK && k_max.data_ == max_upd);
}

struct PowerCutShared
{
  std::array<uint8_t, XR_DB_FLASH_SIZE> image{}, unreadable{};
  size_t ops = 0, budget = std::numeric_limits<size_t>::max(), violations = 0;
  bool torn = false, cut_unread = false;
  int torn_rounds = 0, step = -1;
};

class PowerCutFlash : public Flash
{
 public:
  PowerCutFlash(PowerCutShared& s, size_t min_erase, size_t min_write)
      : Flash(min_erase, min_write, RawData(s.image.data(), s.image.size())), s_(s)
  {
  }
  ErrorCode Erase(size_t off, size_t sz) override
  {
    TEST_ASSERT(off % MinEraseSize() == 0 && sz % MinEraseSize() == 0 &&
                off + sz <= s_.image.size());
    for (size_t p = off; p < off + sz; p += MinEraseSize())
    {
      if (s_.ops == s_.budget)
      {
        if (s_.cut_unread)
        {
          std::memset(s_.unreadable.data() + p, 1, MinEraseSize());
        }
        if (s_.torn && s_.torn_rounds > 0)
        {
          uint32_t st = static_cast<uint32_t>(s_.ops * 2654435761U) | 1U;
          for (size_t i = 0; i < MinEraseSize(); ++i)
          {
            uint8_t mask = 0xFF;
            for (int r = 0; r < s_.torn_rounds; ++r)
            {
              st = st * 1664525U + 1013904223U;
              mask &= uint8_t(st >> 16);
            }
            s_.image[p + i] |= mask;
          }
        }
        _exit(0);
      }
      std::memset(s_.image.data() + p, 0xFF, MinEraseSize());
      std::memset(s_.unreadable.data() + p, 0, MinEraseSize());
      s_.ops++;
    }
    return ErrorCode::OK;
  }
  ErrorCode Read(size_t off, RawData d) override
  {
    TEST_ASSERT(off + d.size_ <= s_.image.size());
    auto* dst = static_cast<uint8_t*>(d.addr_);
    for (size_t i = 0; i < d.size_; ++i)
    {
      dst[i] = s_.unreadable[off + i] ? 0 : s_.image[off + i];
    }
    return ErrorCode::OK;
  }
  ErrorCode Write(size_t off, ConstRawData d) override
  {
    const size_t unit = MinWriteSize();
    TEST_ASSERT(off % unit == 0 && d.size_ % unit == 0 &&
                off + d.size_ <= s_.image.size());
    const auto* src = static_cast<const uint8_t*>(d.addr_);
    for (size_t i = 0; i < d.size_; i += unit)
    {
      uint8_t* dst = s_.image.data() + off + i;
      if (s_.unreadable[off + i] != 0)
      {
        return ErrorCode::CHECK_ERR;
      }
      if (std::memcmp(dst, src + i, unit) == 0)
      {
        continue;
      }
      if (s_.ops == s_.budget)
      {
        if (s_.cut_unread)
        {
          std::memset(s_.unreadable.data() + off + i, 1, unit);
        }
        if (s_.torn || s_.cut_unread)
        {
          for (size_t j = 0; j < unit; ++j)
          {
            dst[j] &=
                static_cast<uint8_t>(src[i + j] | (((s_.ops * 131) + (j * 29)) ^ 0x5A));
          }
        }
        _exit(0);
      }
      for (size_t j = 0; j < unit; ++j)
      {
        if (dst[j] != 0xFF)
        {
          s_.violations++;
          break;
        }
      }
      std::memcpy(dst, src + i, unit);
      s_.ops++;
    }
    return ErrorCode::OK;
  }

 private:
  PowerCutShared& s_;
};

struct PowerCutBlob
{
  uint8_t bytes[13];
  bool operator==(const PowerCutBlob&) const = default;
};

template <typename OpenDatabase>
void RunPowerCutCases(OpenDatabase open, size_t min_erase, size_t min_write, int steps,
                      int torn_rounds, int reopen_every = 0)
{
  constexpr uint32_t MISS_A = 0x5A5A5A5AU;
  constexpr uint64_t MISS_C = 0x5A5A5A5A5A5A5A5AULL;
  PowerCutBlob miss_b{};
  std::memset(miss_b.bytes, 0x5A, 13);
  auto pc_a = [](uint32_t n) { return 0xA0000000U + n; };
  auto pc_b = [](uint32_t n)
  {
    PowerCutBlob b{};
    for (size_t i = 0; i < 13; ++i)
    {
      b.bytes[i] = uint8_t((n * 7) + i);
    }
    return b;
  };
  auto pc_c = [](uint32_t n) { return 0xC000000000000000ULL + (uint64_t{n} * 3); };

  void* mem = mmap(nullptr, sizeof(PowerCutShared), PROT_READ | PROT_WRITE,
                   MAP_SHARED | MAP_ANONYMOUS, -1, 0);
  TEST_ASSERT(mem != MAP_FAILED);
  auto* shared = new (mem) PowerCutShared();
  size_t cuts = 0;
  bool finished = false;
  for (size_t budget = 0; !finished; ++budget)
  {
    for (int mode : {0, 1, 2})
    {
      shared->image.fill(0xFF);
      shared->unreadable.fill(0);
      shared->ops = 0;
      shared->budget = budget;
      shared->torn = mode == 1;
      shared->cut_unread = mode == 2;
      shared->torn_rounds = torn_rounds;
      shared->violations = 0;
      shared->step = -1;

      pid_t child = fork();
      TEST_ASSERT(child >= 0);
      if (child == 0)
      {
        PowerCutFlash flash(*shared, min_erase, min_write);
        shared->step = 0;
        auto db = open(flash);
        struct Keys
        {
          Database::Key<uint32_t> a;
          Database::Key<PowerCutBlob> b;
          Database::Key<uint64_t> c;
          Keys(Database& d, int& st, bool init, uint32_t va, PowerCutBlob vb, uint64_t vc)
              : a((init ? (st = 1) : st, d), "a", va),
                b((init ? (st = 2) : st, d), "blob-thirteen", vb),
                c((init ? (st = 3) : st, d), "c", vc)
          {
          }
        };
        auto k =
            std::make_unique<Keys>(*db, shared->step, true, pc_a(0), pc_b(0), pc_c(0));
        for (int step = 4; step < steps; ++step)
        {
          shared->step = step;
          if (reopen_every > 0 && step > 4 && ((step - 4) % reopen_every == 0))
          {
            k.reset();
            db = open(flash);
            k = std::make_unique<Keys>(*db, shared->step, false, pc_a(0), pc_b(0),
                                       pc_c(0));
          }
          const auto n = static_cast<uint32_t>((step - 1) / 3);
          const int mod = (step - 1) % 3;
          TEST_ASSERT((mod == 0 ? k->a.Set(pc_a(n))
                                : (mod == 1 ? k->b.Set(pc_b(n)) : k->c.Set(pc_c(n)))) ==
                      ErrorCode::OK);
        }
        _exit(3);
      }
      int status = 0;
      TEST_ASSERT(waitpid(child, &status, 0) == child && WIFEXITED(status));
      if (WEXITSTATUS(status) == 3)
      {
        finished = true;
        break;
      }
      TEST_ASSERT(WEXITSTATUS(status) == 0 && shared->violations == 0);
      cuts++;

      auto vals_after = [&](int s)
      {
        uint32_t a = MISS_A;
        PowerCutBlob b = miss_b;
        uint64_t c = MISS_C;
        for (int i = 1; i < s; ++i)
        {
          const auto n = uint32_t((i - 1) / 3);
          const int m = (i - 1) % 3;
          if (m == 0)
            a = pc_a(n);
          else if (m == 1)
            b = pc_b(n);
          else
            c = pc_c(n);
        }
        return std::tuple{a, b, c};
      };
      const auto [ba, bb, bc] = vals_after(shared->step);
      const auto [aa, ab, ac] = vals_after(shared->step + 1);
      shared->budget = std::numeric_limits<size_t>::max();
      for (int pass = 0; pass < 2; ++pass)
      {
        PowerCutFlash flash(*shared, min_erase, min_write);
        auto db = open(flash);
        Database::Key<uint32_t> a(*db, "a", MISS_A);
        Database::Key<PowerCutBlob> b(*db, "blob-thirteen", miss_b);
        Database::Key<uint64_t> c(*db, "c", MISS_C);
        if (pass == 0)
        {
          TEST_ASSERT(
              (a.data_ == ba || a.data_ == aa) && (b.data_ == bb || b.data_ == ab) &&
              (c.data_ == bc || c.data_ == ac) && a.Set(0x12345678U) == ErrorCode::OK &&
              b.Set(pc_b(1000)) == ErrorCode::OK &&
              c.Set(0x1122334455667788ULL) == ErrorCode::OK);
        }
        else
        {
          TEST_ASSERT(a.data_ == 0x12345678U && b.data_ == pc_b(1000) &&
                      c.data_ == 0x1122334455667788ULL);
        }
      }
      TEST_ASSERT(shared->violations == 0);
    }
  }
  TEST_ASSERT(cuts > 100);
  munmap(shared, sizeof(PowerCutShared));
}

}  // namespace LinuxDatabaseTestCommon
