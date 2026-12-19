/**
 * @file test_linux_database_sequential.cpp
 * @brief DatabaseRawSequential 读写测试 / DatabaseRawSequential read and write tests.
 *
 * 检查多键反复更新和重新打开后的值，确认 Flash 读、写、擦除失败会终止操作，并在每一次
 * Flash 操作处掉电后检查值。
 * Check repeated key updates, persisted values, fatal handling of Flash read, write and
 * erase failures, and the values after a power cut at every Flash operation.
 */

#include <memory>
#include <string>

#include "middleware/database/linux_database_test_common.hpp"
#include "test_assert.hpp"
#include "thread.hpp"
#include "timebase.hpp"

namespace
{

using namespace LinuxDatabaseTestCommon;

void TestLinuxDatabaseSequentialSmoke()
{
  // 反复更新四个键并重新读取，检查写入一个键不会改变其他键的内容。
  // Repeatedly update and reload four keys; writing one must not change the others.
  constexpr size_t FLASH_SIZE = XR_DB_FLASH_SIZE;

  LinuxBinaryFileFlash<FLASH_SIZE> test_flash("/tmp/flash_test.bin", 512, 8, true, true);
  DatabaseRawSequential test_db(test_flash);

  std::array<uint32_t, 1> data_k1 = {1};
  std::array<uint32_t, 2> data_k2 = {11, 22};
  std::array<uint32_t, 3> data_k3 = {111, 222, 333};
  std::array<uint32_t, 4> data_k4 = {1111, 2222, 3333, 4444};

  DatabaseRawSequential::Key k1(test_db, "key1", data_k1);
  DatabaseRawSequential::Key k2(test_db, "key2", data_k2);
  DatabaseRawSequential::Key k3(test_db, "key3", data_k3);
  DatabaseRawSequential::Key k4(test_db, "key4", data_k4);

  for (int i = 0; i < 1000; i++)
  {
    k1 = data_k1;
    k2 = data_k2;
    k3 = data_k3;
    k4 = data_k4;

    k1.Load();
    k2.Load();
    k3.Load();
    k4.Load();

    TEST_ASSERT(std::memcmp(data_k1.data(), k1.data_.data(), sizeof(data_k1)) == 0);
    TEST_ASSERT(std::memcmp(data_k2.data(), k2.data_.data(), sizeof(data_k2)) == 0);
    TEST_ASSERT(std::memcmp(data_k3.data(), k3.data_.data(), sizeof(data_k3)) == 0);
    TEST_ASSERT(std::memcmp(data_k4.data(), k4.data_.data(), sizeof(data_k4)) == 0);

    for (int j = 0; j < Thread::GetTime() % 100; j++)
    {
      data_k4[1] = Thread::GetTime() + j;
      k4 = data_k4;
      k4.Load();
      TEST_ASSERT(std::memcmp(data_k4.data(), k4.data_.data(), sizeof(data_k4)) == 0);
    }

    for (int j = 0; j < Thread::GetTime() % 100; j++)
    {
      data_k1[0] = Thread::GetTime() + j;
      k1 = data_k1;
      k1.Load();
      TEST_ASSERT(std::memcmp(data_k1.data(), k1.data_.data(), sizeof(data_k1)) == 0);
    }

    for (int j = 0; j < Thread::GetTime() % 100; ++j)
    {
      k1.Load();
      k2.Load();
      k3.Load();
      k4.Load();
      TEST_ASSERT(std::memcmp(data_k1.data(), k1.data_.data(), sizeof(data_k1)) == 0);
      TEST_ASSERT(std::memcmp(data_k2.data(), k2.data_.data(), sizeof(data_k2)) == 0);
      TEST_ASSERT(std::memcmp(data_k3.data(), k3.data_.data(), sizeof(data_k3)) == 0);
      TEST_ASSERT(std::memcmp(data_k4.data(), k4.data_.data(), sizeof(data_k4)) == 0);
    }

    for (int j = 0; j < Thread::GetTime() % 100; j++)
    {
      data_k2[0] = LibXR::Timebase::GetMicroseconds();
      data_k2[1] = LibXR::Timebase::GetMilliseconds();
      k2 = data_k2;
      k2.Load();
      TEST_ASSERT(std::memcmp(data_k2.data(), k2.data_.data(), sizeof(data_k2)) == 0);
    }

    TEST_ASSERT(std::memcmp(data_k1.data(), k1.data_.data(), sizeof(data_k1)) == 0);
    TEST_ASSERT(std::memcmp(data_k2.data(), k2.data_.data(), sizeof(data_k2)) == 0);
    TEST_ASSERT(std::memcmp(data_k3.data(), k3.data_.data(), sizeof(data_k3)) == 0);
    TEST_ASSERT(std::memcmp(data_k4.data(), k4.data_.data(), sizeof(data_k4)) == 0);
  }
}

void TestDatabaseSequentialSaveCurrentValue()
{
  // 修改键的 data_ 后直接 Save，再重新打开文件，应该读到修改后的值。
  // Change data_, call Save, then reopen the file and expect the updated value.
  const char* path = "/tmp/flash_test_seq_save_current.bin";
  LinuxBinaryFileFlash<XR_DB_FLASH_SIZE> flash(path, 512, 8, true, true);
  DatabaseRawSequential db(flash);
  db.Restore();

  DatabaseRawSequential::Key<uint32_t> key(db, "seq", 1);
  key.data_ = 2;
  TEST_ASSERT(key.Save() == ErrorCode::OK);
  TEST_ASSERT(ReopenSequentialDatabaseValue(path, 0, "seq") == 2);
}

void TestDatabaseSequentialKeyNameBoundaries()
{
  const char* path = "/tmp/flash_test_seq_key_name_bounds.bin";
  const std::string max_name(DatabaseRawSequential::MAX_KEY_NAME_LENGTH, 'k');
  const std::string too_long_name(DatabaseRawSequential::MAX_KEY_NAME_LENGTH + 1U, 'x');
  const char* utf8_name = "\xE4\xB8\xAD\xE6\x96\x87_seq";

  {
    LinuxBinaryFileFlash<XR_DB_FLASH_SIZE> flash(path, 512, 8, true, true);
    DatabaseRawSequential db(flash);
    db.Restore();

    DatabaseRawSequential::Key<uint32_t> k_max(db, max_name.c_str(), 1111U);
    TEST_ASSERT(k_max.Set(2222U) == ErrorCode::OK);

    DatabaseRawSequential::Key<uint32_t> k_utf8(db, utf8_name, 0xABCDEF01U);
    TEST_ASSERT(k_utf8.Set(0x2468ACE0U) == ErrorCode::OK);

    uint32_t dummy = 0U;
    Database::KeyBase bad_key(too_long_name.c_str(), RawData(dummy));
    TEST_ASSERT(db.Get(bad_key) == ErrorCode::NOT_FOUND);
    TEST_ASSERT(db.Add(bad_key) == ErrorCode::ARG_ERR);
    TEST_ASSERT(db.Set(bad_key, RawData(dummy)) == ErrorCode::ARG_ERR);

    Database::KeyBase null_key(nullptr, RawData(dummy));
    TEST_ASSERT(db.Get(null_key) == ErrorCode::ARG_ERR);
    TEST_ASSERT(db.Add(null_key) == ErrorCode::ARG_ERR);
    TEST_ASSERT(db.Set(null_key, RawData(dummy)) == ErrorCode::ARG_ERR);

    Database::KeyBase null_data_bad("null_bad", RawData(nullptr, 4U));
    TEST_ASSERT(db.Get(null_data_bad) == ErrorCode::ARG_ERR);
    TEST_ASSERT(db.Add(null_data_bad) == ErrorCode::ARG_ERR);
    TEST_ASSERT(db.Set(null_data_bad, RawData(nullptr, 4U)) == ErrorCode::ARG_ERR);

    Database::KeyBase null_data_zero("null_zero", RawData(nullptr, 0U));
    TEST_ASSERT(db.Add(null_data_zero) == ErrorCode::OK);
    TEST_ASSERT(db.Set(null_data_zero, RawData(nullptr, 0U)) == ErrorCode::OK);
    TEST_ASSERT(db.Get(null_data_zero) == ErrorCode::OK);

    Database::KeyBase huge_key("huge", RawData(&dummy, (1ULL << 24U)));
    TEST_ASSERT(db.Add(huge_key) == ErrorCode::ARG_ERR);
    TEST_ASSERT(db.Set(huge_key, RawData(&dummy, (1ULL << 24U))) == ErrorCode::ARG_ERR);

    TEST_ASSERT(k_max.Load() == ErrorCode::OK && k_max.data_ == 2222U);
  }

  TEST_ASSERT(ReopenSequentialDatabaseValue(path, 0U, max_name.c_str()) == 2222U);
  TEST_ASSERT(ReopenSequentialDatabaseValue(path, 0U, utf8_name) == 0x2468ACE0U);
}

void TestDatabaseSequentialCapacityAndShrunkReopen()
{
  const char* path = "/tmp/flash_test_seq_cap_shrunk.bin";
  {
    LinuxBinaryFileFlash<XR_DB_FLASH_SIZE> flash(path, 512U, 8U, true, true);
    DatabaseRawSequential db(flash, 64U);
    db.Restore();

    // Header (4) + KeyInfo (4) + "fit\0" (4) = 12 B; checksum at byte 63 leaves 51 B.
    std::array<uint8_t, 52U> too_big{};
    Database::KeyBase over_key("fit", RawData(too_big));
    TEST_ASSERT(db.Add(over_key) == ErrorCode::FULL);

    std::array<uint8_t, 51U> exact{};
    exact.fill(0x33U);
    DatabaseRawSequential::Key<std::array<uint8_t, 51U>> k_exact(db, "fit", exact);
    TEST_ASSERT(k_exact.Load() == ErrorCode::OK);
    TEST_ASSERT(k_exact.data_ == exact);
  }

  // 缩小缓冲区重开时（旧记录第 15 字节恰好等于 0x56），Init() 必须校验记录跨度，
  // 不得在后续 Set() 时发生堆越界。
  // Reopen with a smaller buffer where byte 15 happens to equal CHECKSUM_BYTE (0x56):
  // Init() must reject the incompatible layout rather than overflowing on Set().
  {
    LinuxBinaryFileFlash<XR_DB_FLASH_SIZE> flash(path, 512U, 8U, true, true);
    DatabaseRawSequential db(flash, 256U);
    db.Restore();
    std::array<uint8_t, 16U> fill_56{};
    fill_56.fill(0x56U);
    DatabaseRawSequential::Key<std::array<uint8_t, 16U>> k(db, "a", fill_56);
  }
  {
    LinuxBinaryFileFlash<XR_DB_FLASH_SIZE> flash(path, 512U, 8U, true, true);
    DatabaseRawSequential db(flash, 16U);
    std::array<uint8_t, 16U> probe{};
    Database::KeyBase k("a", RawData(probe));
    TEST_ASSERT(db.Get(k) == ErrorCode::NOT_FOUND);
    TEST_ASSERT(db.Set(k, RawData(probe)) == ErrorCode::FAILED);
  }
}

void TestDatabaseSequentialOddEraseBlocks()
{
  constexpr size_t ODD_FLASH_SIZE = 3U * 512U;
  const char* path = "/tmp/flash_test_seq_odd_blocks.bin";

  {
    LinuxBinaryFileFlash<ODD_FLASH_SIZE> flash(path, 512U, 8U, true, true);
    TEST_ASSERT(flash.Erase(0U, ODD_FLASH_SIZE) == ErrorCode::OK);
    DatabaseRawSequential db(flash, 512U);
    db.Restore();
    DatabaseRawSequential::Key<uint32_t> k(db, "odd", 42U);
    TEST_ASSERT(k.Set(99U) == ErrorCode::OK);
  }

  {
    LinuxBinaryFileFlash<ODD_FLASH_SIZE> flash(path, 512U, 8U, true, true);
    std::array<uint8_t, 512U> block{};
    for (const size_t part_base : {size_t{0U}, size_t{512U}})
    {
      TEST_ASSERT(flash.Read(part_base, RawData(block)) == ErrorCode::OK);
      uint32_t hdr = 0U;
      std::memcpy(&hdr, block.data(), sizeof(hdr));
      TEST_ASSERT(hdr == XR_DB_FLASH_HEADER);
      TEST_ASSERT(block[511U] == XR_DB_SEQ_CHECKSUM);
    }
    TEST_ASSERT(flash.Read(1024U, RawData(block)) == ErrorCode::OK);
    for (uint8_t b : block)
    {
      TEST_ASSERT(b == 0xFFU);
    }

    DatabaseRawSequential db(flash, 512U);
    DatabaseRawSequential::Key<uint32_t> k(db, "odd", 0U);
    TEST_ASSERT(k.data_ == 99U);
  }
}

}  // namespace

void RunLinuxDatabaseSequentialSmokeTests()
{
  TestLinuxDatabaseSequentialSmoke();
  TestDatabaseSequentialSaveCurrentValue();
  TestDatabaseSequentialKeyNameBoundaries();
  TestDatabaseSequentialCapacityAndShrunkReopen();
  TestDatabaseSequentialOddEraseBlocks();
}

namespace
{

using namespace LinuxDatabaseTestCommon;

void TestDatabaseSequentialReadFailureRequires()
{
  // 让 Flash 读取失败，数据库应通过 fatal 回调退出。
  // Force a Flash read failure; the database must exit through the fatal callback.
  ExpectFatalExit(XR_DB_FATAL_SEQ_READ,
                  []
                  {
                    FailingFlash flash;
                    DatabaseRawSequential db(flash);
                    flash.SetFailOp(FailingFlash::FailOp::READ);
                    db.Load();
                  });
}

void TestDatabaseSequentialWriteFailureRequires()
{
  // 让 Flash 写入失败，检查数据库没有把失败当作成功继续运行。
  // Force a Flash write failure and check that the database does not continue as if it
  // succeeded.
  ExpectFatalExit(XR_DB_FATAL_SEQ_WRITE,
                  []
                  {
                    FailingFlash flash;
                    DatabaseRawSequential db(flash);
                    flash.SetFailOp(FailingFlash::FailOp::WRITE);
                    db.Restore();
                  });
}

void TestDatabaseSequentialEraseFailureRequires()
{
  // 让 Flash 擦除失败，检查进入规定的 fatal 退出路径。
  // Force a Flash erase failure and check the expected fatal exit.
  ExpectFatalExit(XR_DB_FATAL_SEQ_ERASE,
                  []
                  {
                    FailingFlash flash;
                    DatabaseRawSequential db(flash);
                    flash.SetFailOp(FailingFlash::FailOp::ERASE);
                    db.Save();
                  });
}

}  // namespace

void TestDatabaseSequentialLongNameRequires()
{
  ExpectFatalExit(XR_DB_FATAL_KEY_ADD,
                  []
                  {
                    const std::string too_long_name(
                        DatabaseRawSequential::MAX_KEY_NAME_LENGTH + 1U, 'x');
                    FailingFlash flash;
                    DatabaseRawSequential db(flash);
                    DatabaseRawSequential::Key<uint32_t> key(db, too_long_name.c_str(),
                                                             123U);
                    UNUSED(key);
                  });
}

void TestDatabaseSequentialOversizedBufferRequires()
{
  struct CountingFlashStorage
  {
    std::array<uint8_t, 3U * 512U> area_{};
  };

  class CountingFlash : private CountingFlashStorage, public Flash
  {
   public:
    CountingFlash() : Flash(512U, 8U, RawData(area_.data(), area_.size()))
    {
      area_.fill(0xFFU);
    }

    ErrorCode Read(size_t, RawData) override
    {
      _exit(2);
      return ErrorCode::FAILED;
    }

    ErrorCode Erase(size_t, size_t) override
    {
      _exit(2);
      return ErrorCode::FAILED;
    }

    ErrorCode Write(size_t, ConstRawData) override
    {
      _exit(2);
      return ErrorCode::FAILED;
    }
  };

  auto check = [](size_t buffer_size)
  {
    ExpectFatalExit(XR_DB_FATAL_SEQ_ERASE,
                    [buffer_size]
                    {
                      CountingFlash flash;
                      DatabaseRawSequential db(flash, buffer_size);
                      UNUSED(db);
                    });
  };
  check(768U);
  check(8U);
}

void RunLinuxDatabaseSequentialFailureTests()
{
  TestDatabaseSequentialReadFailureRequires();
  TestDatabaseSequentialWriteFailureRequires();
  TestDatabaseSequentialEraseFailureRequires();
  TestDatabaseSequentialLongNameRequires();
  TestDatabaseSequentialOversizedBufferRequires();
}

namespace
{

using namespace LinuxDatabaseTestCommon;

void TestDatabaseSequentialPowerCut()
{
  // 每次保存先写备份块再写主块：任何一次 Flash 操作处掉电（包括编程被打断在中间），
  // 键保持旧值或新值。擦除被打断在中间时块尾的校验字节可能仍读作有效，这一后端无法
  // 识别，不在此模拟。
  // Every save writes the backup block before the main block: a power cut at any Flash
  // operation, including a program cut part-way, leaves each key at its old or new
  // value. An erase cut part-way can leave the trailing checksum byte reading as valid,
  // which this backend cannot detect, so it is not simulated here.
  RunPowerCutCases([](Flash& flash)
                   { return std::make_unique<DatabaseRawSequential>(flash, 256); },
                   XR_DB_MIN_ERASE_SIZE, 8, 4 + (3 * 6), 0);
}

}  // namespace

void test_linux_database_sequential()
{
  RunLinuxDatabaseSequentialSmokeTests();
  RunLinuxDatabaseSequentialFailureTests();
  TestDatabaseSequentialPowerCut();
}
