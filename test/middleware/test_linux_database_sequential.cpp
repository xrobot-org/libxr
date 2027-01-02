/**
 * @file test_linux_database_sequential.cpp
 * @brief DatabaseRawSequential 读写测试 / DatabaseRawSequential read and write tests.
 */

#include <memory>
#include <string>

#include "linux_database_test_common.hpp"
#include "test_assert.hpp"

namespace
{

using namespace LinuxDatabaseTestCommon;

void TestDatabaseSequentialSaveAndBoundaries()
{
  DbTempDir tmp;
  const char* save_path = tmp.Path("flash_test_seq_save_current.bin");
  {
    LinuxBinaryFileFlash<XR_DB_FLASH_SIZE> flash(save_path, 512, 8, true, true);
    DatabaseRawSequential db(flash);
    db.Restore();
    DatabaseRawSequential::Key<uint32_t> key(db, "seq", 1);
    key.data_ = 2;
    TEST_ASSERT(key.Save() == ErrorCode::OK);
  }
  TEST_ASSERT(ReopenDatabaseValue(save_path, 0, "seq", true) == 2);

  // 模拟 Save() 写 BACKUP 掉电损坏：MAIN 仍有效，Init() 须保留数据并用 MAIN 重建 BACKUP。
  // Simulate power loss corrupting BACKUP while MAIN is valid: Init() must keep keys
  // and rebuild BACKUP from MAIN so a subsequent MAIN failure still recovers.
  const char* backup_repair_path = tmp.Path("flash_test_seq_backup_repair.bin");
  {
    LinuxBinaryFileFlash<XR_DB_FLASH_SIZE> flash(backup_repair_path, 512, 8, true, true);
    DatabaseRawSequential db(flash);
    db.Restore();
    DatabaseRawSequential::Key<uint32_t> key(db, "keep", 0x12345678U);
    TEST_ASSERT(key.Set(0xCAFEBABEU) == ErrorCode::OK);
    // Corrupt BACKUP block only.
    TEST_ASSERT(flash.Erase(XR_DB_FLASH_SIZE / 2U, 512U) == ErrorCode::OK);
  }
  {
    LinuxBinaryFileFlash<XR_DB_FLASH_SIZE> flash(backup_repair_path, 512, 8, true, true);
    DatabaseRawSequential db(flash);
    DatabaseRawSequential::Key<uint32_t> key(db, "keep", 0U);
    TEST_ASSERT(key.data_ == 0xCAFEBABEU);
    // Now corrupt MAIN block; repaired BACKUP must recover the key.
    TEST_ASSERT(flash.Erase(0U, 512U) == ErrorCode::OK);
  }
  TEST_ASSERT(ReopenDatabaseValue(backup_repair_path, 0U, "keep", true) == 0xCAFEBABEU);

  const char* bound_path = tmp.Path("flash_test_seq_key_name_bounds.bin");
  const std::string max_name(DatabaseRawSequential::MAX_KEY_NAME_LENGTH, 'k');
  const char* utf8 = "\xE4\xB8\xAD\xE6\x96\x87_seq";
  {
    LinuxBinaryFileFlash<XR_DB_FLASH_SIZE> flash(bound_path, 512, 8, true, true);
    DatabaseRawSequential db(flash);
    db.Restore();
    CheckKeyNameBoundaries(db, utf8, 24U, 1111U, 2222U, 0xABCDEF01U, 0x2468ACE0U);
  }
  TEST_ASSERT(ReopenDatabaseValue(bound_path, 0U, max_name.c_str(), true) == 2222U &&
              ReopenDatabaseValue(bound_path, 0U, utf8, true) == 0x2468ACE0U);
}

void TestDatabaseSequentialCapacityAndOddBlocks()
{
  DbTempDir tmp;
  const char* cap_path = tmp.Path("flash_test_seq_cap_shrunk.bin");
  {
    LinuxBinaryFileFlash<XR_DB_FLASH_SIZE> flash(cap_path, 512U, 8U, true, true);
    DatabaseRawSequential db(flash, 64U);
    db.Restore();
    std::array<uint8_t, 52U> too_big{};
    Database::KeyBase over_key("fit", RawData(too_big));
    TEST_ASSERT(db.Add(over_key) == ErrorCode::FULL);
    std::array<uint8_t, 51U> exact{};
    exact.fill(0x33U);
    DatabaseRawSequential::Key<std::array<uint8_t, 51U>> k_exact(db, "fit", exact);
    TEST_ASSERT(k_exact.Load() == ErrorCode::OK && k_exact.data_ == exact);
  }
  {
    LinuxBinaryFileFlash<XR_DB_FLASH_SIZE> flash(cap_path, 512U, 8U, true, true);
    DatabaseRawSequential db(flash, 256U);
    db.Restore();
    std::array<uint8_t, 16U> fill_56{};
    fill_56.fill(0x56U);
    DatabaseRawSequential::Key<std::array<uint8_t, 16U>> k(db, "a", fill_56);
  }
  {
    LinuxBinaryFileFlash<XR_DB_FLASH_SIZE> flash(cap_path, 512U, 8U, true, true);
    DatabaseRawSequential db(flash, 16U);
    std::array<uint8_t, 16U> probe{};
    Database::KeyBase k("a", RawData(probe));
    TEST_ASSERT(db.Get(k) == ErrorCode::NOT_FOUND &&
                db.Set(k, RawData(probe)) == ErrorCode::FAILED);
  }

  constexpr size_t ODD_SZ = 3U * 512U;
  const char* odd_path = tmp.Path("flash_test_seq_odd_blocks.bin");
  {
    LinuxBinaryFileFlash<ODD_SZ> flash(odd_path, 512U, 8U, true, true);
    TEST_ASSERT(flash.Erase(0U, ODD_SZ) == ErrorCode::OK);
    DatabaseRawSequential db(flash, 512U);
    db.Restore();
    DatabaseRawSequential::Key<uint32_t> k(db, "odd", 42U);
    TEST_ASSERT(k.Set(99U) == ErrorCode::OK);
  }
  {
    LinuxBinaryFileFlash<ODD_SZ> flash(odd_path, 512U, 8U, true, true);
    std::array<uint8_t, 512U> block{};
    for (const size_t base : {size_t{0U}, size_t{512U}})
    {
      TEST_ASSERT(flash.Read(base, RawData(block)) == ErrorCode::OK);
      uint32_t hdr = 0U;
      std::memcpy(&hdr, block.data(), sizeof(hdr));
      TEST_ASSERT(hdr == XR_DB_FLASH_HEADER && block[511U] == XR_DB_SEQ_CHECKSUM);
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

void RunLinuxDatabaseSequentialFailureTests()
{
  struct FailCase
  {
    int code;
    FailingFlash::FailOp op;
    int act;
  };
  for (const auto& fc : {FailCase{XR_DB_FATAL_SEQ_READ, FailingFlash::FailOp::READ, 0},
                         FailCase{XR_DB_FATAL_SEQ_WRITE, FailingFlash::FailOp::WRITE, 1},
                         FailCase{XR_DB_FATAL_SEQ_ERASE, FailingFlash::FailOp::ERASE, 2}})
  {
    ExpectFatalExit(fc.code,
                    [fc]
                    {
                      FailingFlash flash;
                      DatabaseRawSequential db(flash);
                      flash.SetFailOp(fc.op);
                      if (fc.act == 0)
                      {
                        db.Load();
                      }
                      else if (fc.act == 1)
                      {
                        db.Restore();
                      }
                      else
                      {
                        db.Save();
                      }
                    });
  }

  ExpectFatalExit(XR_DB_FATAL_KEY_ADD,
                  []
                  {
                    const std::string long_name(
                        DatabaseRawSequential::MAX_KEY_NAME_LENGTH + 1U, 'x');
                    FailingFlash flash;
                    DatabaseRawSequential db(flash);
                    DatabaseRawSequential::Key<uint32_t> key(db, long_name.c_str(), 123U);
                    UNUSED(key);
                  });

  for (size_t sz : {size_t{768U}, size_t{8U}})
  {
    ExpectFatalExit(XR_DB_FATAL_SEQ_ERASE,
                    [sz]
                    {
                      FailingFlash f(512U, 8U, 256U, false, 3U * 512U);
                      f.SetFailOp(FailingFlash::FailOp::ABORT);
                      DatabaseRawSequential db(f, sz);
                      UNUSED(db);
                    });
  }
}

}  // namespace

void test_linux_database_sequential()
{
  DbTempDir tmp;
  {
    LinuxBinaryFileFlash<XR_DB_FLASH_SIZE> flash(tmp.Path("flash_test.bin"), 512, 8, true,
                                                 true);
    DatabaseRawSequential db(flash);
    RunFourKeyChurnSmoke(db, true);
  }
  TestDatabaseSequentialSaveAndBoundaries();
  TestDatabaseSequentialCapacityAndOddBlocks();
  RunLinuxDatabaseSequentialFailureTests();
  RunPowerCutCases([](Flash& f)
                   { return std::make_unique<DatabaseRawSequential>(f, 256); },
                   XR_DB_MIN_ERASE_SIZE, 8, 4 + (3 * 6), 0);
}
