/**
 * @file test_linux_database_raw.cpp
 * @brief DatabaseRaw 存储与恢复测试 / DatabaseRaw storage and recovery tests.
 */

#include <memory>
#include <string>

#include "linux_database_test_common.hpp"
#include "test_assert.hpp"

namespace
{

using namespace LinuxDatabaseTestCommon;

class EraseCountingFlash : public LinuxBinaryFileFlash<XR_DB_FLASH_SIZE>
{
 public:
  explicit EraseCountingFlash(const char* path)
      : LinuxBinaryFileFlash<XR_DB_FLASH_SIZE>(path, XR_DB_MIN_ERASE_SIZE,
                                               XR_DB_MIN_WRITE_SIZE, false, true)
  {
  }
  ErrorCode Erase(size_t off, size_t sz) override
  {
    erase_count++;
    return LinuxBinaryFileFlash<XR_DB_FLASH_SIZE>::Erase(off, sz);
  }
  size_t erase_count = 0;
};

void TestDatabaseRawSaveExactAndRecycle()
{
  DbTempDir tmp;
  auto make_flash = [](const char* p)
  {
    return LinuxBinaryFileFlash<XR_DB_FLASH_SIZE>(p, XR_DB_MIN_ERASE_SIZE,
                                                  XR_DB_MIN_WRITE_SIZE, false, true);
  };
  const char* save_path = tmp.Path("flash_test_raw_save_current.bin");
  {
    auto flash = make_flash(save_path);
    DatabaseRaw<16> db(flash, 5);
    db.Restore();
    DatabaseRaw<16>::Key<uint32_t> key(db, "raw", 1);
    key.data_ = 2;
    TEST_ASSERT(key.Save() == ErrorCode::OK);
  }
  TEST_ASSERT(ReopenDatabaseValue(save_path, 0, "raw") == 2);

  const char* size_path = tmp.Path("flash_test_raw_exact_size.bin");
  {
    auto flash = make_flash(size_path);
    DatabaseRaw<16> db(flash, 5);
    db.Restore();
    TEST_ASSERT(DatabaseRaw<16>::Key<uint32_t>(db, "shape", 0x11223344U).data_ ==
                0x11223344U);
  }
  {
    auto flash = make_flash(size_path);
    DatabaseRaw<16> db(flash, 5);
    DatabaseRaw<16>::Key<uint64_t> wider(db, "shape", 0ULL);
    TEST_ASSERT(wider.data_ == 0ULL && wider.Load() == ErrorCode::FAILED);
  }
  TEST_ASSERT(ReopenDatabaseValue(size_path, 0, "shape") == 0x11223344U);

  const char* defer_path = tmp.Path("flash_test_raw_defer_threshold_recycle.bin");
  {
    EraseCountingFlash flash(defer_path);
    DatabaseRaw<16> db(flash, 3);
    db.Restore();
    DatabaseRaw<16>::Key<uint32_t> key(db, "counter", 0U);
    flash.erase_count = 0;
    for (uint32_t v = 1; v <= 4; ++v)
    {
      TEST_ASSERT(key.Set(v) == ErrorCode::OK);
    }
    TEST_ASSERT(flash.erase_count == 0 && key.Load() == ErrorCode::OK &&
                key.data_ == 4U && flash.erase_count == 0);
  }
  for (bool exp_erase : {true, false})
  {
    EraseCountingFlash flash(defer_path);
    DatabaseRaw<16> db(flash, 3);
    TEST_ASSERT((exp_erase ? flash.erase_count > 0 : flash.erase_count == 0) &&
                DatabaseRaw<16>::Key<uint32_t>(db, "counter", 0U).data_ == 4U);
  }

  const char* full_path = tmp.Path("flash_test_raw_full_immediate_recycle.bin");
  uint32_t exp_val = 0U;
  {
    EraseCountingFlash flash(full_path);
    DatabaseRaw<16> db(flash, 2);
    db.Restore();
    DatabaseRaw<16>::Key<uint32_t> key(db, "seq", 0U);
    flash.erase_count = 0;
    for (uint32_t v = 1; v <= 30; ++v)
    {
      TEST_ASSERT(key.Set(v) == ErrorCode::OK);
      TEST_ASSERT(v > 4 || flash.erase_count == 0);
      if (flash.erase_count > 0)
      {
        exp_val = v;
        break;
      }
    }
    TEST_ASSERT(flash.erase_count > 0 && key.Load() == ErrorCode::OK &&
                key.data_ == exp_val);
  }
  TEST_ASSERT(ReopenDatabaseValue(full_path, 0U, "seq") == exp_val);
}

void RunLinuxDatabaseRawFailureTests()
{
  ExpectFatalExit(XR_DB_FATAL_KEY_ADD,
                  []
                  {
                    class FailAddDb : public Database
                    {
                     public:
                      ErrorCode Get(KeyBase&) override { return ErrorCode::NOT_FOUND; }
                      ErrorCode Set(KeyBase&, RawData) override { return ErrorCode::OK; }
                      ErrorCode Add(KeyBase&) override { return ErrorCode::FAILED; }
                    } db;
                    Database::Key<uint32_t> key(db, "mock", 123);
                    UNUSED(key);
                  });
  ExpectFatalExit(XR_DB_FATAL_KEY_ADD,
                  []
                  {
                    const std::string long_name(
                        DatabaseRaw<XR_DB_MIN_WRITE_SIZE>::MAX_KEY_NAME_LENGTH + 1U, 'x');
                    FailingFlash flash(XR_DB_MIN_ERASE_SIZE, XR_DB_MIN_WRITE_SIZE);
                    DatabaseRaw<XR_DB_MIN_WRITE_SIZE> db(flash, 5);
                    db.Restore();
                    DatabaseRaw<XR_DB_MIN_WRITE_SIZE>::Key<uint32_t> key(
                        db, long_name.c_str(), 123U);
                    UNUSED(key);
                  });

  struct FailCase
  {
    int code;
    FailingFlash::FailOp op;
  };
  for (const auto& fc : {FailCase{XR_DB_FATAL_RAW_READ, FailingFlash::FailOp::READ},
                         FailCase{XR_DB_FATAL_RAW_WRITE, FailingFlash::FailOp::WRITE},
                         FailCase{XR_DB_FATAL_RAW_ERASE, FailingFlash::FailOp::ERASE}})
  {
    ExpectFatalExit(fc.code,
                    [op = fc.op]
                    {
                      FailingFlash flash(XR_DB_MIN_ERASE_SIZE, XR_DB_MIN_WRITE_SIZE);
                      flash.SetFailOp(op);
                      DatabaseRaw<XR_DB_MIN_WRITE_SIZE> db(flash, 5);
                      UNUSED(db);
                    });
  }
}

void RunLinuxDatabaseRawRecoveryTests()
{
  DbTempDir tmp;
  auto check_rec = [](const char* path, bool two_keys, bool copy_backup, auto mutator,
                      bool check_hdr, uint32_t d1, uint32_t e1, uint32_t d2 = 0,
                      uint32_t e2 = 0)
  {
    {
      LinuxBinaryFileFlash<XR_DB_FLASH_SIZE> flash(path, XR_DB_MIN_ERASE_SIZE,
                                                   XR_DB_MIN_WRITE_SIZE, false, true);
      DatabaseRaw<16> db(flash, 5);
      db.Restore();
      if (two_keys)
      {
        TEST_ASSERT(DatabaseRaw<16>::Key<uint32_t>(db, "key1", 1111).data_ == 1111 &&
                    DatabaseRaw<16>::Key<uint32_t>(db, "key2", 2222).data_ == 2222);
      }
      else
      {
        TEST_ASSERT(DatabaseRaw<16>::Key<uint32_t>(db, "key", 1234).data_ == 1234);
      }
    }
    auto bytes = ReadAllBytes(path);
    if (copy_backup)
    {
      std::memcpy(bytes.data() + XR_DB_BLOCK_SIZE, bytes.data(), XR_DB_BLOCK_SIZE);
    }
    mutator(bytes);
    WriteAllBytes(path, bytes);
    if (two_keys)
    {
      TEST_ASSERT(ReopenDatabaseValue(path, d1, "key1") == e1 &&
                  ReopenDatabaseValue(path, d2, "key2") == e2);
    }
    else
    {
      TEST_ASSERT(ReopenDatabaseValue(path, d1) == e1);
    }
    auto b = ReadAllBytes(path);
    TEST_ASSERT(ReadLe32(b, 0) == XR_DB_FLASH_HEADER &&
                ReadLe32(b, XR_DB_CHECKSUM_OFFSET) == XR_DB_CHECKSUM);
    if (!check_hdr)
    {
      const bool b_ok =
          ReadLe32(b, XR_DB_BLOCK_SIZE) == XR_DB_FLASH_HEADER &&
          ReadLe32(b, XR_DB_BLOCK_SIZE + XR_DB_CHECKSUM_OFFSET) == XR_DB_CHECKSUM;
      bool b_empty = true;
      for (size_t i = 0; i < XR_DB_MIN_WRITE_SIZE; ++i)
      {
        b_empty &= b[XR_DB_BLOCK_SIZE + XR_DB_RAW_SENTINEL_KEY_OFFSET +
                     XR_DB_MIN_WRITE_SIZE + i] == 0xFF;
      }
      TEST_ASSERT(!b_ok || b_empty);
    }
  };

  for (bool broken : {false, true})
  {
    check_rec(
        broken ? tmp.Path("flash_test_partial_broken_main.bin")
               : tmp.Path("flash_test_partial_valid_main.bin"),
        false, false,
        [&](auto& b)
        {
          std::memcpy(b.data() + XR_DB_BLOCK_SIZE, b.data(), 128);
          WriteLe32(b, XR_DB_BLOCK_SIZE + XR_DB_CHECKSUM_OFFSET, XR_DB_CHECKSUM);
          if (broken)
          {
            WriteLe32(b, XR_DB_CHECKSUM_OFFSET, 0);
          }
        },
        false, broken ? 55 : 0, broken ? 55 : 1234);
  }
  check_rec(
      tmp.Path("flash_test_raw_invalid_main_key_metadata.bin"), true, false, [](auto& b)
      { b[XR_DB_RAW_UNINIT_FLAG_LAST_BYTE_OFFSET] = 0xFF; }, true, 77, 77, 88, 2222);
  check_rec(
      tmp.Path("flash_test_raw_invalid_backup_metadata.bin"), false, true,
      [](auto& b)
      {
        b[XR_DB_BLOCK_SIZE + XR_DB_RAW_AVAILABLE_FLAG_OFFSET] = 0x00;
        WriteLe32(b, XR_DB_CHECKSUM_OFFSET, 0);
      },
      false, 55, 55);
  check_rec(
      tmp.Path("flash_test_raw_restore_from_valid_backup.bin"), false, true,
      [](auto& b) { WriteLe32(b, XR_DB_CHECKSUM_OFFSET, 0); }, false, 55, 1234);
  check_rec(
      tmp.Path("flash_test_raw_cut_backup_copy.bin"), true, true,
      [](auto& b)
      {
        constexpr size_t K2 = XR_DB_RAW_FIRST_KEY_OFFSET +
                              2 * XR_DB_RAW_KEYINFO_ALIGNED_SIZE +
                              2 * XR_DB_MIN_WRITE_SIZE;
        std::memset(b.data() + XR_DB_BLOCK_SIZE + K2, 0xFF, 2 * XR_DB_MIN_WRITE_SIZE);
      },
      false, 77, 1111, 88, 2222);
  check_rec(
      tmp.Path("flash_test_raw_corrupt_first_key_size.bin"), true, false,
      [](auto& b) { WriteLe32(b, XR_DB_RAW_FIRST_KEY_RAW_INFO_OFFSET, 0x7FFFFFFFU); },
      true, 77, 77, 88, 88);

  struct Big
  {
    uint8_t bytes[XR_DB_CHECKSUM_OFFSET - XR_DB_RAW_FIRST_KEY_OFFSET -
                  XR_DB_RAW_KEYINFO_ALIGNED_SIZE - XR_DB_MIN_WRITE_SIZE];
  };
  const char* full_path = tmp.Path("flash_test_raw_full_block.bin");
  Big first{}, second{};
  std::memset(first.bytes, 0x11, sizeof(first.bytes));
  std::memset(second.bytes, 0x22, sizeof(second.bytes));
  {
    LinuxBinaryFileFlash<XR_DB_FLASH_SIZE> flash(full_path, XR_DB_MIN_ERASE_SIZE,
                                                 XR_DB_MIN_WRITE_SIZE, false, true);
    DatabaseRaw<16> db(flash, 5);
    db.Restore();
    TEST_ASSERT((DatabaseRaw<16>::Key<Big>(db, "big", first).Set(second)) ==
                ErrorCode::FULL);
  }
  LinuxBinaryFileFlash<XR_DB_FLASH_SIZE> flash(full_path, XR_DB_MIN_ERASE_SIZE,
                                               XR_DB_MIN_WRITE_SIZE, false, true);
  DatabaseRaw<16> db(flash, 5);
  TEST_ASSERT(std::memcmp(DatabaseRaw<16>::Key<Big>(db, "big", second).data_.bytes,
                          first.bytes, sizeof(first.bytes)) == 0);
}

}  // namespace

void test_linux_database_raw()
{
  DbTempDir tmp;
  {
    LinuxBinaryFileFlash<XR_DB_FLASH_SIZE> flash(tmp.Path("flash_test_2.bin"), 512, 16,
                                                 false, true);
    DatabaseRaw<16> db(flash, 5);
    RunFourKeyChurnSmoke(db, false);
  }
  TestDatabaseRawSaveExactAndRecycle();
  {
    const char* path = tmp.Path("flash_test_raw_key_name_bounds.bin");
    const std::string max_name(DatabaseRaw<16>::MAX_KEY_NAME_LENGTH, 'k');
    const char* utf8 = "\xE4\xB8\xAD\xE6\x96\x87_key";
    {
      LinuxBinaryFileFlash<XR_DB_FLASH_SIZE> flash(path, XR_DB_MIN_ERASE_SIZE,
                                                   XR_DB_MIN_WRITE_SIZE, false, true);
      DatabaseRaw<16> db(flash, 5);
      db.Restore();
      CheckKeyNameBoundaries(db, utf8, 25U, 1234U, 5678U, 0xCAFEBABEU, 0x13572468U);
    }
    TEST_ASSERT(ReopenDatabaseValue(path, 0U, max_name.c_str()) == 5678U &&
                ReopenDatabaseValue(path, 0U, utf8) == 0x13572468U);
  }
  RunLinuxDatabaseRawFailureTests();
  RunLinuxDatabaseRawRecoveryTests();

  auto open8_3 = [](Flash& f) { return std::make_unique<DatabaseRaw<8>>(f, 3); };
  RunPowerCutCases(open8_3, XR_DB_MIN_ERASE_SIZE, 8, 4 + (3 * 24), 4, 6);
  RunPowerCutCases(open8_3, XR_DB_MIN_ERASE_SIZE, 8, 4 + (3 * 24), 9, 6);
  RunPowerCutCases([](Flash& f) { return std::make_unique<DatabaseRaw<8>>(f, 1000); },
                   XR_DB_MIN_ERASE_SIZE, 8, 4 + (3 * 30), 4);
  RunPowerCutCases([](Flash& f) { return std::make_unique<DatabaseRaw<1>>(f, 3); },
                   XR_DB_MIN_ERASE_SIZE, 1, 4 + (3 * 10), 9, 6);
}
