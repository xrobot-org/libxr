/**
 * @file test_database.cpp
 * @brief Database::Key 读写测试 / Database::Key read and write tests.
 */

#include <cstdint>

#include "database.hpp"
#include "test.hpp"
#include "test_assert.hpp"

using namespace LibXR;

namespace
{

class MemoryDatabase : public Database
{
 public:
  ErrorCode get_result = ErrorCode::NOT_FOUND;
  ErrorCode set_result = ErrorCode::OK;
  ErrorCode add_result = ErrorCode::OK;
  uint32_t stored = 0;
  size_t add_calls = 0;

  ErrorCode Get(KeyBase& key) override
  {
    if (get_result == ErrorCode::OK)
    {
      if (key.raw_data_.size_ != sizeof(stored))
      {
        return ErrorCode::FAILED;
      }
      Memory::FastCopy(key.raw_data_.addr_, &stored, sizeof(stored));
    }
    return get_result;
  }

  ErrorCode Set(KeyBase&, RawData data) override
  {
    if (set_result == ErrorCode::OK)
    {
      TEST_ASSERT(data.size_ == sizeof(stored));
      Memory::FastCopy(&stored, data.addr_, sizeof(stored));
    }
    return set_result;
  }

  ErrorCode Add(KeyBase& key) override
  {
    add_calls++;
    if (add_result == ErrorCode::OK)
    {
      TEST_ASSERT(key.raw_data_.size_ == sizeof(stored));
      Memory::FastCopy(&stored, key.raw_data_.addr_, sizeof(stored));
    }
    return add_result;
  }
};

}  // namespace

void test_database()
{
  {
    MemoryDatabase db;
    Database::Key<uint32_t> key(db, "mock", 10);
    TEST_ASSERT(key.data_ == 10 && db.add_calls == 1 && db.stored == 10);
    key.data_ = 20;
    TEST_ASSERT(key.Save() == ErrorCode::OK && db.stored == 20);

    db.set_result = ErrorCode::FAILED;
    key.data_ = 30;
    TEST_ASSERT(key.Save() == ErrorCode::FAILED && key.data_ == 30 && db.stored == 20);
    TEST_ASSERT(key.Set(40) == ErrorCode::FAILED && key.data_ == 40 && db.stored == 20);
  }
  {
    MemoryDatabase db;
    db.get_result = ErrorCode::FAILED;
    db.stored = 55;
    Database::Key<uint32_t> key(db, "mock", 123);
    TEST_ASSERT(key.data_ == 123 && db.add_calls == 0);

    Database::Key<uint32_t> zero_key(db, "zero");
    TEST_ASSERT(zero_key.data_ == 0 && db.add_calls == 0);
  }
}
