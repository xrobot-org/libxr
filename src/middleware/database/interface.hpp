#pragma once

#include <cstdint>
#include <cstring>

#include "libxr_def.hpp"
#include "libxr_mem.hpp"
#include "libxr_type.hpp"

namespace LibXR
{

/// @brief 数据库存储格式版本号 / Database storage-format version
static constexpr uint16_t LIBXR_DATABASE_VERSION = 3;

/// @brief 键值数据库接口 / Key-value database interface
class Database
{
 public:
  /// @brief 键基类（存储键名与数据视图） / Key base class (name and raw data view)
  class KeyBase
  {
   public:
    const char* name_;  ///< 键名 / Key name
    RawData raw_data_;  ///< 关联原始数据 / Associated raw data

    /// @brief 构造键基类 / Construct `KeyBase`
    KeyBase(const char* name, RawData raw_data) : name_(name), raw_data_(raw_data) {}
  };

  /**
   * @brief 类型化数据库键（构造时加载，不存在则按默认值添加） / Typed database key
   *        (loads on construction, adds default if not found)
   * @tparam Data 存储数据类型 / Stored data type
   */
  template <typename Data>
  class Key : public KeyBase
  {
   public:
    Data data_;           ///< 键数据副本 / Stored key data
    Database& database_;  ///< 所属数据库 / Associated database

    /// @brief 构造并加载键，不存在时用 `init_value` 添加 / Construct, load, or add
    /// with `init_value` if `NOT_FOUND`
    Key(Database& database, const char* name, Data init_value)
        : KeyBase(name, RawData(data_)), database_(database)
    {
      ErrorCode status = database.Get(*this);
      if (status != ErrorCode::OK)
      {
        data_ = init_value;
        if (status == ErrorCode::NOT_FOUND)
        {
          [[maybe_unused]] const auto add_result = database.Add(*this);
          REQUIRE(add_result == ErrorCode::OK);
        }
      }
    }

    /// @brief 构造并加载键，不存在时清零添加 / Construct, load, or add zeroed if
    /// `NOT_FOUND`
    Key(Database& database, const char* name)
        : KeyBase(name, RawData(data_)), database_(database)
    {
      ErrorCode status = database.Get(*this);
      if (status != ErrorCode::OK)
      {
        Memory::FastSet(&data_, 0, sizeof(Data));
        if (status == ErrorCode::NOT_FOUND)
        {
          [[maybe_unused]] const auto add_result = database.Add(*this);
          REQUIRE(add_result == ErrorCode::OK);
        }
      }
    }

    Key(const Key& other) = delete;
    Key(Key&& other) = delete;
    Key& operator=(const Key& other) = delete;
    Key& operator=(Key&& other) = delete;

    /// @brief 隐式转换为数据值 / Implicit conversion to stored data
    operator Data() { return data_; }

    /// @brief 保存当前值到数据库 / Save current value to database
    ErrorCode Save() { return database_.Set(*this, this->raw_data_); }

    /// @brief 更新值并保存到数据库 / Update value and save to database
    ErrorCode Set(Data data)
    {
      data_ = data;
      return Save();
    }

    /// @brief 从数据库重新加载值 / Reload value from database
    ErrorCode Load() { return database_.Get(*this); }

    /// @brief 赋值并保存 / Assign and save
    ErrorCode operator=(Data data) { return Set(data); }  // NOLINT
  };

 private:
  virtual ErrorCode Get(KeyBase& key) = 0;
  virtual ErrorCode Set(KeyBase& key, RawData data) = 0;

  /**
   * @brief 添加新键到数据库
   *        Add a new key to the database.
   * @param key 需要添加的键 / Key to add.
   * @return 操作结果 / Operation result.
   */
  virtual ErrorCode Add(KeyBase& key) = 0;
};

}  // namespace LibXR
