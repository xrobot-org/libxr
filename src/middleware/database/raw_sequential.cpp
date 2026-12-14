#include "raw_sequential.hpp"

#include <cstddef>
#include <cstdint>

#include "libxr_def.hpp"
#include "libxr_mem.hpp"

using namespace LibXR;

DatabaseRawSequential::DatabaseRawSequential(Flash& flash, size_t max_buffer_size)
    : flash_(flash)
{
  const size_t min_erase_size = flash.MinEraseSize();
  REQUIRE(min_erase_size > 0U);
  const size_t block_num = static_cast<size_t>(flash.Size() / min_erase_size);
  const size_t block_size = (block_num / 2U) * min_erase_size;
  REQUIRE(max_buffer_size > sizeof(FlashInfo) && max_buffer_size <= block_size);
  block_size_ = block_size;
  max_buffer_size_ = max_buffer_size;
  buffer_ = new uint8_t[max_buffer_size];

  Init();
}

DatabaseRawSequential::~DatabaseRawSequential() { delete[] buffer_; }

DatabaseRawSequential::KeyInfo::KeyInfo() : raw_data(0xFFFFFFFF) {}

DatabaseRawSequential::KeyInfo::KeyInfo(bool nextKey, uint8_t nameLength,
                                        uint32_t dataSize)
    : raw_data(0)
{
  SetNextKeyExist(nextKey);
  SetNameLength(nameLength);
  SetDataSize(dataSize);
}

void DatabaseRawSequential::KeyInfo::SetNextKeyExist(bool value)
{
  raw_data = (raw_data & 0x7FFFFFFF) | (static_cast<uint32_t>(value & 0x1) << 31);
}

bool DatabaseRawSequential::KeyInfo::GetNextKeyExist() const
{
  return (raw_data >> 31) & 0x1;
}

void DatabaseRawSequential::KeyInfo::SetNameLength(uint8_t len)
{
  raw_data = (raw_data & 0x80FFFFFF) | (static_cast<uint32_t>(len & 0x7F) << 24);
}

uint8_t DatabaseRawSequential::KeyInfo::GetNameLength() const
{
  return (raw_data >> 24) & 0x7F;
}

void DatabaseRawSequential::KeyInfo::SetDataSize(uint32_t size)
{
  raw_data = (raw_data & 0xFF000000) | (size & 0x00FFFFFF);
}

uint32_t DatabaseRawSequential::KeyInfo::GetDataSize() const
{
  return raw_data & 0x00FFFFFF;
}

void DatabaseRawSequential::ReadFlashOrExit(size_t offset, RawData data)
{
  [[maybe_unused]] const auto flash_io_result = flash_.Read(offset, data);
  REQUIRE(flash_io_result == ErrorCode::OK);
}

void DatabaseRawSequential::WriteFlashOrExit(size_t offset, ConstRawData data)
{
  [[maybe_unused]] const auto flash_io_result = flash_.Write(offset, data);
  REQUIRE(flash_io_result == ErrorCode::OK);
}

void DatabaseRawSequential::EraseFlashOrExit(size_t offset, size_t size)
{
  [[maybe_unused]] const auto flash_io_result = flash_.Erase(offset, size);
  REQUIRE(flash_io_result == ErrorCode::OK);
}

void DatabaseRawSequential::Init()
{
  Memory::FastSet(buffer_, 0xFF, max_buffer_size_);
  FlashInfo* flash_data_ = reinterpret_cast<FlashInfo*>(buffer_);
  flash_data_->header = FLASH_HEADER;
  flash_data_->key = {0, 0, 0};
  buffer_[max_buffer_size_ - 1] = CHECKSUM_BYTE;

  if (!IsBlockInited(BlockType::BACKUP) || IsBlockError(BlockType::BACKUP) ||
      !IsBlockLayoutValid(BlockType::BACKUP))
  {
    InitBlock(BlockType::BACKUP);
  }

  if (!IsBlockInited(BlockType::MAIN) || IsBlockError(BlockType::MAIN) ||
      !IsBlockLayoutValid(BlockType::MAIN))
  {
    if (IsBlockEmpty(BlockType::BACKUP))
    {
      InitBlock(BlockType::MAIN);
    }
    else
    {
      ReadFlashOrExit(block_size_, {buffer_, max_buffer_size_});
      EraseFlashOrExit(0, block_size_);
      WriteFlashOrExit(0, {buffer_, max_buffer_size_});
    }
  }

  Load();
}

void DatabaseRawSequential::Save()
{
  EraseFlashOrExit(block_size_, block_size_);
  WriteFlashOrExit(block_size_, {buffer_, max_buffer_size_});

  EraseFlashOrExit(0, block_size_);
  WriteFlashOrExit(0, {buffer_, max_buffer_size_});
}

void DatabaseRawSequential::Load() { ReadFlashOrExit(0, {buffer_, max_buffer_size_}); }

void DatabaseRawSequential::Restore()
{
  Memory::FastSet(buffer_, 0xFF, max_buffer_size_);
  FlashInfo* flash_data_ = reinterpret_cast<FlashInfo*>(buffer_);
  flash_data_->header = FLASH_HEADER;
  flash_data_->key = {0, 0, 0};
  buffer_[max_buffer_size_ - 1] = CHECKSUM_BYTE;
  EraseFlashOrExit(0, block_size_);
  EraseFlashOrExit(block_size_, block_size_);
  WriteFlashOrExit(0, {buffer_, max_buffer_size_});
  WriteFlashOrExit(block_size_, {buffer_, max_buffer_size_});
}

ErrorCode DatabaseRawSequential::Get(Database::KeyBase& key)
{
  if (key.name_ == nullptr)
  {
    return ErrorCode::ARG_ERR;
  }
  if (std::strlen(key.name_) > MAX_KEY_NAME_LENGTH)
  {
    return ErrorCode::NOT_FOUND;
  }

  auto ans = SearchKey(key.name_);
  if (!ans)
  {
    return ErrorCode::NOT_FOUND;
  }

  KeyInfo key_buffer;
  ReadFlashOrExit(ans, key_buffer);

  if (key.raw_data_.size_ != key_buffer.GetDataSize())
  {
    return ErrorCode::FAILED;
  }

  GetKeyData(ans, key.raw_data_);

  return ErrorCode::OK;
}

void DatabaseRawSequential::InitBlock(BlockType block)
{
  size_t offset = 0;
  if (block == BlockType::BACKUP)
  {
    offset = block_size_;
  }

  EraseFlashOrExit(offset, block_size_);
  WriteFlashOrExit(offset, {buffer_, max_buffer_size_});
}

/**
 * @brief 判断块是否已初始化 / Check if block is initialized.
 * @param block 需要检查的块 / Block to check.
 * @return 如果已初始化返回 true，否则返回 false / Returns true if initialized, false
 * otherwise.
 */
bool DatabaseRawSequential::IsBlockInited(BlockType block)
{
  size_t offset = 0;
  if (block == BlockType::BACKUP)
  {
    offset = block_size_;
  }
  FlashInfo flash_data_;
  ReadFlashOrExit(offset, flash_data_);
  return flash_data_.header == FLASH_HEADER;
}

/**
 * @brief 判断块是否为空 / Check if block is empty.
 * @param block 需要检查的块 / Block to check.
 * @return 如果为空返回 true，否则返回 false / Returns true if empty, false otherwise.
 */
bool DatabaseRawSequential::IsBlockEmpty(BlockType block)
{
  size_t offset = 0;
  if (block == BlockType::BACKUP)
  {
    offset = block_size_;
  }
  FlashInfo flash_data_;
  ReadFlashOrExit(offset, flash_data_);
  return flash_data_.key.GetNameLength() == 0;
}

/**
 * @brief 判断块是否损坏 / Check if block has an error.
 * @param block 需要检查的块 / Block to check.
 * @return 如果损坏返回 true，否则返回 false / Returns true if corrupted, false otherwise.
 */
bool DatabaseRawSequential::IsBlockError(BlockType block)
{
  size_t offset = 0;
  if (block == BlockType::BACKUP)
  {
    offset = block_size_;
  }
  uint8_t checksum_byte = 0;
  ReadFlashOrExit(offset + max_buffer_size_ / sizeof(CHECKSUM_BYTE) - 1, checksum_byte);
  return checksum_byte != CHECKSUM_BYTE;
}

bool DatabaseRawSequential::IsBlockLayoutValid(BlockType block)
{
  const size_t base = (block == BlockType::BACKUP) ? block_size_ : 0U;
  FlashInfo flash_data;
  ReadFlashOrExit(base, flash_data);
  if (flash_data.header != FLASH_HEADER)
  {
    return false;
  }
  if (flash_data.key.GetNameLength() == 0U)
  {
    return (flash_data.key.GetDataSize() == 0U) && !flash_data.key.GetNextKeyExist();
  }

  size_t offset = LibXR::OffsetOf(&FlashInfo::key);
  while (true)
  {
    KeyInfo key;
    ReadFlashOrExit(base + offset, key);
    const size_t name_len = key.GetNameLength();
    const size_t data_size = key.GetDataSize();
    if (name_len == 0U || name_len > MAX_KEY_NAME_LENGTH + 1U)
    {
      return false;
    }
    const size_t entry_prefix = offset + sizeof(KeyInfo) + name_len;
    if (entry_prefix > max_buffer_size_ - 1U ||
        data_size > (max_buffer_size_ - 1U) - entry_prefix)
    {
      return false;
    }
    uint8_t name_nul = 0xFFU;
    ReadFlashOrExit(base + offset + sizeof(KeyInfo) + name_len - 1U, name_nul);
    if (name_nul != 0U)
    {
      return false;
    }
    if (!key.GetNextKeyExist())
    {
      return true;
    }
    const size_t next_offset = entry_prefix + data_size;
    if (next_offset + sizeof(KeyInfo) > max_buffer_size_ - 1U)
    {
      return false;
    }
    offset = next_offset;
  }
}

bool DatabaseRawSequential::HasLastKey(size_t offset)
{
  KeyInfo key;
  ReadFlashOrExit(offset, key);
  return key.GetNextKeyExist();
}

size_t DatabaseRawSequential::GetKeySize(size_t offset)
{
  KeyInfo key;
  ReadFlashOrExit(offset, key);
  return sizeof(KeyInfo) + key.GetNameLength() + key.GetDataSize();
}

size_t DatabaseRawSequential::GetNextKey(size_t offset)
{
  return offset + GetKeySize(offset);
}

size_t DatabaseRawSequential::GetLastKey(BlockType block)
{
  if (IsBlockEmpty(block))
  {
    return 0;
  }

  size_t offset = LibXR::OffsetOf(&FlashInfo::key);
  while (HasLastKey(offset))
  {
    offset = GetNextKey(offset);
  }
  return offset;
}

void DatabaseRawSequential::SetNestKeyExist(size_t offset, bool exist)
{
  KeyInfo key;
  ReadFlashOrExit(offset, key);
  key.SetNextKeyExist(exist);
  LibXR::Memory::FastCopy(buffer_ + offset, &key, sizeof(KeyInfo));
}

bool DatabaseRawSequential::KeyDataCompare(size_t offset, const void* data, size_t size)
{
  KeyInfo key;
  ReadFlashOrExit(offset, key);
  size_t key_data_offset = offset + sizeof(KeyInfo) + key.GetNameLength();
  uint8_t data_buffer;
  for (size_t i = 0; i < size; i++)
  {
    ReadFlashOrExit(key_data_offset + i, data_buffer);
    if (data_buffer != ((uint8_t*)data)[i])
    {
      return true;
    }
  }
  return false;
}

bool DatabaseRawSequential::KeyNameCompare(size_t offset, const char* name)
{
  KeyInfo key;
  ReadFlashOrExit(offset, key);
  for (size_t i = 0; i < key.GetNameLength(); i++)
  {
    uint8_t data_buffer;
    ReadFlashOrExit(offset + sizeof(KeyInfo) + i, data_buffer);
    if (data_buffer != static_cast<uint8_t>(name[i]))
    {
      return true;
    }
  }
  return false;
}

ErrorCode DatabaseRawSequential::AddKey(const char* name, const void* data, size_t size)
{
  if (name == nullptr)
  {
    return ErrorCode::ARG_ERR;
  }
  const size_t name_str_len = std::strlen(name);
  if (name_str_len > MAX_KEY_NAME_LENGTH || size > MAX_DATA_SIZE)
  {
    return ErrorCode::ARG_ERR;
  }
  if (auto ans = SearchKey(name))
  {
    return SetKey(ans, data, size);
  }

  const uint32_t NAME_LEN = static_cast<uint32_t>(name_str_len + 1U);
  size_t last_key_offset = GetLastKey(BlockType::MAIN);
  size_t key_buf_offset =
      last_key_offset ? GetNextKey(last_key_offset) : LibXR::OffsetOf(&FlashInfo::key);

  const size_t entry_prefix = key_buf_offset + sizeof(KeyInfo) + NAME_LEN;
  if (entry_prefix >= max_buffer_size_ || size > (max_buffer_size_ - 1U) - entry_prefix)
  {
    return ErrorCode::FULL;
  }

  size_t data_ptr_offset = key_buf_offset + sizeof(KeyInfo);
  LibXR::Memory::FastCopy(buffer_ + data_ptr_offset, name, NAME_LEN);
  LibXR::Memory::FastCopy(buffer_ + data_ptr_offset + NAME_LEN, data, size);

  KeyInfo key_buf = {0, static_cast<uint8_t>(NAME_LEN), static_cast<uint32_t>(size)};
  LibXR::Memory::FastCopy(buffer_ + key_buf_offset, &key_buf, sizeof(KeyInfo));
  if (last_key_offset)
  {
    SetNestKeyExist(last_key_offset, 1);
  }

  Save();
  return ErrorCode::OK;
}

ErrorCode DatabaseRawSequential::SetKey(const char* name, const void* data, size_t size)
{
  if (name == nullptr || std::strlen(name) > MAX_KEY_NAME_LENGTH || size > MAX_DATA_SIZE)
  {
    return ErrorCode::ARG_ERR;
  }
  if (size_t key_offset = SearchKey(name))
  {
    return SetKey(key_offset, data, size);
  }
  return ErrorCode::FAILED;
}

ErrorCode DatabaseRawSequential::SetKey(size_t offset, const void* data, size_t size)
{
  DEV_ASSERT(offset != 0);

  KeyInfo key;
  ReadFlashOrExit(offset, key);

  if (key.GetDataSize() == size)
  {
    if (KeyDataCompare(offset, data, size))
    {
      LibXR::Memory::FastCopy(buffer_ + offset + sizeof(KeyInfo) + key.GetNameLength(),
                              data, size);
      Save();
    }
    return ErrorCode::OK;
  }

  return ErrorCode::FAILED;
}

ErrorCode DatabaseRawSequential::GetKeyData(size_t offset, RawData data)
{
  KeyInfo key;
  ReadFlashOrExit(offset, key);
  if (key.GetDataSize() > data.size_)
  {
    return ErrorCode::FAILED;
  }
  auto data_offset = offset + sizeof(KeyInfo) + key.GetNameLength();
  ReadFlashOrExit(data_offset, {data.addr_, key.GetDataSize()});
  return ErrorCode::OK;
}

size_t DatabaseRawSequential::SearchKey(const char* name)
{
  if (IsBlockEmpty(BlockType::MAIN))
  {
    return 0;
  }

  size_t key_offset = LibXR::OffsetOf(&FlashInfo::key);
  while (true)
  {
    if (KeyNameCompare(key_offset, name) == 0)
    {
      return key_offset;
    }
    if (!HasLastKey(key_offset))
    {
      break;
    }
    key_offset = GetNextKey(key_offset);
  }
  return 0;
}
