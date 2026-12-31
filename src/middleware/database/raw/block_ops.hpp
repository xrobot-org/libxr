// 块级操作：块头、尾校验、空块初始化、损坏判断、已用空间与块间前缀复制。
// Block ops: headers, trailing checksum, empty init, validation, used size, copy.

/// @brief 主块剩余可写空间（不含尾校验） / Available bytes in main block
size_t AvailableSize() { return GetChecksumOffset() - GetUsedBlockSize(BlockType::MAIN); }

/// @brief 获取块起始偏移 / Get block start offset
size_t GetBlockOffset(BlockType block)
{
  return block == BlockType::BACKUP ? block_size_ : 0;
}

/// @brief 获取块尾校验区起始偏移 / Get trailing checksum offset
size_t GetChecksumOffset() { return block_size_ - GetChecksumSize(); }

/// @brief 获取块尾校验区字节数 / Get trailing checksum size
size_t GetChecksumSize() { return AlignSize(sizeof(CHECKSUM_BYTE)); }

/// @brief 擦除块并写入块头与空哨兵（不写尾校验） / Erase block and write header + empty
/// sentinel (no trailing checksum)
void WriteEmptyBlockPrefix(BlockType block)
{
  const size_t offset = GetBlockOffset(block);
  EraseFlashOrExit(offset, block_size_);

  FlashInfo info;  // padding filled with 0xFF by constructor
  info.header = FLASH_HEADER;
  KeyInfo& tmp_key = info.key;
  BlockBoolUtil<MinWriteSize>::SetFlag(tmp_key.no_next_key, true);
  BlockBoolUtil<MinWriteSize>::SetFlag(tmp_key.available_flag, true);
  BlockBoolUtil<MinWriteSize>::SetFlag(tmp_key.uninit, false);
  tmp_key.SetNameLength(0);
  tmp_key.SetDataSize(0);
  WriteFlashOrExit(offset, {reinterpret_cast<uint8_t*>(&info), sizeof(FlashInfo)});
}

/// @brief 写入块尾校验 / Write trailing checksum
void WriteBlockChecksum(BlockType block)
{
  WriteFlashOrExit(GetBlockOffset(block) + GetChecksumOffset(),
                   {&CHECKSUM_BYTE, sizeof(CHECKSUM_BYTE)});
}

/// @brief 初始化为空数据库块（块头 + 空哨兵 + 尾校验） / Initialize empty database
/// block
void InitBlock(BlockType block)
{
  WriteEmptyBlockPrefix(block);
  WriteBlockChecksum(block);
}

/// @brief 准备备份块用于回收写入（无尾校验） / Prepare backup block for recycle (no
/// trailing checksum)
void PrepareBackup() { WriteEmptyBlockPrefix(BlockType::BACKUP); }

/// @brief 检查备份块是否处于 `PrepareBackup()` 后的全擦除尾部状态 / Check whether
/// backup matches `PrepareBackup()` state up to block end
bool IsBackupPrepared()
{
  const size_t sentinel_offset = GetSentinelOffset(BlockType::BACKUP);
  FlashInfo info;
  ReadFlashOrExit(GetBlockOffset(BlockType::BACKUP), info);
  if (info.header != FLASH_HEADER ||
      !BlockBoolUtil<MinWriteSize>::ReadFlag(info.key.no_next_key) ||
      !BlockBoolUtil<MinWriteSize>::ReadFlag(info.key.available_flag) ||
      info.key.raw_info != 0)
  {
    return false;
  }
  return IsErased(sentinel_offset + AlignSize(sizeof(KeyInfo)),
                  GetBlockOffset(BlockType::BACKUP) + block_size_);
}

/// @brief 获取备份块 CRC 单元字节数 / Get backup CRC unit size
size_t GetCrcSize() { return AlignSize(sizeof(uint32_t)); }

/// @brief 计算备份块前缀的 CRC32 (0xEDB88320) / Compute CRC32 of backup prefix
uint32_t GetBackupCrc(size_t used_size)
{
  uint32_t crc = 0xFFFFFFFFU;
  uint8_t buffer[32];
  const size_t offset = GetBlockOffset(BlockType::BACKUP);
  for (size_t done = 0; done < used_size;)
  {
    const size_t size = LibXR::min<size_t>(sizeof(buffer), used_size - done);
    ReadFlashOrExit(offset + done, RawData(buffer, size));
    for (size_t i = 0; i < size; ++i)
    {
      crc ^= buffer[i];
      for (int bit = 0; bit < 8; ++bit)
      {
        crc = (crc >> 1) ^ (0xEDB88320U & (0U - (crc & 1U)));
      }
    }
    done += size;
  }
  return ~crc;
}

/// @brief 旧版恢复检查：备份块有效、非空且链表完整 / Legacy recovery check: backup
/// valid, non-empty, complete chain
bool IsBackupRestorable(size_t& used_size)
{
  return IsBlockValid(BlockType::BACKUP) && !IsBlockEmpty(BlockType::BACKUP) &&
         TryGetUsedBlockSize(BlockType::BACKUP, used_size);
}

/// @brief 检查备份块是否为完整回收拷贝（含前缀 CRC32 校验） / Check whether backup is
/// a complete recycle copy (prefix CRC32 verified)
bool IsBackupComplete(size_t& used_size)
{
  if (!IsBackupRestorable(used_size) || used_size + GetCrcSize() > GetChecksumOffset())
  {
    return false;
  }
  uint32_t stored_crc = 0;
  ReadFlashOrExit(GetBlockOffset(BlockType::BACKUP) + used_size, stored_crc);
  return stored_crc == GetBackupCrc(used_size);
}

/// @brief 检查块头魔数是否已初始化 / Check if block header magic is valid
bool IsBlockInited(BlockType block)
{
  const size_t offset = GetBlockOffset(block);
  FlashInfo flash_data;
  ReadFlashOrExit(offset, flash_data);
  return flash_data.header == FLASH_HEADER;
}

/// @brief 检查块内是否无用户键（仅含哨兵） / Check if block has no user keys
bool IsBlockEmpty(BlockType block)
{
  const size_t offset = GetBlockOffset(block);
  FlashInfo flash_data;
  ReadFlashOrExit(offset, flash_data);
  return BlockBoolUtil<MinWriteSize>::ReadFlag(flash_data.key.available_flag) == true;
}

/// @brief 检查块尾校验是否损坏 / Check if trailing checksum mismatches
bool IsBlockError(BlockType block)
{
  const size_t offset = GetBlockOffset(block);
  uint32_t checksum = 0;
  ReadFlashOrExit(offset + GetChecksumOffset(), checksum);
  return checksum != CHECKSUM_BYTE;
}

/// @brief 检查块头、尾校验及哨兵是否均合法 / Check if header, checksum, and sentinel are
/// valid
bool IsBlockValid(BlockType block)
{
  if (!IsBlockInited(block) || IsBlockError(block))
  {
    return false;
  }
  KeyInfo sentinel;
  ReadFlashOrExit(GetSentinelOffset(block), sentinel);
  return sentinel.raw_info == 0;
}

/// @brief 获取哨兵键头偏移 / Get sentinel key-header offset
size_t GetSentinelOffset(BlockType block)
{
  return GetBlockOffset(block) + LibXR::OffsetOf(&FlashInfo::key);
}

/// @brief 检查 [offset, end) 是否全为 0xFF 擦除态 / Check if [offset, end) is erased
/// (0xFF)
bool IsErased(size_t offset, size_t end)
{
  uint8_t buffer[32];
  while (offset < end)
  {
    const size_t size = LibXR::min<size_t>(sizeof(buffer), end - offset);
    ReadFlashOrExit(offset, RawData(buffer, size));
    for (size_t i = 0; i < size; ++i)
    {
      if (buffer[i] != 0xFF)
      {
        return false;
      }
    }
    offset += size;
  }
  return true;
}

/// @brief 恢复路径：逐步校验位图与边界并计算已用空间 / Recovery: validate bitmaps/bounds
/// and compute used size
bool TryGetUsedBlockSize(BlockType block, size_t& used_size)
{
  const size_t block_offset = GetBlockOffset(block);
  const size_t checksum_offset = block_offset + GetChecksumOffset();
  size_t key_offset = block_offset + LibXR::OffsetOf(&FlashInfo::key);

  while (true)
  {
    if (key_offset + AlignSize(sizeof(KeyInfo)) > checksum_offset)
    {
      return false;
    }

    KeyInfo key;
    ReadFlashOrExit(key_offset, key);

    // Recovery cannot trust erased or half-written key metadata to bound copies.
    if (!BlockBoolUtil<MinWriteSize>::Valid(key.no_next_key) ||
        !BlockBoolUtil<MinWriteSize>::Valid(key.available_flag) ||
        !BlockBoolUtil<MinWriteSize>::Valid(key.uninit))
    {
      return false;
    }

    const size_t next_key_offset = key_offset + AlignSize(sizeof(KeyInfo)) +
                                   AlignSize(key.GetNameLength()) +
                                   AlignSize(key.GetDataSize());
    if (next_key_offset > checksum_offset)
    {
      return false;
    }

    if (BlockBoolUtil<MinWriteSize>::ReadFlag(key.no_next_key))
    {
      used_size = next_key_offset - block_offset;
      return true;
    }

    key_offset = next_key_offset;
  }
}

/// @brief 计算块当前已用总字节数 / Compute currently used byte span of a block
size_t GetUsedBlockSize(BlockType block)
{
  return GetNextKey(GetLastKey(block)) - GetBlockOffset(block);
}

/// @brief 复制活跃键前缀和块尾校验 / Copy live key prefix and trailing checksum
void CopyBlockPrefixAndChecksum(BlockType dst_block, BlockType src_block,
                                size_t used_size)
{
  const size_t dst_offset = GetBlockOffset(dst_block);
  const size_t src_offset = GetBlockOffset(src_block);
  const size_t checksum_offset = GetChecksumOffset();

  DEV_ASSERT(used_size <= checksum_offset);
  // Only the live key prefix and checksum are needed; erased tail bytes are irrelevant.
  CopyFlashData(dst_offset, src_offset, used_size);
  CopyFlashData(dst_offset + checksum_offset, src_offset + checksum_offset,
                GetChecksumSize());
}
