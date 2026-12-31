/**
 * @brief 获取键值（`OK` / `NOT_FOUND` / `FAILED` 尺寸不匹配 / `ARG_ERR`） /
 *        Get key value (`OK`, `NOT_FOUND`, `FAILED` on size mismatch, `ARG_ERR`)
 */
ErrorCode Get(Database::KeyBase& key) override
{
  if (key.name_ == nullptr ||
      (key.raw_data_.size_ > 0U && key.raw_data_.addr_ == nullptr))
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

  ReadFlashOrExit(GetKeyData(ans), key.raw_data_);

  return ErrorCode::OK;
}

/// @brief 更新键值（`OK` / `ARG_ERR` / `FAILED` / `FULL`） / Set key value (`OK`,
/// `ARG_ERR`, `FAILED`, `FULL`)
ErrorCode Set(KeyBase& key, RawData data) override
{
  return SetKey(key.name_, data.addr_, data.size_);
}

/// @brief 添加新键（`OK` / `ARG_ERR` / `FULL` / `FAILED` 尺寸冲突） / Add key (`OK`,
/// `ARG_ERR`, `FULL`, `FAILED` on size mismatch)
ErrorCode Add(KeyBase& key) override
{
  return AddKey(key.name_, key.raw_data_.addr_, key.raw_data_.size_);
}

/// @brief 构造并初始化 Flash 数据库 / Construct and initialize Flash database
explicit DatabaseRaw(Flash& flash, size_t recycle_threshold = 128)
    : recycle_threshold_(recycle_threshold), flash_(flash)
{
  ASSERT(flash.MinEraseSize() * 2 <= flash_.Size());
  ASSERT(flash_.MinWriteSize() <= MinWriteSize);
  auto block_num = static_cast<size_t>(flash_.Size() / flash.MinEraseSize());
  block_size_ = block_num / 2 * flash.MinEraseSize();
  Init();
}

/**
 * @brief 初始化存储区：恢复完整备份、初始化无效主块并修复链表 / Initialize storage:
 *        restore complete backup, init invalid main block, and repair chain
 */
void Init()
{
  size_t used_size = 0;
  if (IsBackupComplete(used_size) ||
      (!IsBlockValid(BlockType::MAIN) && IsBackupRestorable(used_size)))
  {
    EraseFlashOrExit(0, block_size_);
    CopyBlockPrefixAndChecksum(BlockType::MAIN, BlockType::BACKUP, used_size);
    PrepareBackup();
  }
  else
  {
    if (!IsBlockValid(BlockType::MAIN))
    {
      InitBlock(BlockType::MAIN);
    }
    if (IsBlockValid(BlockType::BACKUP) && !IsBlockEmpty(BlockType::BACKUP))
    {
      PrepareBackup();
    }
  }

  RepairMainChain();
}

/// @brief 清空主备块并重新初始化为空数据库 / Clear and re-initialize empty database
void Restore()
{
  InitBlock(BlockType::MAIN);
  PrepareBackup();
}

/**
 * @brief 整理主块有效键到备份块并回写（放不下时直接返回 `FULL` 且不写入） /
 *        Compact live keys via backup block and rewrite main (`FULL` without write)
 */
ErrorCode Recycle()
{
  size_t used_size = LibXR::OffsetOf(&FlashInfo::key) + AlignSize(sizeof(KeyInfo));
  size_t key_offset = GetSentinelOffset(BlockType::MAIN);
  KeyInfo key;
  ReadFlashOrExit(key_offset, key);
  while (NextChainKey(BlockType::MAIN, key_offset, key))
  {
    if (IsKeyLive(key) && IsKeyNameTerminated(key_offset, key))
    {
      used_size += GetKeySpan(key);
    }
  }
  if (used_size + GetCrcSize() > GetChecksumOffset())
  {
    return ErrorCode::FULL;
  }

  if (!IsBackupPrepared())
  {
    PrepareBackup();
  }

  size_t backup_last_key = GetSentinelOffset(BlockType::BACKUP);
  key_offset = GetSentinelOffset(BlockType::MAIN);
  ReadFlashOrExit(key_offset, key);
  while (NextChainKey(BlockType::MAIN, key_offset, key))
  {
    if (!IsKeyLive(key) || !IsKeyNameTerminated(key_offset, key))
    {
      continue;
    }

    const size_t new_key_offset = GetNextKey(backup_last_key);
    WriteKeyHeader(new_key_offset, key.GetNameLength(), key.GetDataSize());
    CopyFlashData(GetKeyName(new_key_offset), GetKeyName(key_offset),
                  key.GetNameLength());
    CopyFlashData(GetKeyData(new_key_offset), GetKeyData(key_offset), key.GetDataSize());
    ClearKeyFlag(new_key_offset, &KeyInfo::uninit);
    LinkKey(BlockType::BACKUP, backup_last_key);
    backup_last_key = new_key_offset;
  }
  DEV_ASSERT(GetNextKey(backup_last_key) - block_size_ == used_size);

  const uint32_t crc = GetBackupCrc(used_size);
  WriteFlashOrExit(GetBlockOffset(BlockType::BACKUP) + used_size, crc);
  WriteBlockChecksum(BlockType::BACKUP);

  EraseFlashOrExit(0, block_size_);
  CopyBlockPrefixAndChecksum(BlockType::MAIN, BlockType::BACKUP, used_size);

  PrepareBackup();

  return ErrorCode::OK;
}
