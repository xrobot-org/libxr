// 键级操作：地址计算、比较、逻辑追加与掉电安全链接（写键头/名/数据 -> 清 uninit ->
// 标旧键失效 -> 清前驱 no_next_key；Init() 补链或丢弃未提交键）。
// Key ops: address math, compare, append, power-safe linking (header/name/data -> clear
// uninit -> mark old dead -> clear prev no_next_key; Init() links/drops).

/// @brief 计算键数据区起始偏移 / Compute payload start offset
size_t GetKeyData(size_t offset)
{
  KeyInfo key;
  ReadFlashOrExit(offset, key);
  return offset + AlignSize(sizeof(KeyInfo)) + AlignSize(key.GetNameLength());
}

/// @brief 计算键名区起始偏移 / Compute key-name start offset
size_t GetKeyName(size_t offset) { return offset + AlignSize(sizeof(KeyInfo)); }

/// @brief 计算键总占用字节数 / Compute total byte span of a key
size_t GetKeySpan(const KeyInfo& key)
{
  return AlignSize(sizeof(KeyInfo)) + AlignSize(key.GetNameLength()) +
         AlignSize(key.GetDataSize());
}

/// @brief 读取键头并计算总占用字节数 / Read key header and compute byte span
size_t GetKeySize(size_t offset)
{
  KeyInfo key;
  ReadFlashOrExit(offset, key);
  return GetKeySpan(key);
}

/// @brief 计算下一键起始偏移 / Compute next key offset
size_t GetNextKey(size_t offset) { return offset + GetKeySize(offset); }

/// @brief 判断键是否已提交且有效 / Check whether key is committed and live
static bool IsKeyLive(const KeyInfo& key)
{
  return BlockBoolUtil<MinWriteSize>::ReadFlag(key.available_flag) &&
         !BlockBoolUtil<MinWriteSize>::ReadFlag(key.uninit);
}

/// @brief 将键头标志写成 false（已非擦除态则跳过） / Clear key flag (skip if already
/// written)
void ClearKeyFlag(size_t key_offset, BlockBoolData<MinWriteSize> KeyInfo::* flag)
{
  const size_t flag_offset = key_offset + LibXR::OffsetOf(flag);
  BlockBoolData<MinWriteSize> value;
  ReadFlashOrExit(flag_offset, value);
  if (!BlockBoolUtil<MinWriteSize>::ReadFlag(value))
  {
    return;
  }
  BlockBoolUtil<MinWriteSize>::SetFlag(value, false);
  WriteFlashOrExit(flag_offset, value);
}

/// @brief 将新键接入链尾（链尾为哨兵时先清 available_flag） / Link new key after
/// chain tail (clear sentinel available_flag first if empty)
void LinkKey(BlockType block, size_t last_key_offset)
{
  if (last_key_offset == GetSentinelOffset(block))
  {
    ClearKeyFlag(last_key_offset, &KeyInfo::available_flag);
  }
  ClearKeyFlag(last_key_offset, &KeyInfo::no_next_key);
}

/// @brief 写入未提交键头（标志保持擦除态） / Write uncommitted key header (flags stay
/// erased)
void WriteKeyHeader(size_t key_offset, size_t name_len, size_t size)
{
  KeyInfo key;
  key.SetNameLength(static_cast<uint8_t>(name_len));
  key.SetDataSize(static_cast<uint32_t>(size));
  const uint32_t raw_info = key.raw_info;
  WriteFlashOrExit(key_offset + LibXR::OffsetOf(&KeyInfo::raw_info), raw_info);
}

/// @brief 沿链表前进到下一键（到尾或越界返回 false） / Advance to next chain key
/// (false at end or out of bounds)
bool NextChainKey(BlockType block, size_t& key_offset, KeyInfo& key)
{
  if (BlockBoolUtil<MinWriteSize>::ReadFlag(key.no_next_key))
  {
    return false;
  }

  const size_t limit = GetBlockOffset(block) + GetChecksumOffset();
  const size_t next_offset = key_offset + GetKeySpan(key);
  if (next_offset + AlignSize(sizeof(KeyInfo)) > limit)
  {
    return false;
  }

  KeyInfo next_key;
  ReadFlashOrExit(next_offset, next_key);
  if (next_offset + GetKeySpan(next_key) > limit)
  {
    return false;
  }

  key_offset = next_offset;
  key = next_key;
  return true;
}

/// @brief 定位块内链尾键偏移（空链返回哨兵偏移） / Locate last key in chain (sentinel
/// if empty)
size_t GetLastKey(BlockType block)
{
  size_t key_offset = GetSentinelOffset(block);
  KeyInfo key;
  ReadFlashOrExit(key_offset, key);
  while (NextChainKey(block, key_offset, key))
  {
  }
  return key_offset;
}

/// @brief 比较存储数据与给定数据是否不同 / Return true if stored payload differs
bool KeyDataCompare(size_t offset, const void* data, size_t size)
{
  size_t key_data_offset = GetKeyData(offset);
  uint8_t data_buffer = 0;
  for (size_t i = 0; i < size; i++)
  {
    ReadFlashOrExit(key_data_offset + i, data_buffer);
    if (data_buffer != (reinterpret_cast<const uint8_t*>(data))[i])
    {
      return true;
    }
  }
  return false;
}

/// @brief 比较存储键名与给定名称是否不同 / Return true if stored key name differs
bool KeyNameCompare(size_t offset, const char* name)
{
  KeyInfo key;
  ReadFlashOrExit(offset, key);
  const size_t expected_len = std::strlen(name) + 1U;
  if (key.GetNameLength() != expected_len)
  {
    return true;
  }
  for (size_t i = 0; i < expected_len; i++)
  {
    uint8_t data_buffer = 0;
    ReadFlashOrExit(offset + AlignSize(sizeof(KeyInfo)) + i, data_buffer);
    if (data_buffer != static_cast<uint8_t>(name[i]))
    {
      return true;
    }
  }
  return false;
}

/// @brief 检查键名非空且以 `\0` 结尾（过滤旧版掉电留下的全 0xFF 键名） /
/// Check key name is non-empty and `\0`-terminated (drops old power-loss 0xFF names)
bool IsKeyNameTerminated(size_t key_offset, const KeyInfo& key)
{
  const size_t name_len = key.GetNameLength();
  if (name_len == 0)
  {
    return false;
  }
  uint8_t last_byte = 0xFF;
  ReadFlashOrExit(GetKeyName(key_offset) + name_len - 1, last_byte);
  return last_byte == 0;
}

/// @brief 在主块按名称查找有效键，返回偏移或 0（超阈值回收留待 Init()） / Find live
/// key in main block (0 if not found; threshold recycle deferred to Init())
size_t SearchKey(const char* name)
{
  size_t key_offset = GetSentinelOffset(BlockType::MAIN);
  KeyInfo key;
  ReadFlashOrExit(key_offset, key);

  while (NextChainKey(BlockType::MAIN, key_offset, key))
  {
    if (!IsKeyLive(key))
    {
      continue;
    }
    if (!KeyNameCompare(key_offset, name))
    {
      return key_offset;
    }
  }
  return 0;
}

/// @brief 确保主块尾部空间足够（必要时回收），否则返回 FULL / Ensure space at main
/// tail (recycle if needed), or return FULL
ErrorCode ReserveKey(size_t name_len, size_t size, size_t& last_key_offset)
{
  const size_t needed =
      AlignSize(sizeof(KeyInfo)) + AlignSize(name_len) + AlignSize(size);
  if (AvailableSize() < needed)
  {
    Recycle();
    if (AvailableSize() < needed)
    {
      return ErrorCode::FULL;
    }
  }
  last_key_offset = GetLastKey(BlockType::MAIN);
  return ErrorCode::OK;
}

/// @brief 按名称新增键 / Add one key by name
ErrorCode AddKey(const char* name, const void* data, size_t size)
{
  if (name == nullptr || (size > 0U && data == nullptr))
  {
    return ErrorCode::ARG_ERR;
  }
  const size_t name_str_len = std::strlen(name);
  if (name_str_len > MAX_KEY_NAME_LENGTH || size > MAX_DATA_SIZE)
  {
    return ErrorCode::ARG_ERR;
  }
  if (const size_t existing_offset = SearchKey(name))
  {
    return SetKeyAt(existing_offset, name, data, size, true);
  }

  const size_t name_len = name_str_len + 1U;
  size_t last_key_offset = 0;
  const ErrorCode ec = ReserveKey(name_len, size, last_key_offset);
  if (ec != ErrorCode::OK)
  {
    return ec;
  }

  const size_t key_offset = GetNextKey(last_key_offset);
  WriteKeyHeader(key_offset, name_len, size);
  WriteFlashOrExit(GetKeyName(key_offset),
                   {reinterpret_cast<const uint8_t*>(name), name_len});
  WriteFlashOrExit(GetKeyData(key_offset),
                   {reinterpret_cast<const uint8_t*>(data), size});
  ClearKeyFlag(key_offset, &KeyInfo::uninit);
  LinkKey(BlockType::MAIN, last_key_offset);
  return ErrorCode::OK;
}

/// @brief 逻辑更新同尺寸键（新键提交后再标旧键失效，尺寸不匹配返回 FAILED） /
/// Logical same-size key update (marks old dead after commit; size mismatch -> FAILED)
ErrorCode SetKeyAt(size_t key_offset, const char* name, const void* data, size_t size,
                   bool recycle)
{
  KeyInfo key;
  ReadFlashOrExit(key_offset, key);
  if (key.GetDataSize() != size)
  {
    return ErrorCode::FAILED;
  }
  if (!KeyDataCompare(key_offset, data, size))
  {
    return ErrorCode::OK;
  }

  const size_t name_len = key.GetNameLength();
  if (AvailableSize() <
      AlignSize(sizeof(KeyInfo)) + AlignSize(name_len) + AlignSize(size))
  {
    if (!recycle)
    {
      return ErrorCode::FULL;
    }
    Recycle();
    const size_t relocated_offset = SearchKey(name);
    if (!relocated_offset)
    {
      return ErrorCode::FAILED;
    }
    return SetKeyAt(relocated_offset, name, data, size, false);
  }

  const size_t last_key_offset = GetLastKey(BlockType::MAIN);
  const size_t new_key_offset = GetNextKey(last_key_offset);
  WriteKeyHeader(new_key_offset, name_len, size);
  CopyFlashData(GetKeyName(new_key_offset), GetKeyName(key_offset), name_len);
  WriteFlashOrExit(GetKeyData(new_key_offset),
                   {reinterpret_cast<const uint8_t*>(data), size});
  ClearKeyFlag(new_key_offset, &KeyInfo::uninit);
  ClearKeyFlag(key_offset, &KeyInfo::available_flag);
  LinkKey(BlockType::MAIN, last_key_offset);
  return ErrorCode::OK;
}

ErrorCode SetKey(const char* name, const void* data, size_t size)
{
  if (name == nullptr || (size > 0U && data == nullptr) ||
      std::strlen(name) > MAX_KEY_NAME_LENGTH || size > MAX_DATA_SIZE)
  {
    return ErrorCode::ARG_ERR;
  }
  const size_t key_offset = SearchKey(name);
  if (!key_offset)
  {
    return ErrorCode::FAILED;
  }
  return SetKeyAt(key_offset, name, data, size, true);
}

/// @brief 补链尾已提交但未链接的键（提交后链接前掉电恢复用） / Link committed unlinked
/// key at chain tail (power-loss recovery)
bool CompleteUnlinkedKey(size_t last_key_offset, size_t key_offset, size_t& dead_keys)
{
  const size_t checksum_offset = GetChecksumOffset();
  if (key_offset + AlignSize(sizeof(KeyInfo)) > checksum_offset)
  {
    return false;
  }

  KeyInfo key;
  ReadFlashOrExit(key_offset, key);
  const size_t end_offset = key_offset + GetKeySpan(key);
  if (!BlockBoolUtil<MinWriteSize>::ReadFlag(key.no_next_key) || !IsKeyLive(key) ||
      end_offset > checksum_offset || !IsKeyNameTerminated(key_offset, key) ||
      !IsErased(end_offset, checksum_offset))
  {
    return false;
  }

  char name[0x80] = {};
  ReadFlashOrExit(GetKeyName(key_offset), RawData(name, key.GetNameLength()));
  const size_t old_offset = SearchKey(name);
  if (old_offset != 0)
  {
    KeyInfo old_key;
    ReadFlashOrExit(old_offset, old_key);
    if (old_key.GetDataSize() != key.GetDataSize())
    {
      return false;
    }
    ClearKeyFlag(old_offset, &KeyInfo::available_flag);
    dead_keys++;
  }

  LinkKey(BlockType::MAIN, last_key_offset);
  return true;
}

/// @brief 启动时检查主块链表并修复掉电残留（补链或回收重建） / Check main chain at
/// startup and repair power-loss leftovers (link or recycle)
void RepairMainChain()
{
  size_t key_offset = GetSentinelOffset(BlockType::MAIN);
  KeyInfo key;
  ReadFlashOrExit(key_offset, key);
  size_t dead_keys = 0;
  while (NextChainKey(BlockType::MAIN, key_offset, key))
  {
    if (!IsKeyLive(key))
    {
      dead_keys++;
    }
  }

  const bool chain_complete = BlockBoolUtil<MinWriteSize>::ReadFlag(key.no_next_key);
  const size_t tail_offset = key_offset + GetKeySpan(key);
  if (chain_complete && IsErased(tail_offset, GetChecksumOffset()))
  {
    if (dead_keys > recycle_threshold_)
    {
      Recycle();
    }
    return;
  }

  if (chain_complete && CompleteUnlinkedKey(key_offset, tail_offset, dead_keys))
  {
    if (dead_keys > recycle_threshold_)
    {
      Recycle();
    }
    return;
  }

  // Recycle() 只在整理后的键加上 CRC 单元放不下时返回 FULL，而链尾之后的残留至少占一个
  // 键头，不小于 CRC 单元，所以需要清理残留时回收总能进行。
  // Recycle() returns FULL only when the compacted keys plus the CRC unit do not fit,
  // and leftovers after the chain take at least one key header, no smaller than the CRC
  // unit, so a recycle can always run when leftovers have to be cleared.
  Recycle();
}
