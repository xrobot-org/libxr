/// @brief 物理块角色（主块/备份块） / Physical block role (main/backup)
enum class BlockType : uint8_t
{
  MAIN = 0,   ///< 主块 / Main block
  BACKUP = 1  ///< 备份块 / Backup block
};

LIBXR_PACKED_BEGIN
/// @brief 按最小写入单元对齐的布尔位图块 / Aligned boolean flag block
template <size_t BlockSize>
struct BlockBoolData
{
  uint8_t data[BlockSize];  ///< 对齐标志字节数组 / Aligned flag byte array
};
LIBXR_PACKED_END

/// @brief 读写对齐布尔位图块的工具 / Helpers for aligned boolean flag blocks
template <size_t BlockSize>
class BlockBoolUtil
{
 public:
  /// @brief 编码布尔值到位图块 / Encode boolean into flag block
  static void SetFlag(BlockBoolData<BlockSize>& obj, bool value)
  {
    Memory::FastSet(obj.data, 0xFF, BlockSize);
    if (!value)
    {
      obj.data[BlockSize - 1] &= 0xF0;
    }
  }

  /// @brief 解码布尔值（仅全 0xFF 为 true；掉电半写读作 false） / Decode boolean (only
  /// all-0xFF is true; torn write reads false)
  static bool ReadFlag(const BlockBoolData<BlockSize>& obj)
  {
    for (size_t i = 0; i < BlockSize; ++i)
    {
      if (obj.data[i] != 0xFF)
      {
        return false;
      }
    }
    return true;
  }

  /// @brief 检查位图编码是否合法 / Check whether flag encoding is valid
  static bool Valid(const BlockBoolData<BlockSize>& obj)
  {
    if (BlockSize == 0)
    {
      return false;
    }

    for (size_t i = 0; i < BlockSize - 1; ++i)
    {
      if (obj.data[i] != 0xFF)
      {
        return false;
      }
    }

    uint8_t last_byte = obj.data[BlockSize - 1];
    if ((last_byte & 0xF0) != 0xF0)
    {
      return false;
    }

    uint8_t last_4bits = last_byte & 0x0F;
    if (!(last_4bits == 0x0F || last_4bits == 0x00))
    {
      return false;
    }

    return true;
  }
};

LIBXR_PACKED_BEGIN
/// @brief 键头元数据（7 位 nameLength + 25 位 dataSize） / Key header metadata
struct KeyInfo
{
  BlockBoolData<MinWriteSize> no_next_key;     ///< 是否为链尾 / Whether last key
  BlockBoolData<MinWriteSize> available_flag;  ///< 是否有效 / Whether live
  BlockBoolData<MinWriteSize> uninit;          ///< 是否未提交 / Whether uncommitted

  uint32_t raw_info = 0;  ///< [31:25] nameLength, [24:0] dataSize

  KeyInfo()
  {
    BlockBoolUtil<MinWriteSize>::SetFlag(no_next_key, true);
    BlockBoolUtil<MinWriteSize>::SetFlag(available_flag, true);
    BlockBoolUtil<MinWriteSize>::SetFlag(uninit, true);
  }

  /// @brief 设置键名长度 / Set key name length
  void SetNameLength(uint8_t len)
  {
    raw_info = (raw_info & 0x01FFFFFF) | ((len & 0x7F) << 25);
  }

  /// @brief 获取键名长度 / Get key name length
  uint8_t GetNameLength() const { return (raw_info >> 25) & 0x7F; }

  /// @brief 设置数据大小 / Set data size
  void SetDataSize(uint32_t size)
  {
    raw_info = (raw_info & 0xFE000000) | (size & 0x01FFFFFF);
  }

  /// @brief 获取数据大小 / Get data size
  uint32_t GetDataSize() const { return raw_info & 0x01FFFFFF; }
};
LIBXR_PACKED_END

LIBXR_PACKED_BEGIN
/// @brief Flash 块头与首哨兵结构 / Flash block header and leading sentinel
struct FlashInfo
{
  FlashInfo()
  {
    header = 0xFFFFFFFF;
    Memory::FastSet(padding, 0xFF, MinWriteSize);
  }

  union
  {
    uint32_t header;                ///< 块头签名 / Block header signature
    uint8_t padding[MinWriteSize];  ///< 最小写入单元填充 / Min-write-unit padding
  };
  KeyInfo key;  ///< 哨兵键头 / Leading sentinel key header
};
LIBXR_PACKED_END
