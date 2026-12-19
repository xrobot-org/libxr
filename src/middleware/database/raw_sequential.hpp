#pragma once

#include <cstdint>
#include <cstring>

#include "flash.hpp"
#include "interface.hpp"

namespace LibXR
{

/**
 * @brief 适用于不支持逆序写入的 Flash 存储的数据库实现
 *        Database implementation for Flash storage that does not support reverse
 * writing.
 *
 * 此类管理 Flash 内存区域中的键值存储，其中数据只能顺序写入。
 * 它维护一个备份系统，以防止数据损坏。
 * This class manages key-value storage in a Flash memory region where
 * data can only be written sequentially. It maintains a backup system
 * to prevent data corruption.
 *
 * @note 若底层 Flash 读写擦失败，当前实现视为不可恢复故障并直接触发 `REQUIRE`。
 *       If the underlying Flash read, write, or erase operation fails, the
 *       current implementation treats it as an unrecoverable fault and triggers
 *       `REQUIRE` immediately.
 */
class DatabaseRawSequential : public Database
{
 public:
  /// 允许的最大键名字符串长度（不含结尾 `\0`，7 位长度字段最大编码 127 字节）
  /// Maximum key-name string length excluding trailing `\0` (7-bit field encodes up to
  /// 127 bytes).
  static constexpr size_t MAX_KEY_NAME_LENGTH = 126U;

  /**
   * @brief 构造函数，初始化 Flash 存储和缓冲区
   *        Constructor initializing Flash storage and buffer.
   *
   * @param flash 目标 Flash 存储设备 / Target Flash storage device.
   * @param max_buffer_size 最大缓冲区大小，默认 256 字节
   *        Maximum buffer size, default is 256 bytes.
   *
   * @note 包含动态内存分配。
   *       Contains dynamic memory allocation.
   * @note `max_buffer_size` 须大于 `sizeof(FlashInfo)`，不超过单个分区块大小
   *       `(block_num / 2) * flash.MinEraseSize()`（其中 `block_num = flash.Size() /
   *       flash.MinEraseSize() >= 2`），且满足底层 Flash 的写入对齐与长度要求（例如按
   *       `flash.MinWriteSize()` 对齐）；重开已有镜像时须使用与创建时相同的
   *       `max_buffer_size`，否则因尾标记或跨度不兼容可能导致镜像校验失败并重新初始化。
   *       `max_buffer_size` must exceed `sizeof(FlashInfo)`, not exceed one partition
   *       block size `(block_num / 2) * flash.MinEraseSize()` (where
   *       `block_num = flash.Size() / flash.MinEraseSize() >= 2`), and satisfy the
   *       underlying Flash write alignment/granularity requirements (e.g., multiple of
   *       `flash.MinWriteSize()` when required); reopening an existing image must use
   *       the same `max_buffer_size` as when created, otherwise incompatible trailing
   *       markers or record spans may fail validation and re-initialize the database.
   */
  explicit DatabaseRawSequential(Flash& flash, size_t max_buffer_size = 256);

  /**
   * @brief 析构函数，释放内部缓冲区 / Destructor releasing the internal buffer.
   */
  ~DatabaseRawSequential();

  /// 禁止拷贝构造 / Copy construction disabled.
  DatabaseRawSequential(const DatabaseRawSequential&) = delete;
  /// 禁止拷贝赋值 / Copy assignment disabled.
  DatabaseRawSequential& operator=(const DatabaseRawSequential&) = delete;

  /**
   * @brief 初始化数据库存储区，确保主备块正确
   *        Initialize database storage, ensuring main and backup blocks are valid.
   */
  void Init();

  /**
   * @brief 保存当前缓冲区内容到 Flash
   *        Save the current buffer content to Flash.
   */
  void Save();

  /**
   * @brief 从 Flash 加载数据到缓冲区
   *        Load data from Flash into the buffer.
   */
  void Load();

  /**
   * @brief 还原存储数据，清空 Flash 区域
   *        Restore storage data, clearing Flash memory area.
   */
  void Restore();

  /**
   * @brief 获取数据库中的键值
   *        Retrieve the key's value from the database.
   * @param key 需要获取的键 / Key to retrieve.
   * @return 找到且记录大小与键一致时返回 `ErrorCode::OK`；键不存在或键名超过
   *         `MAX_KEY_NAME_LENGTH` 返回 `ErrorCode::NOT_FOUND`；记录大小与键不一致返回
   *         `ErrorCode::FAILED`；键名为空指针或正长度配合空数据指针返回
   *         `ErrorCode::ARG_ERR`（`{nullptr, 0}` 合法）。
   *         Returns `ErrorCode::OK` if found with a matching size, `ErrorCode::NOT_FOUND`
   *         if absent or name exceeds `MAX_KEY_NAME_LENGTH`, `ErrorCode::FAILED` if the
   *         stored size differs, and `ErrorCode::ARG_ERR` if `key.name_` is null or
   *         `key.raw_data_.size_ > 0` with null `addr_` (`{nullptr, 0}` is valid).
   * @note 对空指针键名返回 `ErrorCode::ARG_ERR` 时，`Database::Key` 构造函数不会调用
   *       `Add()`，而是直接使用默认值。
   *       When `Get()` returns `ErrorCode::ARG_ERR` for a null key name, `Database::Key`
   *       constructors keep the default value without invoking `Add()`.
   */
  ErrorCode Get(Database::KeyBase& key) override;

  /**
   * @brief 设置数据库中的键值
   *        Set the key's value in the database.
   * @param key 目标键 / Target key.
   * @param data 需要存储的新值 / New value to store.
   * @return 成功返回 `ErrorCode::OK`；键名为空指针、长度超限、数据尺寸超限或正长度配合
   *         空数据指针返回 `ErrorCode::ARG_ERR`（`{nullptr, 0}`
   * 合法）；键不存在或尺寸不匹配 返回 `ErrorCode::FAILED`。 Returns `ErrorCode::OK` on
   * success, `ErrorCode::ARG_ERR` if `key.name_` is null or exceeds
   * `MAX_KEY_NAME_LENGTH`, `data.size_` exceeds format limits, or `data.size_ > 0` with
   * null `data.addr_` (`{nullptr, 0}` is valid), and `ErrorCode::FAILED` if missing or
   * size mismatches.
   */
  ErrorCode Set(KeyBase& key, RawData data) override
  {
    return SetKey(key.name_, data.addr_, data.size_);
  }

  /**
   * @brief 添加新键到数据库
   *        Add a new key to the database.
   * @param key 需要添加的键 / Key to add.
   * @return 成功返回 `ErrorCode::OK`；键名为空指针、长度超限、数据尺寸超限或正长度配合
   *         空数据指针返回 `ErrorCode::ARG_ERR`（`{nullptr, 0}`
   * 合法）；缓冲区空间不足返回 `ErrorCode::FULL`；同名已存在且尺寸不同返回
   * `ErrorCode::FAILED`。 Returns `ErrorCode::OK` on success, `ErrorCode::ARG_ERR` if
   * `key.name_` is null or exceeds `MAX_KEY_NAME_LENGTH`, payload exceeds format limits,
   * or `size > 0` with null `addr_` (`{nullptr, 0}` is valid), `ErrorCode::FULL` if the
   * buffer is full, and `ErrorCode::FAILED` if an existing key has a different size.
   */
  ErrorCode Add(KeyBase& key) override
  {
    return AddKey(key.name_, key.raw_data_.addr_, key.raw_data_.size_);
  }

 private:
  /**
   * @brief 存储块类型 / Storage block type.
   */
  enum class BlockType : uint8_t
  {
    MAIN = 0,   ///< 主块 / Main block.
    BACKUP = 1  ///< 备份块 / Backup block.
  };

  LIBXR_PACKED_BEGIN
  /**
   * @brief 键信息结构，存储键的元数据
   *        Structure containing key metadata.
   */
  struct KeyInfo
  {
    uint32_t raw_data;  ///< 1 位后继键标志、7 位键名长度、24 位数据长度
                        ///< 1-bit next-key flag, 7-bit name length, 24-bit payload size.

    /**
     * @brief 构造一个擦除态键头 / Construct one erased-state key header.
     */
    KeyInfo();

    /**
     * @brief 构造一个指定元数据的键头
     *        Construct one key header with explicit metadata.
     * @param next_key 是否还有后继键 / Whether another key follows this one.
     * @param name_length 键名长度 / Key name length.
     * @param data_size 数据字节数 / Payload size in bytes.
     */
    KeyInfo(bool next_key, uint8_t name_length, uint32_t data_size);

    /**
     * @brief 设置是否存在后继键 / Set whether another key follows.
     * @param value 是否存在后继键 / Whether another key follows.
     */
    void SetNextKeyExist(bool value);

    /**
     * @brief 获取是否存在后继键 / Get whether another key follows.
     * @return 若存在后继键则返回 `true`
     *         Returns `true` when another key follows.
     */
    bool GetNextKeyExist() const;

    /**
     * @brief 设置键名长度 / Set the key name length.
     * @param len 键名长度 / Key name length.
     */
    void SetNameLength(uint8_t len);

    /**
     * @brief 获取键名长度 / Get the key name length.
     * @return 键名长度 / Key name length.
     */
    uint8_t GetNameLength() const;

    /**
     * @brief 设置数据字节数 / Set the payload size in bytes.
     * @param size 数据字节数 / Payload size in bytes.
     */
    void SetDataSize(uint32_t size);

    /**
     * @brief 获取数据字节数 / Get the payload size in bytes.
     * @return 数据字节数 / Payload size in bytes.
     */
    uint32_t GetDataSize() const;
  };

  static_assert(sizeof(KeyInfo) == 4, "KeyInfo size must be 4 bytes");
  LIBXR_PACKED_END

  /**
   * @brief Flash 存储的块信息结构
   *        Structure representing a Flash storage block.
   */
  struct FlashInfo
  {
    uint32_t header;  ///< Flash 块头标识 / Flash block header identifier.
    KeyInfo key;      ///< 该块的键信息 / Key metadata in this block.
  };

  ErrorCode AddKey(const char* name, const void* data, size_t size);
  ErrorCode SetKey(const char* name, const void* data, size_t size);
  ErrorCode SetKey(size_t offset, const void* data, size_t size);
  ErrorCode GetKeyData(size_t offset, RawData data);
  void InitBlock(BlockType block);
  void ReadFlashOrExit(size_t offset, RawData data);
  void WriteFlashOrExit(size_t offset, ConstRawData data);
  void EraseFlashOrExit(size_t offset, size_t size);
  bool IsBlockEmpty(BlockType block);
  bool IsBlockValid(BlockType block);
  bool HasLastKey(size_t offset);
  size_t GetKeySize(size_t offset);
  size_t GetNextKey(size_t offset);
  size_t GetLastKey(BlockType block);
  void SetNestKeyExist(size_t offset, bool exist);
  bool KeyDataCompare(size_t offset, const void* data, size_t size);
  bool KeyNameCompare(size_t offset, const char* name);
  size_t SearchKey(const char* name);

  static constexpr uint32_t FLASH_HEADER =
      0x12345678 + LIBXR_DATABASE_VERSION;  ///< Flash 头部标识 / Flash header identifier.
  static constexpr uint8_t CHECKSUM_BYTE = 0x56;  ///< 校验字节 / Checksum byte.
  static constexpr size_t MAX_DATA_SIZE =
      0x00FFFFFFU;  ///< 24 位数据长度上限 / 24-bit payload limit.

  Flash& flash_;            ///< 目标 Flash 存储设备 / Target Flash storage device.
  uint8_t* buffer_;         ///< 数据缓冲区 / Data buffer.
  size_t block_size_;       ///< Flash 块大小 / Flash block size.
  size_t max_buffer_size_;  ///< 最大缓冲区大小 / Maximum buffer size.
};

}  // namespace LibXR
