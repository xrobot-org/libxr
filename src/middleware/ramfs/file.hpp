/// @brief 内存文件或可执行文件 / Memory file or executable file
class File : public FsNode
{
 public:
  /// @brief 是否只读 / Whether read-only
  [[nodiscard]] bool IsReadOnly() const { return file_type_ == FileType::READ_ONLY; }

  /// @brief 是否可写 / Whether writable
  [[nodiscard]] bool IsReadWrite() const { return file_type_ == FileType::READ_WRITE; }

  /// @brief 是否可执行 / Whether executable
  [[nodiscard]] bool IsExecutable() const { return file_type_ == FileType::EXEC; }

  /// @brief 执行可执行文件 / Run executable file
  int Run(int argc, char** argv);

  /**
   * @brief 访问类型化数据（`Data<T>()` 要求 READ_WRITE，`Data<const T>()` 兼支持
   *        READ_ONLY） / Access typed data (`Data<T>()` requires READ_WRITE;
   *        `Data<const T>()` allows READ_ONLY)
   */
  template <typename DataType, SizeLimitMode LimitMode = SizeLimitMode::MORE>
  decltype(auto) Data()
  {
    using RequestedType = std::remove_reference_t<DataType>;
    using StoredType = std::remove_cv_t<RequestedType>;
    static_assert(!std::is_reference_v<DataType>);
    static_assert(!std::is_volatile_v<RequestedType>);

    ASSERT(LibXR::SizeLimitCheck(LimitMode, sizeof(StoredType), size_));
    if constexpr (std::is_const_v<RequestedType>)
    {
      return *ReadableDataPtr<StoredType>();
    }
    else
    {
      return *WritableDataPtr<StoredType>();
    }
  }

  /// @brief 从 const 文件访问类型化只读数据 / Access typed read-only data
  template <typename DataType, SizeLimitMode LimitMode = SizeLimitMode::MORE>
  decltype(auto) Data() const
  {
    using RequestedType = std::remove_reference_t<DataType>;
    using StoredType = std::remove_cv_t<RequestedType>;
    static_assert(!std::is_reference_v<DataType>);
    static_assert(!std::is_volatile_v<RequestedType>);

    ASSERT(LibXR::SizeLimitCheck(LimitMode, sizeof(StoredType), size_));
    return *ReadableDataPtr<StoredType>();
  }

  /// @brief 访问可写原始数据（要求 READ_WRITE） / Access writable raw data (requires
  /// READ_WRITE)
  [[nodiscard]] RawData Data() { return RawData(WritableDataPtr<void>(), size_); }

  /// @brief 访问只读原始数据 / Access read-only raw data
  [[nodiscard]] ConstRawData Data() const
  {
    return ConstRawData(ReadableDataPtr<void>(), size_);
  }

 private:
  using ExecFun = int (*)(void* raw, int argc, char** argv);

  [[noreturn]] static void DataAccessPanic()
  {
    REQUIRE(false);
    std::abort();
  }

  template <typename DataType>
  const DataType* ReadableDataPtr() const
  {
    if (file_type_ == FileType::READ_WRITE)
    {
      return static_cast<const DataType*>(addr_);
    }
    if (file_type_ == FileType::READ_ONLY)
    {
      return static_cast<const DataType*>(addr_const_);
    }
    DataAccessPanic();
  }

  template <typename DataType>
  DataType* WritableDataPtr()
  {
    if (file_type_ != FileType::READ_WRITE)
    {
      DataAccessPanic();
    }
    return static_cast<DataType*>(addr_);
  }

  File();
  explicit File(const char* name);

  union
  {
    void* addr_;              ///< 可写数据地址 / Writable payload address
    const void* addr_const_;  ///< 只读数据地址 / Read-only payload address
    ExecFun exec_;            ///< 可执行入口函数 / Executable entry function
  };

  void* arg_ = nullptr;  ///< 可执行上下文块 / Executable context block
  size_t size_ = 0;      ///< 数据字节数 / Payload size in bytes
  FileType file_type_ = FileType::READ_ONLY;  ///< 存储形态 / File storage kind

  friend class RamFS;
};
