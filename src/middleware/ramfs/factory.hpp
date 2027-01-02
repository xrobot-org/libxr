/// @brief 创建引用外部数据的文件（含动态内存分配） / Create file referencing
/// external data (allocates dynamically)
template <typename DataType>
static File CreateFile(const char* name, DataType& raw)
{
  using StoredType = std::remove_reference_t<DataType>;

  File file(name);
  if constexpr (std::is_const_v<StoredType>)
  {
    file.file_type_ = FileType::READ_ONLY;
    file.addr_const_ = &raw;
  }
  else
  {
    file.file_type_ = FileType::READ_WRITE;
    file.addr_ = &raw;
  }

  file.size_ = sizeof(StoredType);
  return file;
}

/// @brief 创建可执行文件（含动态内存分配，执行块常驻不回收） / Create executable file
/// (allocates dynamically; block retained for lifetime)
template <typename ArgType>
static File CreateFile(const char* name, int (*exec)(ArgType arg, int argc, char** argv),
                       ArgType&& arg)
{
  using StoredArgType = std::remove_reference_t<ArgType>;
  struct ExecutableBlock
  {
    StoredArgType arg_;
    decltype(exec) exec_fun_;
  };

  File file(name);

  auto block = new ExecutableBlock{std::forward<ArgType>(arg), exec};
  file.file_type_ = FileType::EXEC;
  file.arg_ = block;

  file.exec_ = [](void* raw, int argc, char** argv)
  {
    auto* block = static_cast<ExecutableBlock*>(raw);
    return block->exec_fun_(block->arg_, argc, argv);
  };

  return file;
}

/// @brief 创建带上下文的命令（同 `CreateFile`，常驻不回收） / Create command with
/// context (same as `CreateFile`, retained for lifetime)
template <typename ArgType>
static File CreateCommand(const char* name,
                          int (*exec)(ArgType arg, int argc, char** argv), ArgType&& arg)
{
  return CreateFile(name, exec, std::forward<ArgType>(arg));
}

/// @brief 创建无上下文命令（含动态内存分配，常驻不回收） / Create context-free
/// command (allocates dynamically, retained for lifetime)
static File CreateCommand(const char* name, int (*exec)(int argc, char** argv))
{
  using CommandFn = int (*)(int, char**);
  return CreateFile<CommandFn>(
      name, [](CommandFn fn, int argc, char** argv) -> int { return fn(argc, argv); },
      std::move(exec));
}

/// @brief 创建目录节点（含动态内存分配） / Create directory node (allocates
/// dynamically)
static Dir CreateDir(const char* name) { return Dir(name); }

/// @brief 添加文件到根目录（只存地址，须为长生命周期左值） / Add file to root (stores
/// address only; must be a long-lived lvalue)
void Add(File& file) { root_.Add(file); }

/// @brief 添加目录到根目录 / Add directory to root
void Add(Dir& dir) { root_.Add(dir); }

/// @brief 添加自定义节点到根目录 / Add custom node to root
void Add(Custom& custom) { root_.Add(custom); }

/// @brief 从根目录递归查找文件 / Find file recursively from root
File* FindFile(const char* name) { return root_.FindFileRev(name); }

/// @brief 从根目录递归查找目录 / Find directory recursively from root
Dir* FindDir(const char* name) { return root_.FindDirRev(name); }

/// @brief 从根目录递归查找自定义节点 / Find custom node recursively from root
Custom* FindCustom(const char* name) { return root_.FindCustomRev(name); }

Dir root_;  ///< 根目录 / Root directory
Dir bin_;   ///< 预留的可执行文件目录 / Reserved executable-file directory.
