/// @brief 目录节点（无锁单向头插链管理直属子节点） / Directory node (lock-free
/// prepend-only child list)
class Dir : public FsNode
{
 public:
  ~Dir() = default;

  /// @brief 挂接直属文件（独占单次挂接，同目录重名禁止） / Attach file (single-attach,
  /// unique sibling name)
  void Add(File& file) { AddNode(file); }

  /**
   * @brief 挂接直属目录（独占单次挂接、无环、重名禁止；裸 `Dir*` 读 `..` 前须与
   *        `Add` 建立 happens-before） / Attach dir (single-attach, acyclic, unique
   *        name; raw `Dir*` readers must synchronize before reading `..`)
   */
  void Add(Dir& dir) { AddNode(dir); }

  /// @brief 挂接直属自定义节点（独占单次挂接，同目录重名禁止） / Attach custom node
  /// (single-attach, unique sibling name)
  void Add(Custom& custom) { AddNode(custom); }

  /// @brief 查找直属子节点 / Find direct child node
  FsNode* FindNode(const char* name);

  /// @brief 查找直属文件 / Find direct child file
  File* FindFile(const char* name);

  /// @brief 递归查找文件 / Find file recursively
  File* FindFileRev(const char* name);

  /// @brief 查找直属目录（支持 "." 和 ".."） / Find direct child dir ("." / "..")
  Dir* FindDir(const char* name);

  /// @brief 递归查找目录（支持 "." 和 ".."） / Find dir recursively ("." / "..")
  Dir* FindDirRev(const char* name);

  /// @brief 查找直属自定义节点 / Find direct child custom node
  Custom* FindCustom(const char* name);

  /// @brief 递归查找自定义节点 / Find custom node recursively
  Custom* FindCustomRev(const char* name);

  /**
   * @brief 按单次快照无锁遍历直属子节点（头插逆序；析构前须停止并发访问） /
   *        Lock-free snapshot iteration over direct children (prepend order; quiesce
   *        before teardown)
   * @note 跨子树重名时 `Find*Rev` 命中顺序未指定 / Cross-subtree `Find*Rev` order on
   *       duplicate names is unspecified
   */
  template <typename Func>
  ErrorCode Foreach(Func func)
  {
    for (FsNode* pos = head_.load(std::memory_order_acquire); pos != nullptr;
         pos = pos->next_.load(std::memory_order_acquire))
    {
      if (ErrorCode res = func(*pos); res != ErrorCode::OK)
      {
        return res;
      }
    }
    return ErrorCode::OK;
  }

 private:
  Dir();
  explicit Dir(const char* name);
  void AddNode(FsNode& node);
  FsNode* FindNodeByType(const char* name, FsNodeType type);
  FsNode* FindNodeRevByType(const char* name, FsNodeType type);

  std::atomic<FsNode*> head_{nullptr};  ///< 直属子节点无锁头插链头 / Child list head

  friend class RamFS;
};
