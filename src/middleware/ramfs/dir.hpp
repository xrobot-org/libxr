/**
 * @brief `RamFS` 的目录节点片段 / Directory-node fragment of `RamFS`
 */
/**
 * @class Dir
 * @brief 目录节点，以无锁单向头插链（R1）管理直属子节点 / Directory node managing direct
 *        children via a lock-free prepend-only list (R1)
 */
class Dir : public FsNode
{
 public:
  /**
   * @brief 默认析构函数 / Defaulted destructor
   */
  ~Dir() = default;

  /**
   * @brief 添加直属文件节点 / Add a direct child file node
   * @param file 文件节点 / File node
   * @pre `file` 尚未挂接到任何目录（独占单次挂接），且同目录下直属兄弟节点名称唯一。
   *      `file` has not been attached to any directory (exclusive single-time attach)
   *      and has a unique name among direct siblings in this directory.
   */
  void Add(File& file) { AddNode(file); }

  /**
   * @brief 添加直属目录节点 / Add a direct child directory node
   * @param dir 目录节点 / Directory node
   * @pre `dir` 尚未挂接到任何目录（独占单次挂接）、目录拓扑保持无环，且同目录下直属兄弟
   *      节点名称唯一；直接持有裸 `Dir*` 的调用方在读取 `..` 前须与本次 `Add` 建立
   *      happens-before。
   *      `dir` has not been attached to any directory (exclusive single-time attach),
   *      directory links stay acyclic, and direct sibling names are unique; callers
   *      holding a raw `Dir*` directly must establish happens-before with `Add` before
   *      reading `..`.
   */
  void Add(Dir& dir) { AddNode(dir); }

  /**
   * @brief 添加直属自定义节点 / Add a direct child custom node
   * @param custom 自定义节点 / Custom node
   * @pre `custom` 尚未挂接到任何目录（独占单次挂接），且同目录下直属兄弟节点名称唯一。
   *      `custom` has not been attached to any directory (exclusive single-time attach)
   *      and has a unique name among direct siblings in this directory.
   */
  void Add(Custom& custom) { AddNode(custom); }

  /**
   * @brief 查找直属子节点 / Find a direct child node
   * @param name 节点名称 / Node name
   * @return 子节点指针；未找到返回 nullptr / Child node pointer, or nullptr
   */
  FsNode* FindNode(const char* name);

  /**
   * @brief 查找直属文件 / Find a direct child file
   * @param name 文件名 / File name
   * @return 文件指针；未找到返回 nullptr / File pointer, or nullptr
   */
  File* FindFile(const char* name);

  /**
   * @brief 递归查找文件 / Find a file recursively
   * @param name 文件名 / File name
   * @return 文件指针；未找到返回 nullptr / File pointer, or nullptr
   */
  File* FindFileRev(const char* name);

  /**
   * @brief 查找直属目录，支持 "." 和 ".." / Find a direct child directory,
   * supporting "." and ".."
   * @param name 目录名 / Directory name
   * @return 目录指针；未找到返回 nullptr / Directory pointer, or nullptr
   */
  Dir* FindDir(const char* name);

  /**
   * @brief 递归查找目录，支持 "." 和 ".." / Find a directory recursively,
   * supporting "." and ".."
   * @param name 目录名 / Directory name
   * @return 目录指针；未找到返回 nullptr / Directory pointer, or nullptr
   */
  Dir* FindDirRev(const char* name);

  /**
   * @brief 查找直属自定义节点 / Find a direct child custom node
   * @param name 节点名称 / Node name
   * @return 自定义节点指针；未找到返回 nullptr / Custom node pointer, or nullptr
   */
  Custom* FindCustom(const char* name);

  /**
   * @brief 递归查找自定义节点 / Find a custom node recursively
   * @param name 节点名称 / Node name
   * @return 自定义节点指针；未找到返回 nullptr / Custom node pointer, or nullptr
   */
  Custom* FindCustomRev(const char* name);

  /**
   * @brief 按单次快照无锁遍历直属子节点 / Lock-free iteration over direct child nodes
   *        from a single head snapshot
   * @tparam Func 回调类型 / Callback type
   * @param func 回调函数，返回非 OK 时停止遍历 / Callback; non-OK stops iteration
   * @return 遍历结果 / Iteration result
   *
   * @note 遍历顺序为头插逆序（未指定）；调用方须在目录或子节点析构前停止一切并发
   *       `Add`、查找并结束使用已返回的节点指针；当不同子树下存在同名节点时，`Find*Rev`
   *       的跨子树命中顺序未指定。
   *       Iteration visits direct children in prepend (unspecified) order; callers must
   *       quiesce all concurrent `Add`, lookups, and use of returned node pointers before
   *       directory or child teardown; cross-subtree `Find*Rev` match order on duplicate
   *       names across subtrees is unspecified.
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
  /**
   * @brief 构造一个空目录壳 / Construct one empty directory shell
   */
  Dir();

  /**
   * @brief 构造一个具名目录壳 / Construct one named directory shell
   * @param name 目录名称 / Directory name
   */
  explicit Dir(const char* name);

  /**
   * @brief 把一个节点原子发布到当前目录头部 / Atomically prepend one node under the
   *        current directory
   * @param node 待挂接节点 / Node to attach
   */
  void AddNode(FsNode& node);

  /**
   * @brief 在当前目录按类型查找直属节点 / Find one direct child node of a given type
   * @param name 节点名称 / Node name
   * @param type 目标节点类型 / Desired node type
   * @return 找到的节点；未找到返回 nullptr / Matching node, or nullptr
   */
  FsNode* FindNodeByType(const char* name, FsNodeType type);

  /**
   * @brief 递归查找指定类型节点 / Find one node of a given type recursively
   * @param name 节点名称 / Node name
   * @param type 目标节点类型 / Desired node type
   * @return 找到的节点；未找到返回 nullptr / Matching node, or nullptr
   */
  FsNode* FindNodeRevByType(const char* name, FsNodeType type);

  std::atomic<FsNode*> head_{nullptr};  ///< 当前目录直属子节点无锁头插链头指针 / Head of
                                        ///< the lock-free direct child list.

  friend class RamFS;
};
