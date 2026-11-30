/**
 * @brief `RamFS` 的公共节点基类片段 / Common node-base fragment of `RamFS`
 */
/**
 * @class FsNode
 * @brief 文件系统节点基类 / Base class for all RamFS nodes
 */
class FsNode
{
 public:
  /**
   * @brief 默认析构函数（允许栈上子节点与目录按任意声明顺序逆序析构） / Defaulted
   *        destructor (allowing stack child nodes and directories to be destroyed in
   *        declaration-reverse order)
   */
  ~FsNode() = default;

  /**
   * @brief 获取节点类型 / Get the node type
   * @return 节点类型 / Node type
   */
  [[nodiscard]] FsNodeType GetNodeType() const { return type_; }

  /**
   * @brief 获取节点名称 / Get the node name
   * @return 节点名称 / Node name
   */
  [[nodiscard]] const char* GetName() const { return name_; }

 protected:
  const char* name_ = nullptr;  ///< 节点名称缓冲区 / Retained node-name buffer.
  FsNodeType type_;             ///< 节点运行时类型 / Runtime node type.
  Dir* parent_ =
      nullptr;  ///< 父目录；根目录保持为空 / Parent directory; stays null for the root.

  /**
   * @brief 用指定节点类型构造基类部分 / Construct the base node with a given node type
   * @param node_type 节点类型 / Node type
   */
  explicit FsNode(FsNodeType node_type);

  /**
   * @brief 拷贝构造节点基类部分 / Copy-construct the base-node portion
   * @param other 被拷贝的节点 / Node to copy from
   *
   * @note 这里只复制节点元数据，并将 `parent_` 与 `next_`
   * 重置为空；新对象默认脱离原目录链。 This copies only node metadata while resetting
   * `parent_` and `next_` to `nullptr`; the new object starts detached from any directory
   * list.
   */
  FsNode(const FsNode& other);
  FsNode& operator=(const FsNode&) = delete;

  std::atomic<FsNode*> next_{
      nullptr};  ///< 当前目录无锁兄弟链表后继指针 / Next sibling pointer in parent
                 ///< directory's lock-free child list.

  friend class Dir;
};
