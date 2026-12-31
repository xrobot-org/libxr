#pragma once

#include <cstring>

#include "libxr_assert.hpp"

namespace LibXR
{
/**
 * @brief 侵入式红黑树实现，支持泛型键和值（零堆分配，不自带内部锁）
 *        Intrusive Red-Black Tree supporting generic keys and values (zero heap
 *        allocation, without internal locking).
 *
 * 该类实现了自平衡二叉查找树（红黑树），以提供高效的插入、删除和查找操作。
 * 节点存储由调用方持有；若跨线程或任务/中断共享同一树实例，调用方须在外层
 * 自行串行化（如互斥量、单执行者或关中断保护）。
 * This class implements a self-balancing binary search tree (Red-Black Tree)
 * to provide efficient insert, delete, and search operations. Node storage is
 * caller-owned; when sharing one tree across threads or task/ISR contexts,
 * callers must synchronize access externally (e.g., outer mutex, single-owner
 * context, or IRQ guard).
 *
 * @tparam Key 用作节点键的类型 / Type used as node key.
 */
template <typename Key>
class RBTree
{
 public:
  /// @brief 红黑树节点颜色 / Red-Black Tree node color
  enum class RbtColor : uint8_t
  {
    RED,   ///< 红色节点 / Red node
    BLACK  ///< 黑色节点 / Black node
  };

  /// @brief 侵入式红黑树基础节点 / Intrusive Red-Black Tree base node
  class BaseNode
  {
   public:
    Key key;                     ///< 节点键 / Node key
    RbtColor color;              ///< 节点颜色 / Node color
    BaseNode* left = nullptr;    ///< 左子节点 / Left child
    BaseNode* right = nullptr;   ///< 右子节点 / Right child
    BaseNode* parent = nullptr;  ///< 父节点 / Parent
    size_t size;                 ///< 节点数据大小 / Payload size

   protected:
    /// @brief 构造基础节点 / Construct `BaseNode`
    explicit BaseNode(size_t size) : size(size) {}
  };

  /**
   * @brief 侵入式泛型数据节点 / Intrusive generic data node
   * @tparam Data 存储数据类型 / Stored data type
   */
  template <typename Data>
  class Node : public BaseNode
  {
   public:
    /// @brief 默认构造空节点 / Default-construct empty node
    Node() : BaseNode(sizeof(Data)), data_{} {}

    /// @brief 按值构造节点 / Construct node with data
    explicit Node(const Data& data) : BaseNode(sizeof(Data)), data_(data) {}

    /// @brief 按参数构造节点 / Construct node with arguments
    template <typename... Args>
    explicit Node(Args... args) : BaseNode(sizeof(Data)), data_{args...}
    {
    }

    /// @brief 隐式转换为数据引用 / Convert to data reference
    operator Data&() { return data_; }

    /// @brief 赋值数据 / Assign data
    Node& operator=(const Data& data)
    {
      data_ = data;
      return *this;
    }

    /// @brief 成员访问 / Member access
    Data* operator->() { return &data_; }

    /// @brief 只读成员访问 / Const member access
    const Data* operator->() const { return &data_; }

    /// @brief 解引用 / Dereference
    Data& operator*() { return data_; }

    Data data_;  ///< 存储的数据 / Stored data
  };

  /// @brief 构造红黑树并指定键比较函数 / Construct RBTree with key comparator
  explicit RBTree(int (*compare_fun)(const Key&, const Key&)) : compare_fun_(compare_fun)
  {
    ASSERT(compare_fun_);
  }

  /**
   * @brief 按键搜索节点 / Search node by key
   * @tparam Data 目标载荷类型（须与插入时的 `Node<Data>` 动态类型一致） / Target
   *         payload type (must match inserted `Node<Data>` dynamic type)
   * @tparam LimitMode 尺寸检查模式（仅 `LIBXR_DEBUG_BUILD` 下通过 `ASSERT` 校验） /
   *         Size check mode (checked via `ASSERT` only when `LIBXR_DEBUG_BUILD` is ON)
   * @return 命中返回节点指针，否则返回 `nullptr` / Found node pointer, or `nullptr`
   * @note 无 RTTI 向下转型，传入不匹配的 `Data` 类型属未定义行为 / Downcasts without
   *       RTTI; mismatched `Data` type is undefined behavior
   */
  template <typename Data, SizeLimitMode LimitMode = SizeLimitMode::MORE>
  Node<Data>* Search(const Key& key)
  {
    Node<Data>* result = nullptr;
    if (root_)
    {
      if (BaseNode* found = Search(root_, key))
      {
        result = ToDerivedType<Data, LimitMode>(found);
      }
    }
    return result;
  }

  /**
   * @brief 从树中删除指定节点 / Delete a specified node from the tree.
   * @param node 要删除的节点 / Node to be deleted.
   */
  void Delete(BaseNode& node)
  {
    BaseNode *child = nullptr, *parent = nullptr;
    RbtColor color = RbtColor::BLACK;

    if (node.left && node.right)
    {
      BaseNode* replace = node.right;
      while (replace->left)
      {
        replace = replace->left;
      }

      if (node.parent)
      {
        (node.parent->left == &node ? node.parent->left : node.parent->right) = replace;
      }
      else
      {
        root_ = replace;
      }

      child = replace->right;
      parent = replace->parent;
      color = replace->color;

      if (parent == &node)
      {
        parent = replace;
      }
      else
      {
        if (child)
        {
          child->parent = parent;
        }

        if (parent)
        {
          parent->left = child;
        }

        if (node.right)
        {
          replace->right = node.right;
          node.right->parent = replace;
        }
      }

      replace->parent = node.parent;
      replace->color = node.color;
      replace->left = node.left;
      node.left->parent = replace;

      if (color == RbtColor::BLACK)
      {
        RbtreeDeleteFixup(child, parent);
      }
      return;
    }

    child = node.left ? node.left : node.right;
    parent = node.parent;
    color = node.color;

    if (child)
    {
      child->parent = parent;
    }

    if (parent)
    {
      (parent->left == &node ? parent->left : parent->right) = child;
    }
    else
    {
      root_ = child;
    }

    if (color == RbtColor::BLACK)
    {
      RbtreeDeleteFixup(child, parent);
    }
  }

  /**
   * @brief 在树中插入新节点 / Insert a new node into the tree.
   * @tparam KeyType 插入键的类型 / Type of the key to insert.
   * @param node 要插入的节点 / Node to insert.
   * @param key 节点键 / Key of the node.
   */
  template <typename KeyType>
  void Insert(BaseNode& node, KeyType&& key)
  {
    node.left = nullptr;
    node.right = nullptr;
    node.parent = nullptr;
    node.color = RbtColor::RED;
    node.key = std::forward<KeyType>(key);
    RbtreeInsert(node);
  }

  /**
   * @brief 获取树中的节点数量 / Get the number of nodes in the tree.
   * @return 树中节点的数量 / Number of nodes in the tree.
   */
  uint32_t GetNum()
  {
    uint32_t count = 0;
    RbtreeGetNum(root_, &count);
    return count;
  }

  /**
   * @brief 遍历红黑树并执行用户提供的操作 (Traverse the Red-Black Tree and apply a
   * user-defined function).
   * @tparam Data 存储的数据类型 / Type of data stored in the node.
   * @tparam Func 用户定义的操作函数 / User-defined function to apply.
   * @param func 作用于每个节点的函数 / Function applied to each node.
   * @return 操作结果，成功返回 `ErrorCode::OK`
   *         Operation result: `ErrorCode::OK` on success.
   */
  template <typename Data, typename Func>
  ErrorCode Foreach(Func func)
  {
    return RbtreeForeach<Data>(root_, func);
  }

  /**
   * @brief 获取红黑树的下一个中序遍历节点
   *        Get the next node in in-order traversal.
   * @tparam Data 存储的数据类型 / Type of data stored in the node.
   * @param node 当前节点 / Current node.
   * @return 指向下一个节点的指针 / Pointer to the next node.
   */
  template <typename Data>
  Node<Data>* ForeachDisc(Node<Data>* node)
  {
    Node<Data>* result = nullptr;
    if (!node)
    {
      result = static_cast<Node<Data>*>(root_);
      while (result && result->left)
      {
        result = static_cast<Node<Data>*>(result->left);
      }
    }
    else if (node->right)
    {
      result = static_cast<Node<Data>*>(node->right);
      while (result && result->left)
      {
        result = static_cast<Node<Data>*>(result->left);
      }
    }
    else if (node->parent)
    {
      if (node == node->parent->left)
      {
        result = static_cast<Node<Data>*>(node->parent);
      }
      else
      {
        while (node->parent && node == node->parent->right)
        {
          node = static_cast<Node<Data>*>(node->parent);
        }
        result = static_cast<Node<Data>*>(node->parent);
      }
    }
    return result;
  }

 private:
  BaseNode* root_ = nullptr;  ///< 红黑树的根节点 / Root node of the Red-Black Tree.
  int (*compare_fun_)(const Key&,
                      const Key&);  ///< 键值比较函数 / Function for key comparison.

  void RbtreeInsert(BaseNode& node)
  {
    BaseNode* parent = nullptr;
    BaseNode** current = &root_;
    while (*current)
    {
      parent = *current;
      current =
          (compare_fun_(node.key, parent->key) < 0) ? &parent->left : &parent->right;
    }
    node.parent = parent;
    *current = &node;
    RbtreeInsertFixup(&node);
  }

  void RbtreeInsertFixup(BaseNode* node)
  {
    BaseNode *parent = nullptr, *gparent = nullptr;

    while ((parent = node->parent) && parent->color == RbtColor::RED)
    {
      gparent = parent->parent;

      if (parent == gparent->left)
      {
        BaseNode* uncle = gparent->right;
        if (uncle && uncle->color == RbtColor::RED)
        {
          uncle->color = RbtColor::BLACK;
          parent->color = RbtColor::BLACK;
          gparent->color = RbtColor::RED;
          node = gparent;
          continue;
        }

        if (node == parent->right)
        {
          BaseNode* tmp = nullptr;
          RbtreeLeftRotate(parent);
          tmp = parent;
          parent = node;
          node = tmp;
        }

        parent->color = RbtColor::BLACK;
        gparent->color = RbtColor::RED;
        RbtreeRightRotate(gparent);
      }
      else
      {
        BaseNode* uncle = gparent->left;
        if (uncle && uncle->color == RbtColor::RED)
        {
          uncle->color = RbtColor::BLACK;
          parent->color = RbtColor::BLACK;
          gparent->color = RbtColor::RED;
          node = gparent;
          continue;
        }

        if (node == parent->left)
        {
          BaseNode* tmp = nullptr;
          RbtreeRightRotate(parent);
          tmp = parent;
          parent = node;
          node = tmp;
        }

        parent->color = RbtColor::BLACK;
        gparent->color = RbtColor::RED;
        RbtreeLeftRotate(gparent);
      }
    }
    root_->color = RbtColor::BLACK;
  }

  void RbtreeLeftRotate(BaseNode* x)
  {
    if (!x || !x->right)
    {
      return;
    }

    BaseNode* y = x->right;
    x->right = y->left;
    if (y->left)
    {
      y->left->parent = x;
    }

    y->parent = x->parent;

    if (!x->parent)
    {
      root_ = y;
    }
    else
    {
      if (x == x->parent->left)
      {
        x->parent->left = y;
      }
      else
      {
        x->parent->right = y;
      }
    }

    y->left = x;
    x->parent = y;
  }

  void RbtreeRightRotate(BaseNode* y)
  {
    if (!y || !y->left)
    {
      return;
    }

    BaseNode* x = y->left;
    y->left = x->right;
    if (x->right)
    {
      x->right->parent = y;
    }

    x->parent = y->parent;

    if (!y->parent)
    {
      root_ = x;
    }
    else
    {
      if (y == y->parent->right)
      {
        y->parent->right = x;
      }
      else
      {
        y->parent->left = x;
      }
    }

    x->right = y;
    y->parent = x;
  }

  void RbtreeDeleteFixup(BaseNode* node, BaseNode* parent)
  {
    BaseNode* other = nullptr;

    while ((!node || node->color == RbtColor::BLACK) && node != root_)
    {
      if (parent->left == node)
      {
        other = parent->right;
        if (other->color == RbtColor::RED)
        {
          other->color = RbtColor::BLACK;
          parent->color = RbtColor::RED;
          RbtreeLeftRotate(parent);
          other = parent->right;
        }
        if ((!other->left || other->left->color == RbtColor::BLACK) &&
            (!other->right || other->right->color == RbtColor::BLACK))
        {
          other->color = RbtColor::RED;
          node = parent;
          parent = node->parent;
        }
        else
        {
          if (!other->right || other->right->color == RbtColor::BLACK)
          {
            other->left->color = RbtColor::BLACK;
            other->color = RbtColor::RED;
            RbtreeRightRotate(other);
            other = parent->right;
          }
          other->color = parent->color;
          parent->color = RbtColor::BLACK;
          other->right->color = RbtColor::BLACK;
          RbtreeLeftRotate(parent);
          node = root_;
          break;
        }
      }
      else
      {
        other = parent->left;
        if (other->color == RbtColor::RED)
        {
          other->color = RbtColor::BLACK;
          parent->color = RbtColor::RED;
          RbtreeRightRotate(parent);
          other = parent->left;
        }
        if ((!other->left || other->left->color == RbtColor::BLACK) &&
            (!other->right || other->right->color == RbtColor::BLACK))
        {
          other->color = RbtColor::RED;
          node = parent;
          parent = node->parent;
        }
        else
        {
          if (!other->left || other->left->color == RbtColor::BLACK)
          {
            other->right->color = RbtColor::BLACK;
            other->color = RbtColor::RED;
            RbtreeLeftRotate(other);
            other = parent->left;
          }
          other->color = parent->color;
          parent->color = RbtColor::BLACK;
          other->left->color = RbtColor::BLACK;
          RbtreeRightRotate(parent);
          node = root_;
          break;
        }
      }
    }
    if (node)
    {
      node->color = RbtColor::BLACK;
    }
  }

  template <typename Data, typename Func>
  ErrorCode RbtreeForeach(BaseNode* node, Func func)
  {
    if (!node)
    {
      return ErrorCode::OK;
    }

    if (ErrorCode code =
            RbtreeForeach<Data, Func>(reinterpret_cast<Node<Data>*>(node->left), func);
        code != ErrorCode::OK)
    {
      return code;
    }

    if (ErrorCode code = func(*reinterpret_cast<Node<Data>*>(node));
        code != ErrorCode::OK)
    {
      return code;
    }

    return RbtreeForeach<Data, Func>(reinterpret_cast<Node<Data>*>(node->right), func);
  }

  void RbtreeGetNum(BaseNode* node, uint32_t* count)
  {
    if (!node)
    {
      return;
    }
    ++(*count);
    RbtreeGetNum(node->left, count);
    RbtreeGetNum(node->right, count);
  }

  BaseNode* Search(BaseNode* x, const Key& key)
  {
    while (x)
    {
      int cmp = compare_fun_(key, x->key);
      if (cmp == 0)
      {
        break;
      }
      x = cmp < 0 ? x->left : x->right;
    }
    return x;
  }

  template <typename Data, SizeLimitMode LimitMode>
  static Node<Data>* ToDerivedType(BaseNode* node)
  {
    if (node)
    {
      ASSERT(LibXR::SizeLimitCheck(LimitMode, sizeof(Data), node->size));
    }
    return static_cast<Node<Data>*>(node);
  }
};
}  // namespace LibXR
