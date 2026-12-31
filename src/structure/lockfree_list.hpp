#pragma once

#include <atomic>
#include <cstdint>
#include <type_traits>
#include <utility>

#include "libxr_assert.hpp"
#include "libxr_def.hpp"

namespace LibXR
{

/**
 * @brief 无锁头插侵入式链表 / Lock-free prepend-only intrusive linked list
 */
class LockFreeList
{
 public:
  /// @brief 侵入式链表基础节点 / Intrusive list base node
  class BaseNode
  {
   public:
    /// @brief 默认构造未入链节点 / Default-construct unlinked node
    constexpr BaseNode() noexcept = default;

    /// @brief 用初始后继构造节点（哨兵头常量初始化用） / Construct with initial
    /// successor (for sentinel head)
    explicit constexpr BaseNode(BaseNode* next) noexcept : next_(next) {}

    /// @brief 析构时断言节点未挂接在链表中 / Assert node is unlinked on destruction
    ~BaseNode();

    std::atomic<BaseNode*> next_{nullptr};  ///< 原子后继指针 / Atomic next pointer
  };

  /**
   * @brief 侵入式数据节点模板 / Intrusive data node template
   * @tparam Data 存储数据类型 / Stored data type
   */
  template <typename Data>
  class Node : public BaseNode
  {
   public:
    /// @brief 默认构造数据节点 / Default-construct data node
    Node() : BaseNode() {}

    /// @brief 按值构造数据节点 / Construct node from value
    explicit Node(const Data& data) : BaseNode(), data_(data) {}

    /// @brief 原位转发参数构造数据节点 / Construct node in-place from arguments
    template <typename... Args>
    explicit Node(Args&&... args) : BaseNode(), data_{std::forward<Args>(args)...}
    {
    }

    /// @brief 赋值数据 / Assign stored data
    Node& operator=(const Data& data)
    {
      data_ = data;
      return *this;
    }

    /// @brief 成员访问 / Member access
    Data* operator->() noexcept { return &data_; }

    /// @brief 只读成员访问 / Const member access
    const Data* operator->() const noexcept { return &data_; }

    /// @brief 解引用 / Dereference
    Data& operator*() noexcept { return data_; }

    /// @brief 隐式转换为数据引用 / Implicit conversion to data reference
    operator Data&() noexcept { return data_; }

    Data data_;  ///< 存储的数据 / Stored data
  };

  /// @brief 常量初始化空链表（哨兵指向自身） / Constexpr empty list (sentinel
  /// self-linked)
  constexpr LockFreeList() noexcept : head_(&head_) {}

  /// @brief 析构并解除所有挂接节点链接 / Destroy and unlink all attached nodes
  ~LockFreeList();

  /// @brief 无锁头插节点 / Lock-free prepend node
  void Add(BaseNode& data);

  /// @brief 获取节点数量 / Get node count
  uint32_t Size() const noexcept;

  /**
   * @brief 遍历每个 `BaseNode`；`func` 返回非 `OK` 时提前终止 / Traverse each
   *        `BaseNode`; stops early on non-`OK`
   */
  template <typename Func>
  ErrorCode ForeachNode(Func func) const
  {
    for (BaseNode* pos = head_.next_.load(std::memory_order_acquire); pos != &head_;
         pos = pos->next_.load(std::memory_order_acquire))
    {
      if (auto res = func(*pos); res != ErrorCode::OK)
      {
        return res;
      }
    }
    return ErrorCode::OK;
  }

  /**
   * @brief 遍历链表中的每个 `Node<Data>` 节点，并应用回调函数。
   *        Iterates over each `Node<Data>` in the list and applies a callback function.
   *
   * @tparam Data 存储的数据类型。
   *             The type of stored data.
   * @tparam Func 回调函数类型。
   *              The callback function type.
   * @param func 需要应用于每个节点数据的回调函数。
   *             The callback function to be applied to each node's data.
   * @return 返回 `ErrorCode`，指示操作是否成功。
   *         Returns `ErrorCode`, indicating whether the operation was successful.
   * @pre 仅限所有节点均为 `Node<Data>` 的同质链表调用；异构侵入式链表（如 `Topic`
   * 订阅链） 必须调用 `ForeachNode` 并按标签分发。 Caller must ensure all nodes in the
   * list are homogeneous `Node<Data>` instances; heterogeneous intrusive lists (e.g.
   * `Topic` subscriber lists) must use `ForeachNode` with tag dispatch.
   */
  template <typename Data, typename Func>
  ErrorCode Foreach(Func func) const
  {
    return ForeachNode([&](BaseNode& node)
                       { return func(static_cast<Node<Data>&>(node).data_); });
  }

  /**
   * @brief 在单向原子头插链中按谓词只读查找节点。
   *        Read-only predicate lookup in an intrusive atomic prepend-only chain.
   *
   * @tparam NodeType 实际链节点类型（须从 `LinkNode` 派生并含 `next_`）。
   *                  Concrete node type in the chain (derived from `LinkNode` with
   *                  `next_`).
   * @tparam LinkNode 链头原子指针指向的节点基类类型。
   *                  Base link-node type pointed to by `head`.
   * @tparam Pred 谓词类型：`bool(const NodeType&)`。
   *              Predicate type: `bool(const NodeType&)`.
   * @param head 链头原子指针 / Atomic head pointer.
   * @param sentinel 链尾哨兵地址 / Sentinel pointer terminating the chain.
   * @param pred 匹配谓词 / Matching predicate.
   * @return 命中返回节点指针，未命中返回 `nullptr` / Matching node pointer, or `nullptr`.
   * @pre 当前链表内每个可达节点均须为 `NodeType`（或其派生类型）且在遍历期间持续存活；
   *      `pred` 以 `const NodeType&` 只读检查节点且不得修改或销毁节点。
   *      Every reachable node in the chain must actually be a `NodeType` (or derived)
   *      and remain alive throughout traversal; `pred` inspects `const NodeType&`
   *      without mutating or destroying nodes.
   */
  template <typename NodeType, typename LinkNode, typename Pred>
  static NodeType* FindFromHead(const std::atomic<LinkNode*>& head,
                                const LinkNode* sentinel, Pred&& pred)
  {
    for (LinkNode* pos = head.load(std::memory_order_acquire); pos != sentinel;
         pos = pos->next_.load(std::memory_order_acquire))
    {
      auto* typed = static_cast<NodeType*>(pos);
      if (pred(static_cast<const NodeType&>(*typed)))
      {
        return typed;
      }
    }
    return nullptr;
  }

  /**
   * @brief 按谓词只读查找（`nullptr` 结尾链） / Read-only predicate lookup
   *        (null-terminated chain)
   */
  template <typename NodeType, typename LinkNode, typename Pred>
  static NodeType* FindFromHead(const std::atomic<LinkNode*>& head, Pred&& pred)
  {
    return FindFromHead<NodeType>(head, static_cast<const LinkNode*>(nullptr),
                                  std::forward<Pred>(pred));
  }

  /**
   * @brief 在单向原子头插链中无锁查找或插入唯一键节点。
   *        Lock-free unique-key lookup or insertion in an intrusive atomic prepend-only
   *        chain.
   *
   * @tparam NodeType 实际链节点类型（须从 `LinkNode` 派生并含 `next_`）。
   *                  Concrete node type in the chain (derived from `LinkNode` with
   *                  `next_`).
   * @tparam LinkNode 链头原子指针指向的节点基类类型。
   *                  Base link-node type pointed to by `head`.
   * @tparam Pred 谓词类型：`bool(const NodeType&)`。
   *              Predicate type: `bool(const NodeType&)`.
   * @tparam Factory 候选节点创建器：`NodeType*()`。
   *                 Candidate node factory: `NodeType*()`.
   * @param head 链头原子指针 / Atomic head pointer.
   * @param sentinel 链尾哨兵地址 / Sentinel pointer terminating the chain.
   * @param pred 键匹配谓词 / Key-matching predicate.
   * @param make_node 初次扫描未命中时构造候选节点的工厂 / Factory called once on initial
   *        miss returning a non-null unlinked candidate node.
   * @return 已存在或新发布的唯一胜出节点 / Existing or newly published winning node.
   *
   * @pre 只分配不释放（永不调用 `delete`）：调用方不得绕过 `FindOrAdd*` 用普通 `Add`
   *      插入同键节点；链表中每个可达节点均须可安全静态转换为 `NodeType`
   *      并在操作期间保持存活；`pred` 以 `const NodeType&` 只读检查节点且不抛异常；
   *      `make_node` 须返回非空且未入链的候选节点；禁止多线程对同一未注册键并发首次创建
   *      （触发 `REQUIRE(false)`）；单线程重复调用、并发注册互异键及并发只读 `Find`
   * 均受支持。 Allocate-only (never calls `delete`): callers must not bypass `FindOrAdd*`
   * with plain `Add` for the same key; every reachable node must be statically
   * convertible to `NodeType` and stay alive for the duration of the call; `pred`
   * inspects `const NodeType&` read-only without throwing; `make_node` must return a
   * non-null unlinked node; concurrent first-time creation of the same unregistered key
   * is forbidden (`REQUIRE(false)`), while sequential reuse, concurrent distinct-key
   *      creation, and concurrent read-only `Find` are supported.
   */
  template <typename NodeType, typename LinkNode, typename Pred, typename Factory>
  static NodeType* FindOrAddFromHead(std::atomic<LinkNode*>& head, LinkNode* sentinel,
                                     Pred&& pred, Factory&& make_node)
  {
    LinkNode* checked_head = head.load(std::memory_order_acquire);
    for (LinkNode* pos = checked_head; pos != sentinel;
         pos = pos->next_.load(std::memory_order_acquire))
    {
      auto* typed = static_cast<NodeType*>(pos);
      if (pred(static_cast<const NodeType&>(*typed)))
      {
        return typed;
      }
    }

    NodeType* const candidate = make_node();
    ASSERT(candidate != nullptr);
#ifdef LIBXR_DEBUG_BUILD
    ASSERT(candidate->next_.load(std::memory_order_relaxed) == nullptr);
#endif

    for (;;)
    {
      candidate->next_.store(checked_head, std::memory_order_relaxed);
      LinkNode* expected = checked_head;
      if (head.compare_exchange_weak(expected, candidate, std::memory_order_acq_rel,
                                     std::memory_order_acquire))
      {
        return candidate;
      }

      for (LinkNode* pos = expected; pos != checked_head;
           pos = pos->next_.load(std::memory_order_acquire))
      {
        auto* typed = static_cast<NodeType*>(pos);
        if (pred(static_cast<const NodeType&>(*typed)))
        {
          // 同键禁止多线程并发首次创建：触发致命契约错误，不释放也不入链。
          // Concurrent first-time creation of the same key is forbidden: fail fatally
          // without freeing or linking the duplicate candidate.
          REQUIRE(false);
          return typed;
        }
      }

      checked_head = expected;
    }
  }

  /**
   * @brief 无锁查找或头插唯一键节点（`nullptr` 结尾链，契约同上） / Lock-free lookup
   *        or prepend for unique key (null-terminated, same contract)
   */
  template <typename NodeType, typename LinkNode, typename Pred, typename Factory>
  static NodeType* FindOrAddFromHead(std::atomic<LinkNode*>& head, Pred&& pred,
                                     Factory&& make_node)
  {
    return FindOrAddFromHead<NodeType>(head, static_cast<LinkNode*>(nullptr),
                                       std::forward<Pred>(pred),
                                       std::forward<Factory>(make_node));
  }

  /**
   * @brief 在当前链表中只读查找首个满足谓词的节点。
   *        Read-only lookup of the first node in this list matching `pred`.
   *
   * @tparam NodeType 派生自 `BaseNode` 的具体节点类型 / Concrete node type derived from
   *         `BaseNode`.
   * @tparam Pred 谓词类型：`bool(const NodeType&)` / Predicate `bool(const NodeType&)`.
   * @param pred 匹配谓词 / Matching predicate.
   * @return 命中返回节点指针，未命中返回 `nullptr` / Matching node pointer, or `nullptr`.
   * @pre 遵守 `FindFromHead` 前置条件：链表内每个可达节点均须为 `NodeType` 且在遍历期间
   *      持续存活，`pred` 以 `const NodeType&` 只读检查且不销毁节点。
   *      Follows `FindFromHead` preconditions: every reachable node must be a `NodeType`
   *      remaining alive throughout traversal, and `pred` inspects `const NodeType&`
   *      without destroying nodes.
   */
  template <typename NodeType, typename Pred>
  NodeType* Find(Pred&& pred) const
  {
    static_assert(std::is_base_of_v<BaseNode, NodeType>);
    return FindFromHead<NodeType>(head_.next_, &head_, std::forward<Pred>(pred));
  }

  /**
   * @brief 在当前链表中无锁查找或头插唯一键节点（只分配不释放）。
   *        Lock-free unique-key lookup or head-insertion (allocate-only, never calls
   *        `delete`).
   *
   * @tparam NodeType 派生自 `BaseNode` 的具体节点类型 / Concrete node type derived from
   *         `BaseNode`.
   * @tparam Pred 谓词类型：`bool(const NodeType&)` / Predicate `bool(const NodeType&)`.
   * @tparam Factory 候选节点工厂：`NodeType*()` / Candidate factory `NodeType*()`.
   * @param pred 键匹配谓词 / Key-matching predicate.
   * @param make_node 初次未命中时构造候选节点 / Factory called once on initial miss.
   * @return 已存在或新发布的唯一胜出节点 / Existing or newly published winning node.
   * @pre 遵守 `FindOrAddFromHead` 全部前置条件（同键不混用 `Add`、可达节点为 `NodeType`
   *      且全程存活、`make_node` 返回非空未入链节点、禁止对同一未注册键并发首次创建，违者
   *      触发 `REQUIRE(false)`）。
   *      Follows all `FindOrAddFromHead` preconditions (no plain `Add` for the same key,
   *      reachable nodes are `NodeType` staying alive during the call, non-null unlinked
   *      candidate from `make_node`, no concurrent first-time creation of an identical
   *      unregistered key or `REQUIRE(false)` fires).
   */
  template <typename NodeType, typename Pred, typename Factory>
  NodeType* FindOrAdd(Pred&& pred, Factory&& make_node)
  {
    static_assert(std::is_base_of_v<BaseNode, NodeType>);
    return FindOrAddFromHead<NodeType>(head_.next_, &head_, std::forward<Pred>(pred),
                                       std::forward<Factory>(make_node));
  }

 private:
  BaseNode head_;  ///< 链表哨兵头节点 / Sentinel head node of the list.
};

}  // namespace LibXR
