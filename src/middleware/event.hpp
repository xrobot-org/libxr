#pragma once

#include <cstdint>

#include "libxr_cb.hpp"
#include "libxr_def.hpp"
#include "lockfree_list.hpp"

namespace LibXR
{

/// @brief 基于事件 ID 的无锁回调注册与触发系统 / Lock-free event-ID callback registry
class Event
{
 public:
  using Callback = LibXR::Callback<uint32_t>;  ///< 事件回调类型 / Event callback type

  /// @brief 回调链表指针（非中断上下文获取后可用于 ISR） / Callback list pointer
  /// (acquired in non-ISR context, safe for ISR activation)
  using CallbackList = LockFreeList*;

  /// @brief 常量初始化空事件表（零互斥量、零堆分配） / Constexpr empty registry
  constexpr Event() noexcept : events_{} {}

  /**
   * @brief 为事件注册回调（只分配不释放；禁止并发首次注册同一未注册 `event`，
   *        违者触发 `REQUIRE(false)`） / Register callback for event (allocate-only;
   *        concurrent first-time creation of same `event` triggers `REQUIRE(false)`)
   */
  void Register(uint32_t event, const Callback& cb);

  /// @brief 在非中断上下文触发事件回调 / Trigger event callbacks in non-ISR context
  void Active(uint32_t event);

  /**
   * @brief 从回调/ISR 上下文触发事件（`in_isr` 默认 true 以兼容旧调用） / Trigger
   *        event from callback/ISR (`in_isr` defaults to true for compatibility)
   */
  void ActiveFromCallback(CallbackList list, uint32_t event, bool in_isr = true);

  /**
   * @brief 在非中断上下文获取或创建事件回调链表（只分配不释放，指针在 Event 存活期内
   *        稳定；禁止并发首次创建同一未注册 `event`） / Get or create callback list
   *        in non-ISR context (allocate-only, pointer stable for Event lifetime; no
   *        concurrent first-time creation of same `event`)
   */
  CallbackList GetList(uint32_t event);

  /**
   * @brief 将源事件绑定到当前目标事件（只分配不释放，预先解析目标链表；禁止并发
   *        首次注册同一未注册 ID） / Bind source event to target event (allocate-only,
   *        resolves target list at bind time; no concurrent first-time creation)
   */
  void Bind(Event& sources, uint32_t source_event, uint32_t target_event);

 private:
  LockFreeList events_;  ///< 按事件 ID 索引的无锁事件链表 / Lock-free event list indexed
                         ///< by event ID.
};

}  // namespace LibXR
