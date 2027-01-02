#include "lockfree_list.hpp"

using namespace LibXR;

LockFreeList::BaseNode::~BaseNode()
{
#ifdef LIBXR_DEBUG_BUILD
  ASSERT(next_.load(std::memory_order_relaxed) == nullptr);
#endif
}

LockFreeList::~LockFreeList()
{
  for (auto pos = head_.next_.load(std::memory_order_acquire); pos != &head_;)
  {
    auto tmp = pos->next_.load(std::memory_order_acquire);
    pos->next_.store(nullptr, std::memory_order_relaxed);
    pos = tmp;
  }

  head_.next_.store(nullptr, std::memory_order_relaxed);
}

void LockFreeList::Add(BaseNode& data)
{
#ifdef LIBXR_DEBUG_BUILD
  ASSERT(data.next_.load(std::memory_order_relaxed) == nullptr);
#endif
  BaseNode* current_head = head_.next_.load(std::memory_order_acquire);
  do
  {
    data.next_.store(current_head, std::memory_order_relaxed);
  } while (!head_.next_.compare_exchange_weak(
      current_head, &data, std::memory_order_release, std::memory_order_acquire));
}

uint32_t LockFreeList::Size() const noexcept
{
  uint32_t size = 0;
  for (auto pos = head_.next_.load(std::memory_order_acquire); pos != &head_;
       pos = pos->next_.load(std::memory_order_acquire))
  {
    ++size;
  }
  return size;
}
