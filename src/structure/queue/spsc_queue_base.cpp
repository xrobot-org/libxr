#include "spsc_queue_base.hpp"

#include <algorithm>
#include <limits>
#include <new>

#include "libxr_mem.hpp"

namespace LibXR
{
namespace
{
constexpr size_t PAYLOAD_ALLOC_ALIGN = alignof(std::max_align_t);
static_assert(PAYLOAD_ALLOC_ALIGN > 0U &&
              (PAYLOAD_ALLOC_ALIGN & (PAYLOAD_ALLOC_ALIGN - 1U)) == 0U);
static_assert(PAYLOAD_ALLOC_ALIGN <= std::numeric_limits<size_t>::max() - sizeof(void*));
constexpr size_t ALLOC_OVERHEAD = PAYLOAD_ALLOC_ALIGN + sizeof(void*);

constexpr bool NeedsAlignedPayloadAlloc(size_t element_align)
{
  return (PAYLOAD_ALLOC_ALIGN > sizeof(void*)) && (element_align > sizeof(void*));
}

void FreePlain(void* ptr) noexcept { ::operator delete(ptr); }

void FreeAligned(void* ptr) noexcept
{
  ::operator delete(ptr, std::align_val_t{PAYLOAD_ALLOC_ALIGN});
}

size_t ValidateElementSize(size_t element_size)
{
  REQUIRE(element_size > 0U);
  return element_size;
}

size_t ComputeStride(size_t element_size, size_t element_align)
{
  REQUIRE(element_size > 0U && element_align > 0U &&
          (element_align & (element_align - 1U)) == 0U &&
          element_align <= PAYLOAD_ALLOC_ALIGN &&
          element_size <= std::numeric_limits<size_t>::max() - (element_align - 1U));
  return (element_size + (element_align - 1U)) & ~(element_align - 1U);
}
}  // namespace

SPSCQueueBase::SPSCQueueBase(size_t element_size, size_t capacity)
    : element_size_(ValidateElementSize(element_size)),
      capacity_(capacity),
      payload_stride_(element_size_),
      payloads_(nullptr),
      dealloc_(&FreePlain),
      head_(0),
      tail_(0)
{
  InitStoragePlain();
}

SPSCQueueBase::SPSCQueueBase(size_t element_size, size_t element_align, size_t capacity)
    : element_size_(element_size),
      capacity_(capacity),
      payload_stride_(ComputeStride(element_size, element_align)),
      payloads_(nullptr),
      dealloc_(&FreePlain),
      head_(0),
      tail_(0)
{
  if (NeedsAlignedPayloadAlloc(element_align))
  {
    dealloc_ = &FreeAligned;
    InitStorageAligned();
  }
  else
  {
    InitStoragePlain();
  }
}

size_t SPSCQueueBase::ComputePayloadBytes() const
{
  constexpr size_t MAX_SIZE = std::numeric_limits<size_t>::max();
  REQUIRE(capacity_ > 0U && capacity_ <= MAX_SIZE - 1U);

  const size_t ring_capacity = RingCapacity();
  REQUIRE(payload_stride_ <= (MAX_SIZE - ALLOC_OVERHEAD) / ring_capacity);
  return payload_stride_ * ring_capacity;
}

void SPSCQueueBase::InitStoragePlain()
{
  const size_t payload_bytes = ComputePayloadBytes();
  void* const raw = ::operator new(payload_bytes);
  payloads_ = ::new (raw) std::byte[payload_bytes];
}

void SPSCQueueBase::InitStorageAligned()
{
  const size_t payload_bytes = ComputePayloadBytes();
  void* const raw = ::operator new(payload_bytes, std::align_val_t{PAYLOAD_ALLOC_ALIGN});
  payloads_ = ::new (raw) std::byte[payload_bytes];
}

SPSCQueueBase::~SPSCQueueBase() { dealloc_(payloads_); }

ErrorCode SPSCQueueBase::PushBytes(const void* value)
{
  if (value == nullptr)
  {
    return ErrorCode::PTR_NULL;
  }

  const auto current_tail = tail_.load(std::memory_order_relaxed);
  const auto next_tail = Increment(current_tail);

  if (next_tail == head_.load(std::memory_order_acquire))
  {
    return ErrorCode::FULL;
  }

  LibXR::Memory::FastCopy(PayloadPtr(current_tail), value, element_size_);
  tail_.store(next_tail, std::memory_order_release);
  return ErrorCode::OK;
}

ErrorCode SPSCQueueBase::PopBytes(void* value)
{
  const auto current_head = head_.load(std::memory_order_relaxed);

  if (current_head == tail_.load(std::memory_order_acquire))
  {
    return ErrorCode::EMPTY;
  }

  if (value != nullptr)
  {
    LibXR::Memory::FastCopy(value, PayloadPtr(current_head), element_size_);
  }

  head_.store(Increment(current_head), std::memory_order_release);
  return ErrorCode::OK;
}

ErrorCode SPSCQueueBase::PeekBytes(void* value)
{
  if (value == nullptr)
  {
    return ErrorCode::PTR_NULL;
  }

  const auto current_head = head_.load(std::memory_order_relaxed);
  if (current_head == tail_.load(std::memory_order_acquire))
  {
    return ErrorCode::EMPTY;
  }

  LibXR::Memory::FastCopy(value, PayloadPtr(current_head), element_size_);
  return ErrorCode::OK;
}

ErrorCode SPSCQueueBase::PushBatchBytes(const void* data, size_t count)
{
  if (count == 0U)
  {
    return ErrorCode::OK;
  }
  if (data == nullptr)
  {
    return ErrorCode::PTR_NULL;
  }

  const auto current_tail = tail_.load(std::memory_order_relaxed);
  const auto current_head = head_.load(std::memory_order_acquire);
  const size_t capacity = RingCapacity();
  const size_t free_space = (current_tail >= current_head)
                                ? (capacity - (current_tail - current_head) - 1)
                                : (current_head - current_tail - 1);

  if (free_space < count)
  {
    return ErrorCode::FULL;
  }

  CopyIntoRing(current_tail, static_cast<const std::byte*>(data), count);

  tail_.store((current_tail + count) % capacity, std::memory_order_release);
  return ErrorCode::OK;
}

ErrorCode SPSCQueueBase::PopBatchBytes(void* data, size_t count)
{
  if (count == 0U)
  {
    return ErrorCode::OK;
  }

  const auto current_head = head_.load(std::memory_order_relaxed);
  const auto current_tail = tail_.load(std::memory_order_acquire);
  const size_t capacity = RingCapacity();
  const size_t available = (current_tail >= current_head)
                               ? (current_tail - current_head)
                               : (capacity - current_head + current_tail);

  if (available < count)
  {
    return ErrorCode::EMPTY;
  }

  if (data != nullptr)
  {
    CopyFromRing(current_head, static_cast<std::byte*>(data), count);
  }

  head_.store((current_head + count) % capacity, std::memory_order_release);
  return ErrorCode::OK;
}

ErrorCode SPSCQueueBase::PeekBatchBytes(void* data, size_t count)
{
  if (count == 0U)
  {
    return ErrorCode::OK;
  }
  if (data == nullptr)
  {
    return ErrorCode::PTR_NULL;
  }

  const auto current_head = head_.load(std::memory_order_relaxed);
  const auto current_tail = tail_.load(std::memory_order_acquire);
  const size_t capacity = RingCapacity();
  const size_t available = (current_tail >= current_head)
                               ? (current_tail - current_head)
                               : (capacity - current_head + current_tail);

  if (available < count)
  {
    return ErrorCode::EMPTY;
  }

  CopyFromRing(current_head, static_cast<std::byte*>(data), count);
  return ErrorCode::OK;
}

void SPSCQueueBase::Reset()
{
  const auto current_tail = tail_.load(std::memory_order_acquire);
  head_.store(current_tail, std::memory_order_release);
}

size_t SPSCQueueBase::Size() const
{
  const auto current_head = head_.load(std::memory_order_acquire);
  const auto current_tail = tail_.load(std::memory_order_acquire);
  return (current_tail >= current_head) ? (current_tail - current_head)
                                        : (RingCapacity() - current_head + current_tail);
}

size_t SPSCQueueBase::EmptySize() const { return capacity_ - Size(); }

void SPSCQueueBase::CopyIntoRing(IndexType start, const std::byte* src, size_t count)
{
  const size_t capacity = RingCapacity();
  DEV_ASSERT(start < capacity);
  if (payload_stride_ == element_size_)
  {
    const size_t first = std::min(count, capacity - start);
    LibXR::Memory::FastCopy(PayloadPtr(start), src, first * element_size_);
    if (count > first)
    {
      LibXR::Memory::FastCopy(PayloadPtr(0U), src + first * element_size_,
                              (count - first) * element_size_);
    }
    return;
  }

  IndexType index = start;
  for (size_t offset = 0; offset < count; ++offset)
  {
    LibXR::Memory::FastCopy(PayloadPtr(index), src + offset * element_size_,
                            element_size_);
    if (++index == capacity)
    {
      index = 0U;
    }
  }
}

void SPSCQueueBase::CopyFromRing(IndexType start, std::byte* dst, size_t count) const
{
  const size_t capacity = RingCapacity();
  DEV_ASSERT(start < capacity);
  if (payload_stride_ == element_size_)
  {
    const size_t first = std::min(count, capacity - start);
    LibXR::Memory::FastCopy(dst, PayloadPtr(start), first * element_size_);
    if (count > first)
    {
      LibXR::Memory::FastCopy(dst + first * element_size_, PayloadPtr(0U),
                              (count - first) * element_size_);
    }
    return;
  }

  IndexType index = start;
  for (size_t offset = 0; offset < count; ++offset)
  {
    LibXR::Memory::FastCopy(dst + offset * element_size_, PayloadPtr(index),
                            element_size_);
    if (++index == capacity)
    {
      index = 0U;
    }
  }
}
}  // namespace LibXR
