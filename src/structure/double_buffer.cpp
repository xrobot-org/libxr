#include "double_buffer.hpp"

using namespace LibXR;

DoubleBuffer::DoubleBuffer(const LibXR::RawData& raw_data) { Init(raw_data); }

void DoubleBuffer::Reset()
{
  active_ = 0;
  pending_valid_ = false;
  active_len_ = 0;
  pending_len_ = 0;
}

void DoubleBuffer::Init(const LibXR::RawData& raw_data)
{
  constexpr size_t ALIGN = alignof(size_t);
  const bool empty_storage = (raw_data.addr_ == nullptr) && (raw_data.size_ == 0U);

  ASSERT(empty_storage || (raw_data.addr_ != nullptr));

  if (!empty_storage)
  {
    ASSERT(raw_data.size_ > 0U);
    ASSERT((reinterpret_cast<uintptr_t>(raw_data.addr_) % ALIGN) == 0U);
    ASSERT((raw_data.size_ % (2U * ALIGN)) == 0U);
  }

  size_ = raw_data.size_ / 2U;
  buffer_[0] = static_cast<uint8_t*>(raw_data.addr_);
  buffer_[1] = empty_storage ? nullptr : (static_cast<uint8_t*>(raw_data.addr_) + size_);
  Reset();
}

uint8_t* DoubleBuffer::ActiveBuffer() const { return buffer_[active_]; }

uint8_t* DoubleBuffer::PendingBuffer() const { return buffer_[1 - active_]; }

uint8_t* DoubleBuffer::Buffer(int block) const
{
  ASSERT((block == 0) || (block == 1));
  return buffer_[block];
}

size_t DoubleBuffer::Size() const { return size_; }

void DoubleBuffer::Switch()
{
  if (pending_valid_)
  {
    active_ ^= 1;
    pending_valid_ = false;
  }
}

bool DoubleBuffer::HasPending() const { return pending_valid_; }

void DoubleBuffer::EnablePending() { pending_valid_ = true; }

size_t DoubleBuffer::GetPendingLength() const
{
  return pending_valid_ ? pending_len_ : 0;
}
