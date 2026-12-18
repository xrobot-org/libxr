// Portions of LibXR's RTT support are derived from SEGGER RTT.
// https://github.com/SEGGERMicro/RTT
//
// Copyright (c) 2026 SEGGER Microcontroller GmbH All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following condition is met:
//
// 1. Redistributions of source code must retain the above copyright notice, this
//    condition and the following disclaimer.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
// ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
// WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
// DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDERS AND CONTRIBUTORS BE LIABLE
// FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
// DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
// SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
// CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
// OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

#include "segger_rtt.hpp"

#include <atomic>
#include <cstring>
#include <limits>

#include "libxr_mem.hpp"

#if (defined(__GNUC__) || defined(__clang__)) && defined(LIBXR_RTT_SECTION)
#define LIBXR_RTT_CB_SECTION_ATTR __attribute__((section(LIBXR_RTT_SECTION)))
#else
#define LIBXR_RTT_CB_SECTION_ATTR
#endif

extern "C"
{
  alignas(LIBXR_RTT_CACHE_LINE_SIZE)
      LIBXR_RTT_CB_SECTION_ATTR LibXR::Debug::ControlBlock _SEGGER_RTT = {};
}

namespace LibXR::Debug
{

namespace
{

constexpr char TERMINAL_ID_CHARS[16] = {'0', '1', '2', '3', '4', '5', '6', '7',
                                        '8', '9', 'A', 'B', 'C', 'D', 'E', 'F'};

constexpr size_t AlignUpCacheLine(size_t size) noexcept
{
  return (size + LIBXR_RTT_CACHE_LINE_SIZE - 1u) &
         ~(static_cast<size_t>(LIBXR_RTT_CACHE_LINE_SIZE) - 1u);
}

// Default channel-0 backing rings, cache-line aligned and padded to full cache lines so
// ring cache maintenance never aliases adjacent mutable globals.
#if LIBXR_RTT_UP0_BUFFER_SIZE > 0
alignas(LIBXR_RTT_CACHE_LINE_SIZE) LIBXR_RTT_BUFFER_SECTION_ATTR
    char g_up0_buffer[AlignUpCacheLine(LIBXR_RTT_UP0_BUFFER_SIZE)] = {};
#endif
#if LIBXR_RTT_DOWN0_BUFFER_SIZE > 0
alignas(LIBXR_RTT_CACHE_LINE_SIZE) LIBXR_RTT_BUFFER_SECTION_ATTR
    char g_down0_buffer[AlignUpCacheLine(LIBXR_RTT_DOWN0_BUFFER_SIZE)] = {};
#endif

// Runtime driver state isolated on its own cache line away from ring buffers.
struct alignas(LIBXR_RTT_CACHE_LINE_SIZE) RttRuntimeState
{
  SeggerRtt::CacheOps cache_ops{};
  uint8_t active_terminal = 0u;
  // Ordinary zero-initialized RAM, independent of the probe's NOLOAD section.
  bool initialized = false;
};

RttRuntimeState g_rtt_state = {};

LIBXR_ALWAYS_INLINE void CleanCacheIf([[maybe_unused]] const void* addr,
                                      [[maybe_unused]] size_t size) noexcept
{
#if LIBXR_RTT_ENABLE_CACHE_OPS
  const auto fn = g_rtt_state.cache_ops.clean;
  if (fn != nullptr && size > 0u) [[unlikely]]
  {
    fn(addr, size);
  }
#endif
}

LIBXR_ALWAYS_INLINE void InvalidateCacheIf([[maybe_unused]] const void* addr,
                                           [[maybe_unused]] size_t size) noexcept
{
#if LIBXR_RTT_ENABLE_CACHE_OPS
  const auto fn = g_rtt_state.cache_ops.invalidate;
  if (fn != nullptr && size > 0u) [[unlikely]]
  {
    fn(addr, size);
  }
#endif
}

LIBXR_ALWAYS_INLINE void AcquireAfterHostOffsetForWrite() noexcept
{
#if LIBXR_SINGLE_CORE
  // On single-core MCUs, the control dependency on the volatile rd_off load prevents
  // speculative payload stores; the release thread fence before publishing wr_off
  // orders payload visibility to the external debug probe.
  std::atomic_signal_fence(std::memory_order_acquire);
#else
  std::atomic_thread_fence(std::memory_order_acquire);
#endif
}

LIBXR_ALWAYS_INLINE uint32_t CalcUpAvail(uint32_t rd_off, uint32_t wr_off,
                                         uint32_t buf_size) noexcept
{
  uint32_t avail = rd_off - wr_off - 1u;
  if (rd_off <= wr_off)
  {
    avail += buf_size;
  }
  return avail;
}

LIBXR_ALWAYS_INLINE uint32_t CalcRingUsed(uint32_t wr_off, uint32_t rd_off,
                                          uint32_t buf_size) noexcept
{
  uint32_t used = wr_off - rd_off;
  if (wr_off < rd_off)
  {
    used += buf_size;
  }
  return used;
}

template <typename Desc>
LIBXR_NOINLINE uint32_t CopyIntoRingWrap(const Desc& desc, uint32_t cur_wr,
                                         const uint8_t* src, size_t len) noexcept
{
  char* const ring = desc.buffer;
  const size_t tail = desc.size - cur_wr;
  LibXR::Memory::FastCopy(ring + cur_wr, src, tail);
  CleanCacheIf(ring + cur_wr, tail);
  const size_t rem = len - tail;
  if (rem != 0u)
  {
    LibXR::Memory::FastCopy(ring, src + tail, rem);
    CleanCacheIf(ring, rem);
  }
  return static_cast<uint32_t>(rem);
}

template <typename Desc>
LIBXR_NOINLINE uint32_t CopyFromRingWrap(const Desc& desc, uint32_t cur_rd, uint8_t* dst,
                                         size_t len) noexcept
{
  const char* const ring = desc.buffer;
  const size_t tail = desc.size - cur_rd;
  InvalidateCacheIf(ring + cur_rd, tail);
  LibXR::Memory::FastCopy(dst, ring + cur_rd, tail);
  const size_t rem = len - tail;
  if (rem != 0u)
  {
    InvalidateCacheIf(ring, rem);
    LibXR::Memory::FastCopy(dst + tail, ring, rem);
  }
  return static_cast<uint32_t>(rem);
}

template <typename Desc>
LIBXR_ALWAYS_INLINE void CopyIntoRing(Desc& desc, uint32_t& cur_wr, const uint8_t* src,
                                      size_t len) noexcept
{
  if (len == 0u)
  {
    return;
  }
  if (len < desc.size - cur_wr) [[likely]]
  {
    LibXR::Memory::FastCopy(desc.buffer + cur_wr, src, len);
    CleanCacheIf(desc.buffer + cur_wr, len);
    cur_wr += static_cast<uint32_t>(len);
  }
  else
  {
    cur_wr = CopyIntoRingWrap(desc, cur_wr, src, len);
  }
}

template <typename Desc>
LIBXR_ALWAYS_INLINE void CopyFromRing(Desc& desc, uint32_t& cur_rd, uint8_t* dst,
                                      size_t len) noexcept
{
  if (len == 0u)
  {
    return;
  }
  if (len < desc.size - cur_rd) [[likely]]
  {
    InvalidateCacheIf(desc.buffer + cur_rd, len);
    LibXR::Memory::FastCopy(dst, desc.buffer + cur_rd, len);
    cur_rd += static_cast<uint32_t>(len);
  }
  else
  {
    cur_rd = CopyFromRingWrap(desc, cur_rd, dst, len);
  }
}

LIBXR_NOINLINE void DoInit() noexcept
{
  // Reversed literal prevents the plain "SEGGER RTT" string from appearing in Flash.
  static constexpr char REVERSED_ID[] = "\0\0\0\0\0\0TTR REGGES";
  static_assert(sizeof(REVERSED_ID) == sizeof(_SEGGER_RTT.id) + 1u);

  LibXR::Memory::FastSet(&_SEGGER_RTT, 0, sizeof(_SEGGER_RTT));
  _SEGGER_RTT.max_num_up_buffers = static_cast<int32_t>(SeggerRtt::MAX_NUM_UP_BUFFERS);
  _SEGGER_RTT.max_num_down_buffers =
      static_cast<int32_t>(SeggerRtt::MAX_NUM_DOWN_BUFFERS);

#if LIBXR_RTT_UP0_BUFFER_SIZE > 0
  _SEGGER_RTT.up[0].name = "Terminal";
  _SEGGER_RTT.up[0].buffer = g_up0_buffer;
  _SEGGER_RTT.up[0].size = SeggerRtt::UP0_BUFFER_SIZE;
  _SEGGER_RTT.up[0].wr_off = 0u;
  _SEGGER_RTT.up[0].rd_off = 0u;
  _SEGGER_RTT.up[0].flags = static_cast<uint32_t>(SeggerRtt::Mode::NO_BLOCK_SKIP);
#endif

#if LIBXR_RTT_DOWN0_BUFFER_SIZE > 0
  _SEGGER_RTT.down[0].name = "Terminal";
  _SEGGER_RTT.down[0].buffer = g_down0_buffer;
  _SEGGER_RTT.down[0].size = SeggerRtt::DOWN0_BUFFER_SIZE;
  _SEGGER_RTT.down[0].wr_off = 0u;
  _SEGGER_RTT.down[0].rd_off = 0u;
  _SEGGER_RTT.down[0].flags = static_cast<uint32_t>(SeggerRtt::Mode::NO_BLOCK_SKIP);
#endif

  g_rtt_state.active_terminal = 0u;

  // Publish descriptor fields before making the magic string visible to a scanning probe.
  std::atomic_thread_fence(std::memory_order_release);
  CleanCacheIf(&_SEGGER_RTT, sizeof(_SEGGER_RTT));

  // Volatile stores prevent constant-folding into a literal "SEGGER RTT" memcpy and
  // write id[0] = 'S' last so concurrent scanners observe a complete control block.
  volatile char* id = _SEGGER_RTT.id;
  for (size_t i = sizeof(_SEGGER_RTT.id); i > 1u; --i)
  {
    const size_t idx = i - 1u;
    id[idx] = REVERSED_ID[sizeof(_SEGGER_RTT.id) - 1u - idx];
  }
  std::atomic_thread_fence(std::memory_order_release);
  id[0] = REVERSED_ID[sizeof(_SEGGER_RTT.id) - 1u];
  std::atomic_thread_fence(std::memory_order_release);
  CleanCacheIf(_SEGGER_RTT.id, sizeof(_SEGGER_RTT.id));
  g_rtt_state.initialized = true;
}

LIBXR_ALWAYS_INLINE bool IsReady() noexcept
{
  return g_rtt_state.initialized &&
         static_cast<const volatile char*>(_SEGGER_RTT.id)[0] == 'S';
}

LIBXR_ALWAYS_INLINE void EnsureInit() noexcept
{
  if (!IsReady()) [[unlikely]]
  {
    DoInit();
  }
}

LIBXR_ALWAYS_INLINE bool SelectWriteLength(uint32_t raw_mode, size_t total,
                                           uint32_t avail, size_t& to_write) noexcept
{
  if (raw_mode == static_cast<uint32_t>(SeggerRtt::Mode::NO_BLOCK_SKIP)) [[likely]]
  {
    if (static_cast<size_t>(avail) < total) [[unlikely]]
    {
      return false;
    }
    to_write = total;
    return true;
  }
  if (raw_mode == static_cast<uint32_t>(SeggerRtt::Mode::NO_BLOCK_TRIM))
  {
    if (avail == 0u) [[unlikely]]
    {
      return false;
    }
    to_write = LibXR::min(total, avail);
    return true;
  }
  return false;
}

LIBXR_ALWAYS_INLINE size_t WriteSpans(UpBufferDesc& desc, const uint8_t* first,
                                      size_t first_size, const uint8_t* second,
                                      size_t second_size, uint32_t raw_mode) noexcept
{
  if ((first_size > 0u && first == nullptr) || (second_size > 0u && second == nullptr))
      [[unlikely]]
  {
    return 0u;
  }
  if (first_size > std::numeric_limits<size_t>::max() - second_size) [[unlikely]]
  {
    return 0u;
  }

  const size_t total = first_size + second_size;
  if (total == 0u)
  {
    return 0u;
  }
  char* const ring = desc.buffer;
  const uint32_t buf_size = desc.size;
  if (ring == nullptr || buf_size < 2u) [[unlikely]]
  {
    return 0u;
  }

  std::atomic_signal_fence(std::memory_order_acq_rel);
  InvalidateCacheIf(const_cast<const uint32_t*>(&desc.rd_off), sizeof(desc.rd_off));
  const uint32_t rd_off = desc.rd_off;
  const uint32_t wr_off = desc.wr_off;
  std::atomic_signal_fence(std::memory_order_acq_rel);
  if ((rd_off >= buf_size) | (wr_off >= buf_size)) [[unlikely]]
  {
    return 0u;
  }

  size_t to_write = 0u;
  const uint32_t avail = CalcUpAvail(rd_off, wr_off, buf_size);
  if (!SelectWriteLength(raw_mode, total, avail, to_write)) [[unlikely]]
  {
    return 0u;
  }

  AcquireAfterHostOffsetForWrite();

  uint32_t cur_wr = wr_off;
  const size_t first_to_write = LibXR::min(first_size, to_write);
  const size_t second_to_write = to_write - first_to_write;
  CopyIntoRing(desc, cur_wr, first, first_to_write);
  CopyIntoRing(desc, cur_wr, second, second_to_write);

  // Ensure payload writes are visible in memory before advancing wr_off for the probe.
  std::atomic_thread_fence(std::memory_order_release);
  static_cast<volatile uint32_t&>(desc.wr_off) = cur_wr;
  CleanCacheIf(&desc.wr_off, sizeof(desc.wr_off));
  return to_write;
}

LIBXR_ALWAYS_INLINE size_t ReadSpans(DownBufferDesc& desc, uint8_t* first,
                                     size_t first_size, uint8_t* second,
                                     size_t second_size) noexcept
{
  if ((first_size > 0u && first == nullptr) || (second_size > 0u && second == nullptr))
      [[unlikely]]
  {
    return 0u;
  }
  if (first_size > std::numeric_limits<size_t>::max() - second_size) [[unlikely]]
  {
    return 0u;
  }

  const size_t capacity = first_size + second_size;
  if (capacity == 0u)
  {
    return 0u;
  }
  const char* const ring = desc.buffer;
  const uint32_t buf_size = desc.size;
  if (ring == nullptr || buf_size < 2u) [[unlikely]]
  {
    return 0u;
  }

  InvalidateCacheIf(const_cast<const uint32_t*>(&desc.wr_off), sizeof(desc.wr_off));
  const uint32_t wr_off = desc.wr_off;
  const uint32_t rd_off = desc.rd_off;
  if (wr_off == rd_off) [[unlikely]]
  {
    return 0u;
  }
  std::atomic_signal_fence(std::memory_order_acq_rel);
  if ((rd_off >= buf_size) | (wr_off >= buf_size)) [[unlikely]]
  {
    return 0u;
  }

  // Pair with host writes so payload bytes are observed after reading wr_off.
  std::atomic_thread_fence(std::memory_order_acquire);

  const uint32_t avail = CalcRingUsed(wr_off, rd_off, buf_size);
  const size_t to_read = LibXR::min(capacity, avail);

  uint32_t cur_rd = rd_off;
  const size_t first_to_read = LibXR::min(first_size, to_read);
  const size_t second_to_read = to_read - first_to_read;
  CopyFromRing(desc, cur_rd, first, first_to_read);
  CopyFromRing(desc, cur_rd, second, second_to_read);

  // Ensure payload reads finish before publishing the updated rd_off to the probe.
  std::atomic_thread_fence(std::memory_order_release);
  static_cast<volatile uint32_t&>(desc.rd_off) = cur_rd;
  CleanCacheIf(&desc.rd_off, sizeof(desc.rd_off));
  return to_read;
}

LIBXR_ALWAYS_INLINE bool PutCharImpl(uint32_t up_index, char ch) noexcept
{
  if (up_index >= SeggerRtt::MAX_NUM_UP_BUFFERS) [[unlikely]]
  {
    return false;
  }

  UpBufferDesc* const desc = &_SEGGER_RTT.up[up_index];
  char* const ring = desc->buffer;
  const uint32_t buf_size = desc->size;
  if (ring == nullptr || buf_size < 2u) [[unlikely]]
  {
    return false;
  }

  const uint32_t raw_mode = desc->flags & SeggerRtt::MODE_MASK;
  if (raw_mode > static_cast<uint32_t>(SeggerRtt::Mode::NO_BLOCK_TRIM)) [[unlikely]]
  {
    return false;
  }

  InvalidateCacheIf(const_cast<const uint32_t*>(&desc->rd_off), sizeof(desc->rd_off));
  const uint32_t rd_off = desc->rd_off;
  const uint32_t wr_off = desc->wr_off;
  if (rd_off >= buf_size) [[unlikely]]
  {
    return false;
  }
  std::atomic_signal_fence(std::memory_order_acq_rel);
  if (wr_off >= buf_size) [[unlikely]]
  {
    return false;
  }

  uint32_t next_wr = wr_off + 1u;
  if (next_wr == buf_size)
  {
    next_wr = 0u;
  }
  if (next_wr == rd_off) [[unlikely]]
  {
    return false;
  }

  AcquireAfterHostOffsetForWrite();

  ring[wr_off] = ch;
  CleanCacheIf(ring + wr_off, 1u);
  std::atomic_thread_fence(std::memory_order_release);
  static_cast<volatile uint32_t&>(desc->wr_off) = next_wr;
  CleanCacheIf(&desc->wr_off, sizeof(desc->wr_off));
  return true;
}

LIBXR_ALWAYS_INLINE int32_t TerminalOutImpl(uint8_t terminal_id, const char* str) noexcept
{
  if (terminal_id > SeggerRtt::MAX_TERMINAL_ID || str == nullptr) [[unlikely]]
  {
    return -1;
  }

  UpBufferDesc* const desc = &_SEGGER_RTT.up[0];
  char* const ring = desc->buffer;
  const uint32_t buf_size = desc->size;
  if (ring == nullptr || buf_size < 2u) [[unlikely]]
  {
    return -1;
  }

  InvalidateCacheIf(const_cast<const uint32_t*>(&desc->rd_off), sizeof(desc->rd_off));
  const uint32_t rd_off = desc->rd_off;
  const uint32_t wr_off = desc->wr_off;
  if ((rd_off >= buf_size) | (wr_off >= buf_size)) [[unlikely]]
  {
    return -1;
  }

  const size_t avail = static_cast<size_t>(CalcUpAvail(rd_off, wr_off, buf_size));
  const size_t len = std::strlen(str);
  const uint32_t raw_mode = desc->flags & SeggerRtt::MODE_MASK;

  size_t payload_len = 0u;
  if (raw_mode == static_cast<uint32_t>(SeggerRtt::Mode::NO_BLOCK_SKIP))
  {
    if (len > std::numeric_limits<size_t>::max() - 4u || avail < len + 4u)
    {
      return 0;
    }
    payload_len = len;
  }
  else if (raw_mode == static_cast<uint32_t>(SeggerRtt::Mode::NO_BLOCK_TRIM))
  {
    if (avail < 4u)
    {
      return -1;
    }
    payload_len = LibXR::min(len, avail - 4u);
  }
  else
  {
    return -1;
  }

  AcquireAfterHostOffsetForWrite();

  const uint8_t switch_in[2] = {0xFFu,
                                static_cast<uint8_t>(TERMINAL_ID_CHARS[terminal_id])};
  const uint8_t switch_back[2] = {
      0xFFu, static_cast<uint8_t>(TERMINAL_ID_CHARS[g_rtt_state.active_terminal])};

  uint32_t cur_wr = wr_off;
  CopyIntoRing(*desc, cur_wr, switch_in, sizeof(switch_in));
  CopyIntoRing(*desc, cur_wr, reinterpret_cast<const uint8_t*>(str), payload_len);
  CopyIntoRing(*desc, cur_wr, switch_back, sizeof(switch_back));

  std::atomic_thread_fence(std::memory_order_release);
  static_cast<volatile uint32_t&>(desc->wr_off) = cur_wr;
  CleanCacheIf(&desc->wr_off, sizeof(desc->wr_off));
  return static_cast<int32_t>(payload_len);
}

template <typename Desc, size_t COUNT>
size_t GetRingCount(const Desc (&table)[COUNT], uint32_t index,
                    bool free_space = false) noexcept
{
  if (index >= COUNT) [[unlikely]]
  {
    return 0u;
  }
  const Desc& desc = table[index];
  const uint32_t size = desc.size;
  if (desc.buffer == nullptr || size < 2u) [[unlikely]]
  {
    return 0u;
  }
  if constexpr (std::is_same_v<Desc, UpBufferDesc>)
  {
    InvalidateCacheIf(const_cast<const uint32_t*>(&desc.rd_off), sizeof(desc.rd_off));
  }
  else
  {
    InvalidateCacheIf(const_cast<const uint32_t*>(&desc.wr_off), sizeof(desc.wr_off));
  }
  const uint32_t rd = desc.rd_off;
  const uint32_t wr = desc.wr_off;
  if (rd >= size || wr >= size) [[unlikely]]
  {
    return 0u;
  }
  return free_space ? CalcUpAvail(rd, wr, size) : CalcRingUsed(wr, rd, size);
}

template <typename Desc, size_t COUNT>
bool HasRingData(const Desc (&table)[COUNT], uint32_t index) noexcept
{
  if (index >= COUNT) [[unlikely]]
  {
    return false;
  }
  const Desc& desc = table[index];
  // Without cache hooks, compare offsets before looking up the payload.
  const auto configured = [&desc]() { return desc.buffer != nullptr && desc.size >= 2u; };
#if LIBXR_RTT_ENABLE_CACHE_OPS
  if (!configured()) [[unlikely]]
  {
    return false;
  }
  if constexpr (std::is_same_v<Desc, UpBufferDesc>)
  {
    InvalidateCacheIf(const_cast<const uint32_t*>(&desc.rd_off), sizeof(desc.rd_off));
  }
  else
  {
    InvalidateCacheIf(const_cast<const uint32_t*>(&desc.wr_off), sizeof(desc.wr_off));
  }
#endif
  const uint32_t rd = desc.rd_off;
  const uint32_t wr = desc.wr_off;
  if (rd == wr) [[likely]]
  {
    return false;
  }
  std::atomic_signal_fence(std::memory_order_acq_rel);
#if !LIBXR_RTT_ENABLE_CACHE_OPS
  if (!configured()) [[unlikely]]
  {
    return false;
  }
#endif
  return rd < desc.size && wr < desc.size;
}

LIBXR_ALWAYS_INLINE size_t WriteWithOverwriteImpl(uint32_t up_index, const void* data,
                                                  size_t size) noexcept
{
  if (up_index >= SeggerRtt::MAX_NUM_UP_BUFFERS || data == nullptr || size == 0u)
      [[unlikely]]
  {
    return 0u;
  }
  UpBufferDesc* const desc = &_SEGGER_RTT.up[up_index];
  char* const ring = desc->buffer;
  const uint32_t buf_size = desc->size;
  if (ring == nullptr || buf_size < 2u) [[unlikely]]
  {
    return 0u;
  }
  InvalidateCacheIf(const_cast<const uint32_t*>(&desc->rd_off), sizeof(desc->rd_off));
  const uint32_t rd_off = desc->rd_off;
  const uint32_t wr_off = desc->wr_off;
  if ((rd_off >= buf_size) | (wr_off >= buf_size)) [[unlikely]]
  {
    return 0u;
  }

  const size_t cap = static_cast<size_t>(buf_size - 1u);
  const size_t avail = static_cast<size_t>(CalcUpAvail(rd_off, wr_off, buf_size));
  const auto* src = static_cast<const uint8_t*>(data);
  size_t to_write = size;
  // A: leave rd_off entirely untouched when all bytes fit.
  if (size > avail)
  {
    if (size < cap)
    {
      // B: discard only the overwritten prefix before modifying any payload.
      const uint32_t drop = static_cast<uint32_t>(size - avail);
      uint32_t new_rd = rd_off + drop;
      if (new_rd >= buf_size)
      {
        new_rd -= buf_size;
      }
      desc->rd_off = new_rd;
    }
    else
    {
      // C: logically empty first, then retain only the newest capacity bytes.
      src += size - cap;
      to_write = cap;
      desc->rd_off = wr_off;
    }
    std::atomic_thread_fence(std::memory_order_release);
    CleanCacheIf(const_cast<const uint32_t*>(&desc->rd_off), sizeof(desc->rd_off));
  }

  AcquireAfterHostOffsetForWrite();
  uint32_t cur_wr = wr_off;
  CopyIntoRing(*desc, cur_wr, src, to_write);
  std::atomic_thread_fence(std::memory_order_release);
  static_cast<volatile uint32_t&>(desc->wr_off) = cur_wr;
  CleanCacheIf(&desc->wr_off, sizeof(desc->wr_off));
  return to_write;
}

LIBXR_ALWAYS_INLINE size_t ReadUpBufferImpl(uint32_t up_index, void* buffer,
                                            size_t size) noexcept
{
  if (up_index >= SeggerRtt::MAX_NUM_UP_BUFFERS || buffer == nullptr || size == 0u)
      [[unlikely]]
  {
    return 0u;
  }
  UpBufferDesc* const desc = &_SEGGER_RTT.up[up_index];
  const char* const ring = desc->buffer;
  const uint32_t buf_size = desc->size;
  if (ring == nullptr || buf_size < 2u) [[unlikely]]
  {
    return 0u;
  }
  InvalidateCacheIf(&desc->wr_off, sizeof(desc->wr_off));
  const uint32_t wr_off = static_cast<const volatile uint32_t&>(desc->wr_off);
  const uint32_t rd_off = desc->rd_off;
  if (wr_off == rd_off) [[unlikely]]
  {
    return 0u;
  }
  if ((rd_off >= buf_size) | (wr_off >= buf_size)) [[unlikely]]
  {
    return 0u;
  }
  std::atomic_thread_fence(std::memory_order_acquire);
  const size_t avail = static_cast<size_t>(CalcRingUsed(wr_off, rd_off, buf_size));
  const size_t to_read = LibXR::min(size, avail);
  uint32_t cur_rd = rd_off;
  CopyFromRing(*desc, cur_rd, static_cast<uint8_t*>(buffer), to_read);
  std::atomic_thread_fence(std::memory_order_release);
  desc->rd_off = cur_rd;
  CleanCacheIf(const_cast<const uint32_t*>(&desc->rd_off), sizeof(desc->rd_off));
  return to_read;
}

LIBXR_ALWAYS_INLINE size_t WriteDownBufferImpl(uint32_t down_index, const void* data,
                                               size_t size, SeggerRtt::Mode mode) noexcept
{
  if (down_index >= SeggerRtt::MAX_NUM_DOWN_BUFFERS || data == nullptr || size == 0u)
      [[unlikely]]
  {
    return 0u;
  }
  DownBufferDesc* const desc = &_SEGGER_RTT.down[down_index];
  char* const ring = desc->buffer;
  const uint32_t buf_size = desc->size;
  if (ring == nullptr || buf_size < 2u) [[unlikely]]
  {
    return 0u;
  }
  InvalidateCacheIf(&desc->rd_off, sizeof(desc->rd_off));
  const uint32_t rd_off = static_cast<const volatile uint32_t&>(desc->rd_off);
  const uint32_t wr_off = desc->wr_off;
  if ((rd_off >= buf_size) | (wr_off >= buf_size)) [[unlikely]]
  {
    return 0u;
  }
  const uint32_t avail = CalcUpAvail(rd_off, wr_off, buf_size);
  size_t to_write = 0u;
  if (!SelectWriteLength(static_cast<uint32_t>(mode), size, avail, to_write)) [[unlikely]]
  {
    return 0u;
  }
  AcquireAfterHostOffsetForWrite();
  uint32_t cur_wr = wr_off;
  CopyIntoRing(*desc, cur_wr, static_cast<const uint8_t*>(data), to_write);
  std::atomic_thread_fence(std::memory_order_release);
  desc->wr_off = cur_wr;
  CleanCacheIf(const_cast<const uint32_t*>(&desc->wr_off), sizeof(desc->wr_off));
  return to_write;
}

LIBXR_ALWAYS_INLINE bool IsValidMode(SeggerRtt::Mode mode) noexcept
{
  return mode == SeggerRtt::Mode::NO_BLOCK_SKIP || mode == SeggerRtt::Mode::NO_BLOCK_TRIM;
}

template <typename DescT>
ErrorCode ConfigBufferImpl(DescT* table, uint32_t max_count, uint32_t index,
                           const char* name, void* buffer, uint32_t size,
                           SeggerRtt::Mode mode) noexcept
{
  EnsureInit();
  if (index >= max_count)
  {
    return ErrorCode::OUT_OF_RANGE;
  }

  if (!IsValidMode(mode))
  {
    return ErrorCode::ARG_ERR;
  }
  DescT& desc = table[index];
  if (index == 0u && buffer == nullptr && size == 0u)
  {
    if (desc.buffer == nullptr || desc.size < 2u)
    {
      return ErrorCode::STATE_ERR;
    }
    if (name != nullptr)
    {
      desc.name = name;
    }
    desc.flags = static_cast<uint32_t>(mode) & SeggerRtt::MODE_MASK;
    std::atomic_thread_fence(std::memory_order_release);
    CleanCacheIf(&desc, sizeof(desc));
    return ErrorCode::OK;
  }

  if (buffer == nullptr)
  {
    return ErrorCode::PTR_NULL;
  }
  if (size < 2u)
  {
    return ErrorCode::ARG_ERR;
  }

  // Clear buffer pointer before updating metadata, then publish buffer pointer last.
  static_cast<char* volatile&>(desc.buffer) = nullptr;
  std::atomic_thread_fence(std::memory_order_release);
  desc.name = (index == 0u && name == nullptr) ? "Terminal" : name;
  desc.size = size;
  desc.wr_off = 0u;
  desc.rd_off = 0u;
  desc.flags = static_cast<uint32_t>(mode) & SeggerRtt::MODE_MASK;
  std::atomic_thread_fence(std::memory_order_release);
  static_cast<char* volatile&>(desc.buffer) = static_cast<char*>(buffer);
  std::atomic_thread_fence(std::memory_order_release);
  CleanCacheIf(&desc, sizeof(desc));
  return ErrorCode::OK;
}

template <typename DescT>
int32_t AllocBufferImpl(DescT* table, uint32_t max_count, const char* name, void* buffer,
                        uint32_t size, SeggerRtt::Mode mode) noexcept
{
  EnsureInit();
  if (!IsValidMode(mode) || buffer == nullptr || size < 2u)
  {
    return -1;
  }

  for (uint32_t i = 0u; i < max_count; ++i)
  {
    if (table[i].buffer == nullptr)
    {
      if (ConfigBufferImpl(table, max_count, i, name, buffer, size, mode) ==
          ErrorCode::OK)
      {
        return static_cast<int32_t>(i);
      }
      return -1;
    }
  }
  return -1;
}

template <typename Desc>
ErrorCode SetBufferMode(Desc& desc, SeggerRtt::Mode mode) noexcept
{
  const uint32_t raw_mode = static_cast<uint32_t>(mode);
  if (!IsValidMode(mode))
  {
    return ErrorCode::ARG_ERR;
  }
  if (desc.buffer == nullptr || desc.size < 2u)
  {
    return ErrorCode::STATE_ERR;
  }
  const uint32_t updated = (desc.flags & ~SeggerRtt::MODE_MASK) | raw_mode;
  static_cast<volatile uint32_t&>(desc.flags) = updated;
  std::atomic_thread_fence(std::memory_order_release);
  CleanCacheIf(&desc.flags, sizeof(desc.flags));
  return ErrorCode::OK;
}

}  // namespace

void SeggerRtt::Init() noexcept { EnsureInit(); }

void SeggerRtt::Reset() noexcept { DoInit(); }

bool SeggerRtt::IsInitialized() noexcept { return IsReady(); }

ControlBlock& SeggerRtt::GetControlBlock() noexcept { return _SEGGER_RTT; }

void SeggerRtt::SetCacheOps(const CacheOps& ops) noexcept { g_rtt_state.cache_ops = ops; }

SeggerRtt::CacheOps SeggerRtt::GetCacheOps() noexcept { return g_rtt_state.cache_ops; }

ErrorCode SeggerRtt::ConfigUpBuffer(uint32_t index, const char* name, void* buffer,
                                    uint32_t size, Mode mode) noexcept
{
  return ConfigBufferImpl(_SEGGER_RTT.up, MAX_NUM_UP_BUFFERS, index, name, buffer, size,
                          mode);
}

ErrorCode SeggerRtt::ConfigDownBuffer(uint32_t index, const char* name, void* buffer,
                                      uint32_t size, Mode mode) noexcept
{
  return ConfigBufferImpl(_SEGGER_RTT.down, MAX_NUM_DOWN_BUFFERS, index, name, buffer,
                          size, mode);
}

int32_t SeggerRtt::AllocUpBuffer(const char* name, void* buffer, uint32_t size,
                                 Mode mode) noexcept
{
  return AllocBufferImpl(_SEGGER_RTT.up, MAX_NUM_UP_BUFFERS, name, buffer, size, mode);
}

int32_t SeggerRtt::AllocDownBuffer(const char* name, void* buffer, uint32_t size,
                                   Mode mode) noexcept
{
  return AllocBufferImpl(_SEGGER_RTT.down, MAX_NUM_DOWN_BUFFERS, name, buffer, size,
                         mode);
}

size_t SeggerRtt::GetUpBufferCapacity(uint32_t up_index) noexcept
{
  EnsureInit();
  if (up_index >= MAX_NUM_UP_BUFFERS)
  {
    return 0u;
  }
  const UpBufferDesc& desc = _SEGGER_RTT.up[up_index];
  if (desc.buffer == nullptr || desc.size < 2u)
  {
    return 0u;
  }
  return static_cast<size_t>(desc.size - 1u);
}

size_t SeggerRtt::GetDownBufferCapacity(uint32_t down_index) noexcept
{
  EnsureInit();
  if (down_index >= MAX_NUM_DOWN_BUFFERS)
  {
    return 0u;
  }
  const DownBufferDesc& desc = _SEGGER_RTT.down[down_index];
  if (desc.buffer == nullptr || desc.size < 2u)
  {
    return 0u;
  }
  return static_cast<size_t>(desc.size - 1u);
}

LIBXR_NOINLINE size_t SeggerRtt::GetAvailWriteSpace(uint32_t up_index) noexcept
{
  EnsureInit();
  return GetRingCount(_SEGGER_RTT.up, up_index, true);
}

LIBXR_NOINLINE size_t SeggerRtt::GetBytesInUpBuffer(uint32_t up_index) noexcept
{
  EnsureInit();
  return GetRingCount(_SEGGER_RTT.up, up_index);
}

size_t SeggerRtt::GetBytesInDownBuffer(uint32_t down_index) noexcept
{
  EnsureInit();
  return GetRingCount(_SEGGER_RTT.down, down_index);
}

LIBXR_NOINLINE bool SeggerRtt::HasData(uint32_t down_index) noexcept
{
  EnsureInit();
  return HasRingData(_SEGGER_RTT.down, down_index);
}

size_t SeggerRtt::WriteUpSpans(uint32_t up_index, const uint8_t* first, size_t first_size,
                               const uint8_t* second, size_t second_size,
                               Mode mode) noexcept
{
  EnsureInit();
  if (up_index >= MAX_NUM_UP_BUFFERS) [[unlikely]]
  {
    return 0u;
  }
  return WriteSpans(_SEGGER_RTT.up[up_index], first, first_size, second, second_size,
                    static_cast<uint32_t>(mode));
}

size_t SeggerRtt::ReadDownToSpans(uint32_t down_index, uint8_t* first, size_t first_size,
                                  uint8_t* second, size_t second_size) noexcept
{
  EnsureInit();
  if (down_index >= MAX_NUM_DOWN_BUFFERS) [[unlikely]]
  {
    return 0u;
  }
  return ReadSpans(_SEGGER_RTT.down[down_index], first, first_size, second, second_size);
}

size_t SeggerRtt::WriteNoLock(uint32_t up_index, const void* data, size_t size) noexcept
{
  EnsureInit();
  if (up_index >= MAX_NUM_UP_BUFFERS || data == nullptr) [[unlikely]]
  {
    return 0u;
  }
  return WriteSpans(_SEGGER_RTT.up[up_index], static_cast<const uint8_t*>(data), size,
                    nullptr, 0u, _SEGGER_RTT.up[up_index].flags & MODE_MASK);
}

size_t SeggerRtt::WriteSkipNoLock(uint32_t up_index, const void* data,
                                  size_t size) noexcept
{
  EnsureInit();
  if (up_index >= MAX_NUM_UP_BUFFERS) [[unlikely]]
  {
    return 0u;
  }
  // Constant span count and mode let the compiler discard split and trim handling.
  return WriteSpans(_SEGGER_RTT.up[up_index], static_cast<const uint8_t*>(data), size,
                    nullptr, 0u, static_cast<uint32_t>(Mode::NO_BLOCK_SKIP));
}

size_t SeggerRtt::WriteTrimNoLock(uint32_t up_index, const void* data,
                                  size_t size) noexcept
{
  return WriteUpSpans(up_index, static_cast<const uint8_t*>(data), size, nullptr, 0u,
                      Mode::NO_BLOCK_TRIM);
}

size_t SeggerRtt::ReadNoLock(uint32_t down_index, void* buffer, size_t size) noexcept
{
  EnsureInit();
  if (down_index >= MAX_NUM_DOWN_BUFFERS) [[unlikely]]
  {
    return 0u;
  }
  return ReadSpans(_SEGGER_RTT.down[down_index], static_cast<uint8_t*>(buffer), size,
                   nullptr, 0u);
}

bool SeggerRtt::PutCharNoLock(uint32_t up_index, char ch) noexcept
{
  EnsureInit();
  return PutCharImpl(up_index, ch);
}

size_t SeggerRtt::WriteStringNoLock(uint32_t up_index, const char* str) noexcept
{
  EnsureInit();
  if (up_index >= MAX_NUM_UP_BUFFERS || str == nullptr) [[unlikely]]
  {
    return 0u;
  }
  const UpBufferDesc& desc = _SEGGER_RTT.up[up_index];
  if (desc.buffer == nullptr || desc.size < 2u)
  {
    return 0u;
  }
  return WriteNoLock(up_index, str, std::strlen(str));
}

int32_t SeggerRtt::GetKeyNoLock(uint32_t down_index) noexcept
{
  EnsureInit();
  if (down_index >= MAX_NUM_DOWN_BUFFERS)
  {
    return -1;
  }
  DownBufferDesc* const desc = &_SEGGER_RTT.down[down_index];
  if (desc->buffer == nullptr || desc->size < 2u)
  {
    return -1;
  }
  InvalidateCacheIf(const_cast<const uint32_t*>(&desc->wr_off), sizeof(desc->wr_off));
  const uint32_t rd = desc->rd_off;
  const uint32_t wr = desc->wr_off;
  const uint32_t size = desc->size;
  if (rd == wr || rd >= size || wr >= size)
  {
    return -1;
  }
  std::atomic_thread_fence(std::memory_order_acquire);
  InvalidateCacheIf(desc->buffer + rd, 1u);
  const uint8_t ch = static_cast<uint8_t>(desc->buffer[rd]);
  std::atomic_thread_fence(std::memory_order_release);
  static_cast<volatile uint32_t&>(desc->rd_off) = rd + 1u == size ? 0u : rd + 1u;
  CleanCacheIf(&desc->rd_off, sizeof(desc->rd_off));
  return ch;
}

ErrorCode SeggerRtt::SetTerminal(uint8_t terminal_id) noexcept
{
  EnsureInit();
  if (terminal_id > MAX_TERMINAL_ID)
  {
    return ErrorCode::OUT_OF_RANGE;
  }

  const UpBufferDesc& desc = _SEGGER_RTT.up[0];
  if (desc.buffer == nullptr || desc.size < 2u)
  {
    return ErrorCode::STATE_ERR;
  }

  const uint8_t seq[2] = {0xFFu, static_cast<uint8_t>(TERMINAL_ID_CHARS[terminal_id])};
  // Terminal switch sequence must never be partially trimmed.
  const size_t written = WriteSkipNoLock(0u, seq, sizeof(seq));
  if (written != sizeof(seq))
  {
    return ErrorCode::FULL;
  }

  g_rtt_state.active_terminal = terminal_id;
  return ErrorCode::OK;
}

int32_t SeggerRtt::TerminalOut(uint8_t terminal_id, const char* str) noexcept
{
  EnsureInit();
  return TerminalOutImpl(terminal_id, str);
}

LIBXR_NOINLINE bool SeggerRtt::HasDataUp(uint32_t up_index) noexcept
{
  EnsureInit();
  return HasRingData(_SEGGER_RTT.up, up_index);
}

size_t SeggerRtt::WriteWithOverwriteNoLock(uint32_t up_index, const void* data,
                                           size_t size) noexcept
{
  EnsureInit();
  return WriteWithOverwriteImpl(up_index, data, size);
}

size_t SeggerRtt::ReadUpBufferNoLock(uint32_t up_index, void* buffer,
                                     size_t size) noexcept
{
  EnsureInit();
  return ReadUpBufferImpl(up_index, buffer, size);
}

size_t SeggerRtt::WriteDownBufferNoLock(uint32_t down_index, const void* data,
                                        size_t size, SeggerRtt::Mode mode) noexcept
{
  EnsureInit();
  return WriteDownBufferImpl(down_index, data, size, mode);
}

ErrorCode SeggerRtt::SetUpBufferMode(uint32_t up_index, Mode mode) noexcept
{
  EnsureInit();
  if (up_index >= MAX_NUM_UP_BUFFERS)
  {
    return ErrorCode::OUT_OF_RANGE;
  }
  return SetBufferMode(_SEGGER_RTT.up[up_index], mode);
}

ErrorCode SeggerRtt::SetDownBufferMode(uint32_t down_index, Mode mode) noexcept
{
  EnsureInit();
  if (down_index >= MAX_NUM_DOWN_BUFFERS)
  {
    return ErrorCode::OUT_OF_RANGE;
  }
  return SetBufferMode(_SEGGER_RTT.down[down_index], mode);
}

}  // namespace LibXR::Debug
