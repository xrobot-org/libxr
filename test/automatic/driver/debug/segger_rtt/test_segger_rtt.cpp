/**
 * @file test_segger_rtt.cpp
 * @brief SEGGER RTT 核心与 RttUart 宿主机单元测试 / Host unit tests for SEGGER RTT core
 *        and RttUart adapter.
 *
 * 模拟调试探针直接推进 `_SEGGER_RTT` 中的 `rd_off`/`wr_off`，验证控制块二进制 ABI、
 * 上下行环形缓冲回绕、非阻塞策略、全部 4 种 Operation 模式、Stream/STDIO/Terminal、
 * `DROP_ON_FULL` 无探针过载恢复、`BACKPRESSURE` 无损续传与 RX 反压零丢字节。
 * Simulates a debug probe advancing `rd_off`/`wr_off` directly in `_SEGGER_RTT` to
 * verify control-block ABI layout, up/down ring wrap-around, non-blocking modes, all 4
 * Operation modes, Stream/STDIO/Terminal integration, `DROP_ON_FULL` overload recovery,
 * `BACKPRESSURE` lossless resumption, and RX backpressure with zero lost bytes.
 */

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "debug/rtt_uart.hpp"
#include "debug/segger_rtt.hpp"
#include "debug/segger_rtt_lock.hpp"
#include "debug/segger_rtt_print.hpp"
#include "libxr.hpp"
#include "test_assert.hpp"

namespace
{

using LibXR::ConstRawData;
using LibXR::ErrorCode;
using LibXR::Mutex;
using LibXR::RamFS;
using LibXR::RawData;
using LibXR::ReadOperation;
using LibXR::Semaphore;
using LibXR::STDIO;
using LibXR::Terminal;
using LibXR::Thread;
using LibXR::UART;
using LibXR::WriteOperation;
using LibXR::WritePort;
using LibXR::Debug::ControlBlock;
using LibXR::Debug::DownBufferDesc;
using LibXR::Debug::RttUart;
using LibXR::Debug::SeggerRtt;
using LibXR::Debug::TxFullPolicy;
using LibXR::Debug::UpBufferDesc;

using PollingStatus = WriteOperation::OperationPollingStatus;

// 优先用非零通道检测误写通道 0，单通道配置复用通道 0。
// Prefer a nonzero channel to catch accidental use of channel 0 when available.
constexpr uint32_t PAIRED_CHANNELS =
    std::min(SeggerRtt::MAX_NUM_UP_BUFFERS, SeggerRtt::MAX_NUM_DOWN_BUFFERS);
constexpr uint32_t CH = PAIRED_CHANNELS > 1u ? 1u : 0u;

// 模拟 SWD/JTAG 调试探针，按 SEGGER RTT 协议直接读写控制块中的缓冲区和偏移量。
// Simulates an SWD/JTAG debug probe reading/writing ring buffers and offsets directly.
class MockProbe
{
 public:
  static std::vector<uint8_t> DrainUp(uint32_t up_index,
                                      size_t max_bytes = static_cast<size_t>(-1))
  {
    UpBufferDesc& desc = _SEGGER_RTT.up[up_index];
    TEST_ASSERT(desc.buffer != nullptr && desc.size >= 2u);

    const uint32_t wr_off = static_cast<const volatile uint32_t&>(desc.wr_off);
    std::atomic_thread_fence(std::memory_order_acquire);
    uint32_t rd_off = desc.rd_off;
    TEST_ASSERT(wr_off < desc.size && rd_off < desc.size);

    const uint32_t avail =
        (rd_off <= wr_off) ? (wr_off - rd_off) : (desc.size - (rd_off - wr_off));
    const size_t to_read = std::min<size_t>(avail, max_bytes);

    std::vector<uint8_t> out(to_read);
    for (size_t i = 0u; i < to_read; ++i)
    {
      out[i] = static_cast<uint8_t>(desc.buffer[rd_off]);
      rd_off = (rd_off + 1u == desc.size) ? 0u : (rd_off + 1u);
    }

    std::atomic_thread_fence(std::memory_order_release);
    desc.rd_off = rd_off;
    return out;
  }

  static std::string DrainUpString(uint32_t up_index,
                                   size_t max_bytes = static_cast<size_t>(-1))
  {
    const auto bytes = DrainUp(up_index, max_bytes);
    return std::string(reinterpret_cast<const char*>(bytes.data()), bytes.size());
  }

  static size_t InjectDown(uint32_t down_index, const uint8_t* data, size_t size)
  {
    DownBufferDesc& desc = _SEGGER_RTT.down[down_index];
    TEST_ASSERT(desc.buffer != nullptr && desc.size >= 2u);

    const uint32_t rd_off = static_cast<const volatile uint32_t&>(desc.rd_off);
    std::atomic_thread_fence(std::memory_order_acquire);
    uint32_t wr_off = desc.wr_off;
    TEST_ASSERT(wr_off < desc.size && rd_off < desc.size);

    const uint32_t free_space =
        (rd_off <= wr_off) ? (desc.size - 1u - wr_off + rd_off) : (rd_off - wr_off - 1u);
    const size_t to_write = std::min<size_t>(free_space, size);

    for (size_t i = 0u; i < to_write; ++i)
    {
      desc.buffer[wr_off] = static_cast<char>(data[i]);
      wr_off = (wr_off + 1u == desc.size) ? 0u : (wr_off + 1u);
    }

    std::atomic_thread_fence(std::memory_order_release);
    desc.wr_off = wr_off;
    return to_write;
  }

  static size_t InjectDownString(uint32_t down_index, const char* text)
  {
    return InjectDown(down_index, reinterpret_cast<const uint8_t*>(text),
                      std::strlen(text));
  }
};

// 保护全局 STDIO 绑定，测试结束时恢复原值以免影响其他用例。
// RAII guard saving and restoring global STDIO bindings.
struct StdioScope
{
  explicit StdioScope(LibXR::ReadPort* read, WritePort* write, Mutex* write_mutex,
                      WritePort::Stream* stream = nullptr)
      : prev_read(STDIO::read_),
        prev_write(STDIO::write_),
        prev_mutex(STDIO::write_mutex_),
        prev_stream(STDIO::write_stream_)
  {
    STDIO::read_ = read;
    STDIO::write_ = write;
    STDIO::write_mutex_ = write_mutex;
    STDIO::write_stream_ = stream;
  }

  ~StdioScope()
  {
    STDIO::read_ = prev_read;
    STDIO::write_ = prev_write;
    STDIO::write_mutex_ = prev_mutex;
    STDIO::write_stream_ = prev_stream;
  }

  StdioScope(const StdioScope&) = delete;
  StdioScope& operator=(const StdioScope&) = delete;

  LibXR::ReadPort* prev_read;
  WritePort* prev_write;
  Mutex* prev_mutex;
  WritePort::Stream* prev_stream;
};

struct CacheOpsScope
{
  explicit CacheOpsScope(const SeggerRtt::CacheOps& ops) : prev(SeggerRtt::GetCacheOps())
  {
    SeggerRtt::SetCacheOps(ops);
  }

  ~CacheOpsScope() { SeggerRtt::SetCacheOps(prev); }

  CacheOpsScope(const CacheOpsScope&) = delete;
  CacheOpsScope& operator=(const CacheOpsScope&) = delete;

  SeggerRtt::CacheOps prev;
};

std::vector<uint8_t> MakePattern(size_t length, uint8_t seed = 0x10u)
{
  std::vector<uint8_t> data(length);
  for (size_t i = 0u; i < length; ++i)
  {
    data[i] = static_cast<uint8_t>((seed + i * 37u) & 0xFFu);
  }
  return data;
}

// a. ControlBlock 二进制 ABI、逆序魔数初始化、幂等性与 CacheOps 钩子。
// a. ControlBlock ABI layout, reverse magic init, idempotency, and CacheOps hook.
// I/O cases need room for their payloads even with small or disabled default rings.
void ConfigureTestChannel()
{
  alignas(LIBXR_RTT_CACHE_LINE_SIZE) static std::array<char, 1024> up{};
  alignas(LIBXR_RTT_CACHE_LINE_SIZE) static std::array<char, 16> down{};
  TEST_ASSERT(SeggerRtt::ConfigUpBuffer(0u, "Test", up.data(), up.size()) ==
              ErrorCode::OK);
  TEST_ASSERT(SeggerRtt::ConfigDownBuffer(0u, "Test", down.data(), down.size()) ==
              ErrorCode::OK);
}

void CheckControlBlockAbiAndInit()
{
  static_assert(std::is_standard_layout_v<UpBufferDesc>);
  static_assert(std::is_standard_layout_v<DownBufferDesc>);
  static_assert(std::is_standard_layout_v<ControlBlock>);
  static_assert(offsetof(ControlBlock, id) == 0u);
  static_assert(offsetof(ControlBlock, max_num_up_buffers) == 16u);
  static_assert(offsetof(ControlBlock, max_num_down_buffers) == 20u);
  static_assert(offsetof(ControlBlock, up) == 24u);
  static_assert(offsetof(UpBufferDesc, name) < offsetof(UpBufferDesc, buffer));
  static_assert(offsetof(UpBufferDesc, buffer) < offsetof(UpBufferDesc, size));
  static_assert(offsetof(UpBufferDesc, size) < offsetof(UpBufferDesc, wr_off));
  static_assert(offsetof(UpBufferDesc, wr_off) < offsetof(UpBufferDesc, rd_off));
  static_assert(offsetof(UpBufferDesc, rd_off) < offsetof(UpBufferDesc, flags));
  static_assert(offsetof(DownBufferDesc, name) < offsetof(DownBufferDesc, buffer));
  static_assert(offsetof(DownBufferDesc, buffer) < offsetof(DownBufferDesc, size));
  static_assert(offsetof(DownBufferDesc, size) < offsetof(DownBufferDesc, wr_off));
  static_assert(offsetof(DownBufferDesc, wr_off) < offsetof(DownBufferDesc, rd_off));
  static_assert(offsetof(DownBufferDesc, rd_off) < offsetof(DownBufferDesc, flags));

  // 验证未初始化状态经 Init() 完成逆序魔数写入与通道 0 初始化。
  // Verify uninitialized state transitions cleanly via Init() with reverse magic write.
  _SEGGER_RTT.id[0] = '\0';
  TEST_ASSERT(!SeggerRtt::IsInitialized());
  SeggerRtt::Init();
  TEST_ASSERT(SeggerRtt::IsInitialized());

  SeggerRtt::Reset();
  TEST_ASSERT(SeggerRtt::IsInitialized());
  TEST_ASSERT(&SeggerRtt::GetControlBlock() == &_SEGGER_RTT);

  constexpr char EXPECTED_ID[16] = {'S', 'E', 'G',  'G',  'E',  'R',  ' ',  'R',
                                    'T', 'T', '\0', '\0', '\0', '\0', '\0', '\0'};
  TEST_ASSERT(std::memcmp(_SEGGER_RTT.id, EXPECTED_ID, sizeof(EXPECTED_ID)) == 0);
  TEST_ASSERT(_SEGGER_RTT.max_num_up_buffers ==
              static_cast<int32_t>(SeggerRtt::MAX_NUM_UP_BUFFERS));
  TEST_ASSERT(_SEGGER_RTT.max_num_down_buffers ==
              static_cast<int32_t>(SeggerRtt::MAX_NUM_DOWN_BUFFERS));

  const auto check_default = [](const auto& desc, uint32_t size, size_t capacity)
  {
    TEST_ASSERT(desc.size == size);
    TEST_ASSERT(desc.wr_off == 0u && desc.rd_off == 0u);
    if (size == 0u)
    {
      TEST_ASSERT(!desc.name && !desc.buffer && capacity == 0u);
      return;
    }
    TEST_ASSERT(desc.name && std::strcmp(desc.name, "Terminal") == 0);
    TEST_ASSERT(desc.buffer && capacity == size - 1u);
    TEST_ASSERT(reinterpret_cast<uintptr_t>(desc.buffer) % LIBXR_RTT_CACHE_LINE_SIZE ==
                0u);
  };
  TEST_ASSERT(reinterpret_cast<uintptr_t>(&_SEGGER_RTT) % LIBXR_RTT_CACHE_LINE_SIZE ==
              0u);
  check_default(_SEGGER_RTT.up[0], SeggerRtt::UP0_BUFFER_SIZE,
                SeggerRtt::GetUpBufferCapacity(0u));
  check_default(_SEGGER_RTT.down[0], SeggerRtt::DOWN0_BUFFER_SIZE,
                SeggerRtt::GetDownBufferCapacity(0u));
  ConfigureTestChannel();

  // 幂等性：再次调用 Init() 不会清空已有偏移或已分配通道。
  // Idempotency: a second Init() must preserve existing offsets and extra channels.
  const uint8_t probe_msg[4] = {'T', 'E', 'S', 'T'};
  TEST_ASSERT(SeggerRtt::WriteNoLock(0u, probe_msg, sizeof(probe_msg)) == 4u);
  std::array<char, 16> ch1_buf{};
  if constexpr (SeggerRtt::MAX_NUM_UP_BUFFERS > 1u)
  {
    TEST_ASSERT(SeggerRtt::ConfigUpBuffer(1u, "Ch1", ch1_buf.data(), ch1_buf.size(),
                                          SeggerRtt::Mode::NO_BLOCK_TRIM) ==
                ErrorCode::OK);
  }
  SeggerRtt::Init();
  TEST_ASSERT(SeggerRtt::GetBytesInUpBuffer(0u) == 4u);
  if constexpr (SeggerRtt::MAX_NUM_UP_BUFFERS > 1u)
  {
    TEST_ASSERT(_SEGGER_RTT.up[1].buffer == ch1_buf.data());
  }
  TEST_ASSERT(MockProbe::DrainUpString(0u) == "TEST");

  // 验证可选 CacheOps 钩子在写入与读取路径中被调用，且离开作用域后恢复默认。
  // Verify optional CacheOps hooks fire on init/write/read and restore cleanly.
  static std::atomic<size_t> clean_calls{0u};
  static std::atomic<size_t> invalidate_calls{0u};
  clean_calls.store(0u);
  invalidate_calls.store(0u);
  {
    CacheOpsScope cache_scope(SeggerRtt::CacheOps{
        [](const void*, size_t) { clean_calls.fetch_add(1u); },
        [](const void*, size_t) { invalidate_calls.fetch_add(1u); },
    });
    SeggerRtt::Reset();
    ConfigureTestChannel();
#if LIBXR_RTT_ENABLE_CACHE_OPS
    TEST_ASSERT(clean_calls.load() > 0u);

    const size_t clean_before = clean_calls.load();
    const size_t inv_before = invalidate_calls.load();
    TEST_ASSERT(SeggerRtt::WriteNoLock(0u, probe_msg, sizeof(probe_msg)) == 4u);
    TEST_ASSERT(clean_calls.load() > clean_before);
    TEST_ASSERT(invalidate_calls.load() > inv_before);

    const size_t inv_up_q = invalidate_calls.load();
    TEST_ASSERT(SeggerRtt::GetBytesInUpBuffer(0u) == 4u);
    TEST_ASSERT(invalidate_calls.load() > inv_up_q);

    const size_t clean_put = clean_calls.load();
    const size_t inv_put = invalidate_calls.load();
    TEST_ASSERT(SeggerRtt::PutCharNoLock(0u, '!') == true);
    TEST_ASSERT(clean_calls.load() > clean_put);
    TEST_ASSERT(invalidate_calls.load() > inv_put);

    const size_t clean_spans = clean_calls.load();
    const size_t inv_spans = invalidate_calls.load();
    const uint8_t span_a[2] = {'A', 'B'};
    const uint8_t span_b[2] = {'C', 'D'};
    TEST_ASSERT(SeggerRtt::WriteUpSpans(0u, span_a, sizeof(span_a), span_b,
                                        sizeof(span_b),
                                        SeggerRtt::Mode::NO_BLOCK_SKIP) == 4u);
    TEST_ASSERT(clean_calls.load() > clean_spans);
    TEST_ASSERT(invalidate_calls.load() > inv_spans);

    const size_t clean_term = clean_calls.load();
    const size_t inv_term = invalidate_calls.load();
    TEST_ASSERT(SeggerRtt::TerminalOut(1u, "hi") == 2);
    TEST_ASSERT(clean_calls.load() > clean_term);
    TEST_ASSERT(invalidate_calls.load() > inv_term);
    (void)MockProbe::DrainUp(0u);

    TEST_ASSERT(MockProbe::InjectDownString(0u, "ok1234") == 6u);
    const size_t inv_dn_q = invalidate_calls.load();
    TEST_ASSERT(SeggerRtt::GetBytesInDownBuffer(0u) == 6u);
    TEST_ASSERT(invalidate_calls.load() > inv_dn_q);

    uint8_t rx[4] = {};
    const size_t inv_before_rx = invalidate_calls.load();
    const size_t clean_before_rx = clean_calls.load();
    TEST_ASSERT(SeggerRtt::ReadNoLock(0u, rx, 2u) == 2u);
    TEST_ASSERT(invalidate_calls.load() > inv_before_rx);
    TEST_ASSERT(clean_calls.load() > clean_before_rx);

    uint8_t rx_a[2] = {};
    uint8_t rx_b[2] = {};
    const size_t inv_rx_spans = invalidate_calls.load();
    const size_t clean_rx_spans = clean_calls.load();
    TEST_ASSERT(SeggerRtt::ReadDownToSpans(0u, rx_a, sizeof(rx_a), rx_b, sizeof(rx_b)) ==
                4u);
    TEST_ASSERT(invalidate_calls.load() > inv_rx_spans);
    TEST_ASSERT(clean_calls.load() > clean_rx_spans);
    TEST_ASSERT(std::memcmp(rx_a, "12", 2u) == 0);
    TEST_ASSERT(std::memcmp(rx_b, "34", 2u) == 0);
#else
    TEST_ASSERT(clean_calls.load() == 0u);
    TEST_ASSERT(invalidate_calls.load() == 0u);
#endif
  }
  TEST_ASSERT(SeggerRtt::GetCacheOps().clean == nullptr);
  TEST_ASSERT(SeggerRtt::GetCacheOps().invalidate == nullptr);
}

// b. 上下行回绕、单段/两段读写、NO_BLOCK_SKIP vs NO_BLOCK_TRIM、Config/Alloc 与
//    SetTerminal/TerminalOut。
// b. Ring wrap-around, 1/2-span I/O, SKIP vs TRIM, Config/Alloc, SetTerminal/TerminalOut.
void CheckRingBufferCoreOperations()
{
  SeggerRtt::Reset();
  ConfigureTestChannel();

  // 参数校验与 AllocUpBuffer / AllocDownBuffer 槽位分配。
  // Argument validation and AllocUpBuffer / AllocDownBuffer slot exhaustion.
  std::array<char, 16> up1{}, dn1{};
  TEST_ASSERT(SeggerRtt::ConfigUpBuffer(SeggerRtt::MAX_NUM_UP_BUFFERS, "bad", up1.data(),
                                        16u) == ErrorCode::OUT_OF_RANGE);
  TEST_ASSERT(SeggerRtt::ConfigUpBuffer(CH, "bad", nullptr, 16u) == ErrorCode::PTR_NULL);
  TEST_ASSERT(SeggerRtt::ConfigUpBuffer(0u, "bad", nullptr, 16u) == ErrorCode::PTR_NULL);
  TEST_ASSERT(SeggerRtt::ConfigUpBuffer(CH, "bad", up1.data(), 1u) == ErrorCode::ARG_ERR);
  TEST_ASSERT(SeggerRtt::ConfigDownBuffer(SeggerRtt::MAX_NUM_DOWN_BUFFERS, "bad",
                                          dn1.data(), 16u) == ErrorCode::OUT_OF_RANGE);
  TEST_ASSERT(SeggerRtt::ConfigDownBuffer(CH, "bad", nullptr, 16u) ==
              ErrorCode::PTR_NULL);
  TEST_ASSERT(SeggerRtt::ConfigDownBuffer(CH, "bad", dn1.data(), 1u) ==
              ErrorCode::ARG_ERR);

  // 通道 0 传 nullptr/0 只更新 flags 和可选 name，保留原缓冲区。
  // Channel 0 with nullptr/0 updates flags and optional name while keeping buffer.
  char* const orig_up0_buf = _SEGGER_RTT.up[0].buffer;
  TEST_ASSERT(SeggerRtt::ConfigUpBuffer(0u, "Term0", nullptr, 0u,
                                        SeggerRtt::Mode::NO_BLOCK_TRIM) == ErrorCode::OK);
  TEST_ASSERT(_SEGGER_RTT.up[0].buffer == orig_up0_buf);
  TEST_ASSERT(std::strcmp(_SEGGER_RTT.up[0].name, "Term0") == 0);
  TEST_ASSERT((_SEGGER_RTT.up[0].flags & SeggerRtt::MODE_MASK) ==
              static_cast<uint32_t>(SeggerRtt::Mode::NO_BLOCK_TRIM));

  TEST_ASSERT(SeggerRtt::AllocUpBuffer("bad", nullptr, 16u) == -1);
  TEST_ASSERT(SeggerRtt::AllocUpBuffer("bad", up1.data(), 1u) == -1);
  // 通道 0 已配置，逐一分配剩余槽位，分别检查两个方向的实际容量。
  // Channel 0 is occupied. Exhaust each direction independently.
  std::vector<std::array<char, 16>> up(SeggerRtt::MAX_NUM_UP_BUFFERS);
  std::vector<std::array<char, 16>> down(SeggerRtt::MAX_NUM_DOWN_BUFFERS);
  for (size_t i = 1; i < up.size(); ++i)
  {
    TEST_ASSERT(SeggerRtt::AllocUpBuffer("Up", up[i].data(), up[i].size()) ==
                static_cast<int32_t>(i));
  }
  for (size_t i = 1; i < down.size(); ++i)
  {
    TEST_ASSERT(SeggerRtt::AllocDownBuffer("Down", down[i].data(), down[i].size()) ==
                static_cast<int32_t>(i));
  }
  TEST_ASSERT(SeggerRtt::AllocUpBuffer("Full", up1.data(), up1.size()) == -1);
  TEST_ASSERT(SeggerRtt::AllocDownBuffer("Full", dn1.data(), dn1.size()) == -1);
  TEST_ASSERT(SeggerRtt::ConfigUpBuffer(CH, "Skip", up1.data(), up1.size()) ==
              ErrorCode::OK);
  TEST_ASSERT(SeggerRtt::ConfigDownBuffer(CH, "Down", dn1.data(), dn1.size()) ==
              ErrorCode::OK);

  // 上行 16 字节环（有效容量 15 字节）回绕 + 单段/两段 WriteUpSpans + SKIP/TRIM。
  // Up-buffer 16-byte ring (capacity 15) wrap-around, 1/2-span writes, SKIP vs TRIM.
  TEST_ASSERT(SeggerRtt::GetUpBufferCapacity(CH) == 15u);
  TEST_ASSERT(SeggerRtt::GetAvailWriteSpace(CH) == 15u);

  const auto p1 = MakePattern(10u, 0x01u);
  TEST_ASSERT(SeggerRtt::WriteUpSpans(CH, p1.data(), p1.size(), nullptr, 0u,
                                      SeggerRtt::Mode::NO_BLOCK_SKIP) == 10u);
  TEST_ASSERT(SeggerRtt::GetBytesInUpBuffer(CH) == 10u);
  TEST_ASSERT(SeggerRtt::GetAvailWriteSpace(CH) == 5u);

  // 仅剩 5 字节：6 字节 SKIP 必须返回 0 且不改动偏移；TRIM 必须写入前 5 字节。
  // 5 bytes free: 6-byte SKIP returns 0 untouched; TRIM writes the exact 5-byte prefix.
  const auto p2 = MakePattern(6u, 0xA0u);
  TEST_ASSERT(SeggerRtt::WriteUpSpans(CH, p2.data(), 3u, p2.data() + 3u, 3u,
                                      SeggerRtt::Mode::NO_BLOCK_SKIP) == 0u);
  TEST_ASSERT(SeggerRtt::GetBytesInUpBuffer(CH) == 10u);
  TEST_ASSERT(SeggerRtt::WriteUpSpans(CH, p2.data(), 3u, p2.data() + 3u, 3u,
                                      SeggerRtt::Mode::NO_BLOCK_TRIM) == 5u);
  TEST_ASSERT(SeggerRtt::GetBytesInUpBuffer(CH) == 15u);
  TEST_ASSERT(SeggerRtt::GetAvailWriteSpace(CH) == 0u);

  // 探针先读走 10 字节（rd_off=10, wr_off=15），再进行跨尾回绕的两段写入。
  // Probe drains 10 bytes (rd_off=10, wr_off=15), then test two-span wrap-around write.
  TEST_ASSERT(MockProbe::DrainUp(CH, 10u) == p1);
  TEST_ASSERT(_SEGGER_RTT.up[CH].rd_off == 10u);
  TEST_ASSERT(_SEGGER_RTT.up[CH].wr_off == 15u);
  TEST_ASSERT(SeggerRtt::GetAvailWriteSpace(CH) == 10u);

  const auto p3 = MakePattern(9u, 0x50u);
  TEST_ASSERT(SeggerRtt::WriteUpSpans(CH, p3.data(), 4u, p3.data() + 4u, 5u,
                                      SeggerRtt::Mode::NO_BLOCK_SKIP) == 9u);
  // 15 + 9 = 24 mod 16 -> wr_off == 8（发生回绕）。
  // 15 + 9 = 24 mod 16 -> wr_off == 8 (wrapped around ring end).
  TEST_ASSERT(_SEGGER_RTT.up[CH].wr_off == 8u);
  TEST_ASSERT(SeggerRtt::GetBytesInUpBuffer(CH) == 14u);
  TEST_ASSERT(SeggerRtt::GetAvailWriteSpace(CH) == 1u);

  std::vector<uint8_t> expected_tail(p2.begin(), p2.begin() + 5);
  expected_tail.insert(expected_tail.end(), p3.begin(), p3.end());
  TEST_ASSERT(MockProbe::DrainUp(CH) == expected_tail);
  TEST_ASSERT(SeggerRtt::GetBytesInUpBuffer(CH) == 0u);
  TEST_ASSERT(SeggerRtt::GetAvailWriteSpace(CH) == 15u);

  // 无效参数与零长度边界检查（WriteUpSpans / ReadDownToSpans）。
  // Invalid-argument and zero-length edge checks (WriteUpSpans / ReadDownToSpans).
  const uint8_t dummy_byte = 0x5Au;
  uint8_t dummy_out = 0u;
  TEST_ASSERT(SeggerRtt::WriteUpSpans(SeggerRtt::MAX_NUM_UP_BUFFERS, &dummy_byte, 1u,
                                      nullptr, 0u, SeggerRtt::Mode::NO_BLOCK_SKIP) == 0u);
  TEST_ASSERT(SeggerRtt::WriteUpSpans(CH, nullptr, 1u, nullptr, 0u,
                                      SeggerRtt::Mode::NO_BLOCK_SKIP) == 0u);
  TEST_ASSERT(SeggerRtt::WriteUpSpans(CH, &dummy_byte, 0u, nullptr, 1u,
                                      SeggerRtt::Mode::NO_BLOCK_SKIP) == 0u);
  TEST_ASSERT(SeggerRtt::WriteUpSpans(CH, nullptr, 0u, nullptr, 0u,
                                      SeggerRtt::Mode::NO_BLOCK_SKIP) == 0u);
  TEST_ASSERT(SeggerRtt::WriteUpSpans(CH, nullptr, 0u, &dummy_byte, 1u,
                                      SeggerRtt::Mode::NO_BLOCK_SKIP) == 1u);
  TEST_ASSERT(MockProbe::DrainUp(CH) == std::vector<uint8_t>{0x5Au});
  TEST_ASSERT(SeggerRtt::ReadDownToSpans(SeggerRtt::MAX_NUM_DOWN_BUFFERS, &dummy_out, 1u,
                                         nullptr, 0u) == 0u);
  TEST_ASSERT(SeggerRtt::ReadDownToSpans(CH, nullptr, 1u, nullptr, 0u) == 0u);
  TEST_ASSERT(SeggerRtt::ReadDownToSpans(CH, &dummy_out, 0u, nullptr, 1u) == 0u);
  TEST_ASSERT(SeggerRtt::ReadDownToSpans(CH, nullptr, 0u, nullptr, 0u) == 0u);

  // 只有一个上行通道时在原通道切换模式。
  // Use a separate TRIM channel if available, otherwise switch the same channel.
  constexpr uint32_t TRIM_CH = (CH + 1u) % SeggerRtt::MAX_NUM_UP_BUFFERS;
  const auto big = MakePattern(20u, 0x33u);
  TEST_ASSERT(SeggerRtt::WriteNoLock(CH, big.data(), big.size()) == 0u);
  TEST_ASSERT(SeggerRtt::ConfigUpBuffer(TRIM_CH, "Trim", up[TRIM_CH].data(), 16u,
                                        SeggerRtt::Mode::NO_BLOCK_TRIM) == ErrorCode::OK);
  TEST_ASSERT(SeggerRtt::WriteNoLock(TRIM_CH, big.data(), big.size()) == 15u);
  TEST_ASSERT(MockProbe::DrainUp(TRIM_CH) ==
              std::vector<uint8_t>(big.begin(), big.begin() + 15));

  // 下行 16 字节环（有效容量 15 字节）单段/两段 ReadDownToSpans 回绕测试。
  // Down-buffer 16-byte ring wrap-around with single-span and two-span ReadDownToSpans.
  const auto d1 = MakePattern(11u, 0x70u);
  TEST_ASSERT(MockProbe::InjectDown(CH, d1.data(), d1.size()) == 11u);
  TEST_ASSERT(SeggerRtt::GetBytesInDownBuffer(CH) == 11u);
  std::array<uint8_t, 11> rx1{};
  TEST_ASSERT(SeggerRtt::ReadNoLock(CH, rx1.data(), rx1.size()) == 11u);
  TEST_ASSERT(std::memcmp(rx1.data(), d1.data(), d1.size()) == 0);
  TEST_ASSERT(_SEGGER_RTT.down[CH].rd_off == 11u);
  TEST_ASSERT(_SEGGER_RTT.down[CH].wr_off == 11u);

  // 注入 12 字节跨过环尾（11 -> 16 -> 7），用两段目标缓冲（5 + 7）一次读完。
  // Inject 12 bytes wrapping across ring end (11 -> 16 -> 7) and read into two spans.
  const auto d2 = MakePattern(12u, 0xC1u);
  TEST_ASSERT(MockProbe::InjectDown(CH, d2.data(), d2.size()) == 12u);
  TEST_ASSERT(_SEGGER_RTT.down[CH].wr_off == 7u);
  TEST_ASSERT(SeggerRtt::GetBytesInDownBuffer(CH) == 12u);

  std::array<uint8_t, 5> span_a{};
  std::array<uint8_t, 7> span_b{};
  TEST_ASSERT(SeggerRtt::ReadDownToSpans(CH, span_a.data(), span_a.size(), span_b.data(),
                                         span_b.size()) == 12u);
  TEST_ASSERT(std::memcmp(span_a.data(), d2.data(), 5u) == 0);
  TEST_ASSERT(std::memcmp(span_b.data(), d2.data() + 5u, 7u) == 0);
  TEST_ASSERT(SeggerRtt::GetBytesInDownBuffer(CH) == 0u);
  TEST_ASSERT(_SEGGER_RTT.down[CH].rd_off == 7u);

  // SetTerminal 与 TerminalOut 测试（正常切换、还原、越界、SKIP/TRIM 空间边界）。
  // SetTerminal and TerminalOut checks (switch, restore, bounds, SKIP/TRIM edge cases).
  SeggerRtt::Reset();
  ConfigureTestChannel();
  TEST_ASSERT(SeggerRtt::SetTerminal(16u) == ErrorCode::OUT_OF_RANGE);
  TEST_ASSERT(SeggerRtt::TerminalOut(16u, "x") == -1);
  TEST_ASSERT(SeggerRtt::TerminalOut(0u, nullptr) == -1);

  TEST_ASSERT(SeggerRtt::SetTerminal(2u) == ErrorCode::OK);
  {
    const auto seq = MockProbe::DrainUp(0u);
    TEST_ASSERT(seq.size() == 2u && seq[0] == 0xFFu && seq[1] == '2');
  }
  TEST_ASSERT(SeggerRtt::TerminalOut(10u, "hello") == 5);
  {
    const auto out = MockProbe::DrainUp(0u);
    const std::vector<uint8_t> expected{0xFFu, 'A', 'h', 'e', 'l', 'l', 'o', 0xFFu, '2'};
    TEST_ASSERT(out == expected);
  }

  // 在小通道 0 上检查 SetTerminal 的 FULL 与 TerminalOut 的 SKIP/TRIM 截断。
  // Check SetTerminal FULL and TerminalOut SKIP/TRIM boundaries on a tiny channel 0.
  std::array<char, 8> tiny_up0{};  // 有效容量 7 字节 / Effective capacity 7 bytes.
  TEST_ASSERT(SeggerRtt::ConfigUpBuffer(0u, "Tiny", tiny_up0.data(), 8u,
                                        SeggerRtt::Mode::NO_BLOCK_SKIP) == ErrorCode::OK);
  // 7 字节空间放不下 4 字节切换头尾 + 5 字节负载，SKIP 应返回 0 且缓冲保持空。
  // 7 bytes cannot hold 4-byte switches + 5-byte payload; SKIP returns 0 cleanly.
  TEST_ASSERT(SeggerRtt::TerminalOut(5u, "12345") == 0);
  TEST_ASSERT(SeggerRtt::GetBytesInUpBuffer(0u) == 0u);

  // 切到 TRIM 后 7 字节空间可写 3 字节负载 + 4 字节切入/切出序列。
  // Under TRIM, 7 bytes hold 3 payload bytes + 4-byte switch-in/switch-back sequences.
  TEST_ASSERT(SeggerRtt::ConfigUpBuffer(0u, nullptr, nullptr, 0u,
                                        SeggerRtt::Mode::NO_BLOCK_TRIM) == ErrorCode::OK);
  TEST_ASSERT(SeggerRtt::TerminalOut(5u, "12345") == 3);
  {
    const auto out = MockProbe::DrainUp(0u);
    const std::vector<uint8_t> expected{0xFFu, '5', '1', '2', '3', 0xFFu, '2'};
    TEST_ASSERT(out == expected);
  }

  // 写入 6 字节后仅剩 1 字节：SetTerminal 必须返回 FULL，TerminalOut 返回 -1。
  // With 1 byte free: SetTerminal returns FULL and TerminalOut returns -1.
  const uint8_t fill6[6] = {'a', 'b', 'c', 'd', 'e', 'f'};
  TEST_ASSERT(SeggerRtt::WriteNoLock(0u, fill6, sizeof(fill6)) == 6u);
  TEST_ASSERT(SeggerRtt::SetTerminal(1u) == ErrorCode::FULL);
  TEST_ASSERT(SeggerRtt::TerminalOut(1u, "z") == -1);
  TEST_ASSERT(MockProbe::DrainUpString(0u) == "abcdef");

  // 偏移位于环尾附近（rd_off=wr_off=5）时执行 TerminalOut，验证跨尾回绕完整性。
  // Execute TerminalOut with rd_off=wr_off=5 to verify wrap-around across ring end.
  TEST_ASSERT(_SEGGER_RTT.up[0].wr_off == 5u && _SEGGER_RTT.up[0].rd_off == 5u);
  TEST_ASSERT(SeggerRtt::TerminalOut(3u, "XY") == 2);
  {
    const auto out = MockProbe::DrainUp(0u);
    const std::vector<uint8_t> expected{0xFFu, '3', 'X', 'Y', 0xFFu, '2'};
    TEST_ASSERT(out == expected);
  }
}

// c. RttUart：SetConfig 返回 NOT_SUPPORT，全部 4 种 Operation 模式（TX/RX）及回调重入。
// c. RttUart: SetConfig returns NOT_SUPPORT, all 4 Operation modes (TX/RX) & reentry.
void CheckRttUartOperationModes()
{
  SeggerRtt::Reset();
  ConfigureTestChannel();
  RttUart rtt(0u, 0u, 128u, 256u, 8u, TxFullPolicy::DROP_ON_FULL);
  UART& uart = rtt;

  // SetConfig 在任务与 ISR 上下文均返回 NOT_SUPPORT。
  // SetConfig returns NOT_SUPPORT in both task and ISR contexts.
  const UART::Configuration cfg{115200u, UART::Parity::NO_PARITY, 8u, 1u};
  TEST_ASSERT(uart.SetConfig(cfg, false) == ErrorCode::NOT_SUPPORT);
  TEST_ASSERT(uart.SetConfig(cfg, true) == ErrorCode::NOT_SUPPORT);

  // 1) OperationType::NONE (TX & RX)
  {
    const char tx[] = "mode-none";
    WriteOperation tx_op;
    TEST_ASSERT(tx_op.type == WriteOperation::OperationType::NONE);
    TEST_ASSERT(uart.Write(ConstRawData{tx, std::strlen(tx)}, tx_op) == ErrorCode::OK);
    TEST_ASSERT(MockProbe::DrainUpString(0u) == "mode-none");

    std::array<char, 8> rx{};
    ReadOperation rx_op;
    TEST_ASSERT(rx_op.type == ReadOperation::OperationType::NONE);
    TEST_ASSERT(uart.Read(RawData{rx.data(), 5u}, rx_op) == ErrorCode::OK);
    TEST_ASSERT(MockProbe::InjectDownString(0u, "hello") == 5u);
    rtt.Poll(false);
    TEST_ASSERT(std::memcmp(rx.data(), "hello", 5u) == 0);
  }

  // 2) OperationType::POLLING (TX & deferred RX)
  {
    const char tx[] = "mode-poll";
    std::atomic<PollingStatus> tx_status{PollingStatus::READY};
    WriteOperation tx_op(tx_status);
    TEST_ASSERT(tx_op.type == WriteOperation::OperationType::POLLING);
    TEST_ASSERT(uart.Write(ConstRawData{tx, std::strlen(tx)}, tx_op) == ErrorCode::OK);
    TEST_ASSERT(tx_status.load(std::memory_order_acquire) == PollingStatus::DONE);
    TEST_ASSERT(MockProbe::DrainUpString(0u) == "mode-poll");

    std::array<char, 8> rx{};
    std::atomic<PollingStatus> rx_status{PollingStatus::READY};
    ReadOperation rx_op(rx_status);
    TEST_ASSERT(rx_op.type == ReadOperation::OperationType::POLLING);
    TEST_ASSERT(uart.Read(RawData{rx.data(), 6u}, rx_op) == ErrorCode::OK);
    TEST_ASSERT(rx_status.load(std::memory_order_acquire) == PollingStatus::RUNNING);

    TEST_ASSERT(MockProbe::InjectDownString(0u, "rxpoll") == 6u);
    rtt.Poll(false);
    TEST_ASSERT(rx_status.load(std::memory_order_acquire) == PollingStatus::DONE);
    TEST_ASSERT(std::memcmp(rx.data(), "rxpoll", 6u) == 0);
  }

  // 3) OperationType::CALLBACK (TX + 回调内续写, RX + in_isr 透传)
  // 3) OperationType::CALLBACK (TX + write from callback, RX + in_isr propagation)
  {
    struct TxCbCtx
    {
      UART* uart;
      unsigned calls = 0u;
      std::vector<bool> seen_isr{};
    } tx_ctx{&uart};

    auto tx_cb = LibXR::Callback<ErrorCode>::Create(
        [](bool in_isr, TxCbCtx* self, ErrorCode ec)
        {
          TEST_ASSERT(ec == ErrorCode::OK);
          self->seen_isr.push_back(in_isr);
          if (++self->calls == 1u)
          {
            static constexpr char FOLLOWUP[] = "-cb2";
            WriteOperation next_op;
            TEST_ASSERT(self->uart->Write(ConstRawData{FOLLOWUP, 4u}, next_op, in_isr) ==
                        ErrorCode::OK);
          }
        },
        &tx_ctx);
    WriteOperation tx_op(tx_cb);
    TEST_ASSERT(tx_op.type == WriteOperation::OperationType::CALLBACK);
    static constexpr char FIRST[] = "cb1";
    TEST_ASSERT(uart.Write(ConstRawData{FIRST, 3u}, tx_op, false) == ErrorCode::OK);
    TEST_ASSERT(tx_ctx.calls == 1u);
    TEST_ASSERT(tx_ctx.seen_isr.size() == 1u && tx_ctx.seen_isr[0] == false);
    TEST_ASSERT(MockProbe::DrainUpString(0u) == "cb1-cb2");

    struct RxCbCtx
    {
      unsigned calls = 0u;
      bool last_in_isr = false;
    } rx_ctx;

    auto rx_cb = LibXR::Callback<ErrorCode>::Create(
        [](bool in_isr, RxCbCtx* self, ErrorCode ec)
        {
          TEST_ASSERT(ec == ErrorCode::OK);
          ++self->calls;
          self->last_in_isr = in_isr;
        },
        &rx_ctx);
    std::array<char, 8> rx{};
    ReadOperation rx_op(rx_cb);
    TEST_ASSERT(rx_op.type == ReadOperation::OperationType::CALLBACK);
    TEST_ASSERT(uart.Read(RawData{rx.data(), 4u}, rx_op, false) == ErrorCode::OK);
    TEST_ASSERT(rx_ctx.calls == 0u);
    TEST_ASSERT(MockProbe::InjectDownString(0u, "isr!") == 4u);
    rtt.Poll(true);
    TEST_ASSERT(rx_ctx.calls == 1u);
    TEST_ASSERT(rx_ctx.last_in_isr == true);
    TEST_ASSERT(std::memcmp(rx.data(), "isr!", 4u) == 0);
  }

  // 4) OperationType::BLOCK (TX 立即完成、RX 跨线程唤醒及超时安全退回)
  // 4) OperationType::BLOCK (immediate TX, cross-thread RX wake, and RX timeout)
  {
    Semaphore tx_sem;
    WriteOperation tx_op(tx_sem, 200u);
    TEST_ASSERT(tx_op.type == WriteOperation::OperationType::BLOCK);
    static constexpr char BLOCK_TX[] = "mode-block";
    TEST_ASSERT(uart.Write(ConstRawData{BLOCK_TX, 10u}, tx_op) == ErrorCode::OK);
    TEST_ASSERT(tx_sem.Value() == 0u);
    TEST_ASSERT(MockProbe::DrainUpString(0u) == "mode-block");

    // RX BLOCK 超时：无主机输入时返回 TIMEOUT 且不遗留信号量计数。
    // RX BLOCK timeout: returns TIMEOUT without host input and leaves no sem token.
    Semaphore timeout_sem;
    ReadOperation timeout_op(timeout_sem, 15u);
    std::array<uint8_t, 4> unused_rx{};
    TEST_ASSERT(uart.Read(RawData{unused_rx.data(), unused_rx.size()}, timeout_op) ==
                ErrorCode::TIMEOUT);
    TEST_ASSERT(timeout_sem.Value() == 0u);

    // RX BLOCK 跨线程完成：后台线程等待，主线程注入数据并 Poll 唤醒。
    // RX BLOCK cross-thread wake: worker blocks on Read, main thread injects + Polls.
    struct BlockRxCtx
    {
      UART* uart;
      Semaphore* started;
      Semaphore* done;
      std::array<char, 8> buf{};
      ErrorCode result = ErrorCode::FAILED;
    } block_ctx{&uart, nullptr, nullptr};
    Semaphore started;
    Semaphore done;
    block_ctx.started = &started;
    block_ctx.done = &done;

    Thread reader;
    reader.Create<BlockRxCtx*>(
        &block_ctx,
        [](BlockRxCtx* ctx)
        {
          Semaphore sem;
          ReadOperation op(sem, 1000u);
          ctx->started->Post();
          ctx->result = ctx->uart->Read(RawData{ctx->buf.data(), 7u}, op);
          TEST_ASSERT(sem.Value() == 0u);
          ctx->done->Post();
        },
        "rtt_block_rx", 4096u, Thread::Priority::MEDIUM);

    TEST_ASSERT(started.Wait(1000u) == ErrorCode::OK);
    Thread::Sleep(5u);
    TEST_ASSERT(MockProbe::InjectDownString(0u, "wake-up") == 7u);
    rtt.Poll(false);
    TEST_ASSERT(done.Wait(1000u) == ErrorCode::OK);
    TEST_ASSERT(reader.Join() == ErrorCode::OK);
    TEST_ASSERT(block_ctx.result == ErrorCode::OK);
    TEST_ASSERT(std::memcmp(block_ctx.buf.data(), "wake-up", 7u) == 0);
  }
}

// d. Stream、STDIO::Printf/Print 与 Terminal 命令执行集成测试。
// ISR 仅提交，任务按 FIFO 结算；覆盖回调重入、端口饱和与探针恢复。
// Only task context drains deferred writes, including reentry and host recovery.
void CheckDeferredTx(TxFullPolicy policy)
{
  SeggerRtt::Reset();
  ConfigureTestChannel();
  RttUart uart(0u, 0u, 16u, 8u, 2u, policy, RttUart::IsrTxPolicy::DEFER_TO_POLL);
  struct Context
  {
    RttUart& uart;
    unsigned calls = 0;
  } ctx{uart};
  auto callback = LibXR::Callback<ErrorCode>::Create(
      [](bool in_isr, Context* self, ErrorCode result)
      {
        TEST_ASSERT(result == ErrorCode::OK && !in_isr);
        ++self->calls;
        WriteOperation followup;
        TEST_ASSERT(self->uart.Write(ConstRawData{"C", 1u}, followup, in_isr) ==
                    ErrorCode::OK);
      },
      &ctx);
  WriteOperation cb(callback);
  std::atomic<PollingStatus> status{PollingStatus::READY};
  WriteOperation poll(status);
  WriteOperation none;
  char byte = 'A';
  TEST_ASSERT(uart.Write(ConstRawData{&byte, 1u}, cb, true) == ErrorCode::OK);
  byte = 'B';
  TEST_ASSERT(uart.Write(ConstRawData{&byte, 1u}, poll, true) == ErrorCode::OK);
  TEST_ASSERT(uart.Write(ConstRawData{"X", 1u}, none, true) == ErrorCode::FULL);
  std::atomic<PollingStatus> zero{PollingStatus::READY};
  WriteOperation empty(zero);
  TEST_ASSERT(uart.Write(ConstRawData{&byte, 0u}, empty, true) == ErrorCode::OK);
  TEST_ASSERT(zero == PollingStatus::DONE);
  TEST_ASSERT(MockProbe::InjectDownString(0u, "x") == 1u);
  uart.Poll(true);
  TEST_ASSERT(uart.read_port_->Size() == 1u);
  TEST_ASSERT(ctx.calls == 0 && status == PollingStatus::RUNNING);
  TEST_ASSERT(MockProbe::DrainUpString(0u).empty());
  RttUart::PollTask(&uart);
  TEST_ASSERT(ctx.calls == 1 && status == PollingStatus::DONE);
  TEST_ASSERT(MockProbe::DrainUpString(0u) == "ABC");

  TEST_ASSERT(uart.Write(ConstRawData{"D", 1u}, none, true) == ErrorCode::OK);
  TEST_ASSERT(uart.Write(ConstRawData{"E", 1u}, none) == ErrorCode::OK);
  TEST_ASSERT(MockProbe::DrainUpString(0u) == "DE");

  auto& up = _SEGGER_RTT.up[0];
  up.wr_off = up.size - 1u;
  up.rd_off = 0u;
  TEST_ASSERT(uart.Write(ConstRawData{"FG", 2u}, poll, true) == ErrorCode::OK);
  uart.Poll(true);
  TEST_ASSERT(status == PollingStatus::RUNNING && uart.GetTxDroppedBytes() == 0u);
  uart.Poll();
  const bool drop = policy == TxFullPolicy::DROP_ON_FULL;
  TEST_ASSERT(status == (drop ? PollingStatus::DONE : PollingStatus::RUNNING));
  TEST_ASSERT(uart.GetTxDroppedBytes() == (drop ? 2u : 0u));
  up.rd_off = up.wr_off;
  uart.Poll();
  TEST_ASSERT(MockProbe::DrainUpString(0u) == (drop ? "" : "FG"));
  TEST_ASSERT(ctx.calls == 1 && status == PollingStatus::DONE);
}

// d. Stream, STDIO::Printf/Print, and Terminal command execution over RttUart.
void CheckStreamStdioAndTerminal()
{
  SeggerRtt::Reset();
  ConfigureTestChannel();
  RttUart rtt(0u, 0u, 128u, 512u, 8u, TxFullPolicy::DROP_ON_FULL);

  // WritePort::Stream 分段拼接提交到 RTT 上行缓冲。
  // WritePort::Stream multi-chunk batching into RTT up-buffer.
  {
    std::atomic<PollingStatus> status{PollingStatus::READY};
    WriteOperation stream_op(status);
    WritePort::Stream ws(rtt.write_port_, stream_op);
    static constexpr char PART1[] = "stream:";
    static constexpr char PART2[] = "1234";
    ws << ConstRawData{PART1, std::strlen(PART1)};
    TEST_ASSERT(ws.Write(std::string_view{PART2}) == ErrorCode::OK);
    TEST_ASSERT(ws.Commit() == ErrorCode::OK);
    TEST_ASSERT(status.load(std::memory_order_acquire) == PollingStatus::DONE);
    TEST_ASSERT(MockProbe::DrainUpString(0u) == "stream:1234");
  }

  // STDIO::Printf 与 STDIO::Print 经 RTT 输出。
  // STDIO::Printf and STDIO::Print routed through RttUart.
  Mutex stdio_mutex;
  {
    StdioScope stdio_scope(rtt.read_port_, rtt.write_port_, &stdio_mutex);

    static constexpr char EXPECTED_PRINTF[] = "rtt=42 hex=0x2a ok\n";
    const int printf_len = STDIO::Printf<"rtt=%d hex=%#x %s\n">(42, 0x2Au, "ok");
    TEST_ASSERT(printf_len == static_cast<int>(sizeof(EXPECTED_PRINTF) - 1u));
    TEST_ASSERT(MockProbe::DrainUpString(0u) == EXPECTED_PRINTF);

    static constexpr char EXPECTED_PRINT[] = "fmt=rtt val=+007\n";
    const int print_len = STDIO::Print<"fmt={} val={:+04d}\n">("rtt", 7);
    TEST_ASSERT(print_len == static_cast<int>(sizeof(EXPECTED_PRINT) - 1u));
    TEST_ASSERT(MockProbe::DrainUpString(0u) == EXPECTED_PRINT);
  }

  // Terminal 在 RttUart 上解析并执行 RamFS 命令，输出经 Up-Buffer 回传给探针。
  // Terminal executes RamFS commands over RttUart, returning output via Up-Buffer.
  {
    StdioScope stdio_scope(rtt.read_port_, rtt.write_port_, &stdio_mutex);
    RamFS ramfs;
    int ping_calls = 0;
    auto ping_cmd = RamFS::CreateCommand<int*>(
        "ping",
        [](int* calls, int argc, char** argv)
        {
          TEST_ASSERT(argc == 2);
          TEST_ASSERT(std::strcmp(argv[0], "ping") == 0);
          TEST_ASSERT(std::strcmp(argv[1], "rtt") == 0);
          ++(*calls);
          (void)STDIO::Printf<"pong:%s\r\n">(argv[1]);
          return 0;
        },
        &ping_calls);
    ramfs.Add(ping_cmd);

    Terminal<> terminal(ramfs, nullptr, rtt.read_port_, rtt.write_port_);

    auto drive_terminal_input = [&](const char* line)
    {
      const size_t len = std::strlen(line);
      TEST_ASSERT(
          MockProbe::InjectDown(0u, reinterpret_cast<const uint8_t*>(line), len) == len);
      for (size_t step = 0u; step < 8u; ++step)
      {
        rtt.Poll(false);
        Terminal<>::TaskFun(&terminal);
        if (SeggerRtt::GetBytesInDownBuffer(0u) == 0u && rtt.read_port_->Size() == 0u &&
            terminal.read_status_ == PollingStatus::RUNNING)
        {
          return;
        }
      }
      TEST_ASSERT(false);
    };

    drive_terminal_input("ping rtt\n");
    TEST_ASSERT(ping_calls == 1);

    drive_terminal_input("ls\n");

    const std::string output = MockProbe::DrainUpString(0u);
    TEST_ASSERT(output.find("pong:rtt") != std::string::npos);
    TEST_ASSERT(output.find("ping") != std::string::npos);
    // Complete the outstanding read before the terminal leaves scope.
    TEST_ASSERT(MockProbe::InjectDownString(0u, " ") == 1u);
    rtt.Poll();
    TEST_ASSERT(terminal.read_status_ == PollingStatus::DONE);
  }
}

// A queued write may outlive its terminal. Complete it after destruction, then
// print through the same STDIO port without retaining a pointer to the old stream.
void CheckTerminalTeardownWithPendingTx()
{
  SeggerRtt::Reset();
  ConfigureTestChannel();
  std::array<char, 5> ring{};
  TEST_ASSERT(SeggerRtt::ConfigUpBuffer(0u, "Tiny", ring.data(), ring.size()) ==
              ErrorCode::OK);
  RttUart uart(0u, 0u, 16u, 16u, 2u, TxFullPolicy::BACKPRESSURE);
  Mutex mutex;
  StdioScope stdio(uart.read_port_, uart.write_port_, &mutex);
  RamFS ramfs;
  {
    Terminal<> terminal(ramfs);
    TEST_ASSERT(STDIO::write_stream_ == &terminal.write_stream_);
    TEST_ASSERT(STDIO::Print<"abcdef">() == 6);
    TEST_ASSERT(uart.write_port_->Size() == 2u);
  }
  TEST_ASSERT(STDIO::write_stream_ == nullptr);
  TEST_ASSERT(MockProbe::DrainUpString(0u) == "abcd");
  uart.Poll();
  TEST_ASSERT(uart.write_port_->Size() == 0u);
  TEST_ASSERT(STDIO::Print<"gh">() == 2);
  TEST_ASSERT(MockProbe::DrainUpString(0u) == "efgh");
  SeggerRtt::Reset();
}

// e. DROP_ON_FULL 无探针过载：永不阻塞/卡死、精确计丢弃、整包跳过无截断、探针消费后恢复。
// e. DROP_ON_FULL overload without probe: never stalls, accurate drop counters, clean
//    recovery once the probe drains.
void CheckDropOnFullOverloadAndRecovery()
{
  SeggerRtt::Reset();
  std::array<char, 32> up1_buf{};  // 有效容量 31 字节 / Effective capacity 31 bytes.
  std::array<char, 32> dn1_buf{};
  TEST_ASSERT(SeggerRtt::ConfigUpBuffer(CH, "DropUp", up1_buf.data(), 32u,
                                        SeggerRtt::Mode::NO_BLOCK_SKIP) == ErrorCode::OK);
  TEST_ASSERT(SeggerRtt::ConfigDownBuffer(CH, "DropDn", dn1_buf.data(), 32u) ==
              ErrorCode::OK);

  RttUart rtt(CH, CH, 64u, 128u, 8u, TxFullPolicy::DROP_ON_FULL);
  TEST_ASSERT(rtt.GetTxDroppedBytes() == 0u);
  TEST_ASSERT(rtt.GetTxDroppedRequests() == 0u);

  // 先写入两条 12 字节消息（共 24 字节，剩余 7 字节空闲）。
  // First two 12-byte messages fit (24 bytes stored, 7 bytes free).
  static constexpr char MSG1[12] = {'A', 'A', 'A', 'A', 'A', 'A',
                                    'A', 'A', 'A', 'A', 'A', '1'};
  static constexpr char MSG2[12] = {'B', 'B', 'B', 'B', 'B', 'B',
                                    'B', 'B', 'B', 'B', 'B', '2'};
  WriteOperation none_op;
  TEST_ASSERT(rtt.Write(ConstRawData{MSG1, sizeof(MSG1)}, none_op) == ErrorCode::OK);
  TEST_ASSERT(rtt.Write(ConstRawData{MSG2, sizeof(MSG2)}, none_op) == ErrorCode::OK);
  TEST_ASSERT(SeggerRtt::GetBytesInUpBuffer(CH) == 24u);
  TEST_ASSERT(rtt.GetTxDroppedBytes() == 0u);
  TEST_ASSERT(rtt.GetTxDroppedRequests() == 0u);

  // 第三条 12 字节消息超出现有 7 字节空闲：整包跳过，无半包污染，WritePort 立即结算。
  // Third 12-byte message exceeds 7 free bytes: whole-message skip, settles immediately.
  static constexpr char MSG3[12] = {'C', 'C', 'C', 'C', 'C', 'C',
                                    'C', 'C', 'C', 'C', 'C', '3'};
  std::atomic<PollingStatus> drop_poll{PollingStatus::READY};
  WriteOperation poll_op(drop_poll);
  TEST_ASSERT(rtt.Write(ConstRawData{MSG3, sizeof(MSG3)}, poll_op) == ErrorCode::OK);
  TEST_ASSERT(drop_poll.load(std::memory_order_acquire) == PollingStatus::DONE);
  TEST_ASSERT(rtt.write_port_->Size() == 0u);
  TEST_ASSERT(SeggerRtt::GetBytesInUpBuffer(CH) == 24u);
  TEST_ASSERT(rtt.GetTxDroppedBytes() == 12u);
  TEST_ASSERT(rtt.GetTxDroppedRequests() == 1u);

  // 连续高压发送 100 条 10 字节消息（含 BLOCK 与 CALLBACK），验证绝不阻塞或卡死。
  // Blast 100 10-byte messages without a probe (including BLOCK/CALLBACK): never stalls.
  unsigned cb_done = 0u;
  auto cb = LibXR::Callback<ErrorCode>::Create(
      [](bool, unsigned* count, ErrorCode ec)
      {
        TEST_ASSERT(ec == ErrorCode::OK);
        ++(*count);
      },
      &cb_done);
  WriteOperation cb_op(cb);
  Semaphore block_sem;
  WriteOperation block_op(block_sem, 100u);

  static constexpr char BURST[10] = {'X', 'X', 'X', 'X', 'X', 'X', 'X', 'X', 'X', 'X'};
  for (unsigned i = 0u; i < 100u; ++i)
  {
    if ((i % 3u) == 0u)
    {
      TEST_ASSERT(rtt.Write(ConstRawData{BURST, sizeof(BURST)}, block_op) ==
                  ErrorCode::OK);
      TEST_ASSERT(block_sem.Value() == 0u);
    }
    else if ((i % 3u) == 1u)
    {
      TEST_ASSERT(rtt.Write(ConstRawData{BURST, sizeof(BURST)}, cb_op) == ErrorCode::OK);
    }
    else
    {
      TEST_ASSERT(rtt.Write(ConstRawData{BURST, sizeof(BURST)}, none_op) ==
                  ErrorCode::OK);
    }
  }
  TEST_ASSERT(cb_done == 33u);
  TEST_ASSERT(rtt.write_port_->Size() == 0u);
  TEST_ASSERT(rtt.GetTxDroppedBytes() == 12u + 100u * 10u);
  TEST_ASSERT(rtt.GetTxDroppedRequests() == 1u + 100u);

  // 单条超长消息（40 字节 > 31 字节 RTT 上行容量，<= 128 字节 WritePort
  // 容量）立即丢弃结算。 Oversized message (40 B > 31 B RTT ring, <= 128 B WritePort)
  // settles cleanly.
  const auto oversized = MakePattern(40u, 0x90u);
  TEST_ASSERT(rtt.Write(ConstRawData{oversized.data(), oversized.size()}, none_op) ==
              ErrorCode::OK);
  TEST_ASSERT(rtt.write_port_->Size() == 0u);
  TEST_ASSERT(rtt.GetTxDroppedBytes() == 12u + 1000u + 40u);
  TEST_ASSERT(rtt.GetTxDroppedRequests() == 102u);

  // 多态一致性：超过 WritePort 容量（128 B）时，经 RttUart 与经 UART& 均返回 FULL。
  // Polymorphic consistency: requests exceeding WritePort capacity return FULL via both
  // RttUart and UART&.
  const auto too_large_for_port = MakePattern(140u, 0x77u);
  UART& as_uart = rtt;
  TEST_ASSERT(
      rtt.Write(ConstRawData{too_large_for_port.data(), too_large_for_port.size()},
                none_op) == ErrorCode::FULL);
  TEST_ASSERT(
      as_uart.Write(ConstRawData{too_large_for_port.data(), too_large_for_port.size()},
                    none_op) == ErrorCode::FULL);
  TEST_ASSERT(rtt.GetTxDroppedBytes() == 12u + 1000u + 40u);
  TEST_ASSERT(rtt.GetTxDroppedRequests() == 102u);

  // 探针消费原有 24 字节后内容完好无半截断；后续写入恢复正常且丢弃计数不变。
  // Probe drains the initial 24 bytes intact; subsequent writes succeed with no drops.
  const std::string initial = MockProbe::DrainUpString(CH);
  TEST_ASSERT(initial == std::string(MSG1, 12u) + std::string(MSG2, 12u));

  const size_t drops_bytes_before = rtt.GetTxDroppedBytes();
  const size_t drops_reqs_before = rtt.GetTxDroppedRequests();
  static constexpr char RECOVERED[] = "recovered-ok!";
  TEST_ASSERT(rtt.Write(ConstRawData{RECOVERED, std::strlen(RECOVERED)}, none_op) ==
              ErrorCode::OK);
  TEST_ASSERT(MockProbe::DrainUpString(CH) == "recovered-ok!");
  TEST_ASSERT(rtt.GetTxDroppedBytes() == drops_bytes_before);
  TEST_ASSERT(rtt.GetTxDroppedRequests() == drops_reqs_before);
}

// f. BACKPRESSURE 策略：Up-Buffer 满时停止推进、队列饱和触发 FULL/TIMEOUT、
//    探针推进 rd_off 后经 Poll() 无损续传。
// f. BACKPRESSURE policy: pauses when Up-Buffer is full, surfaces FULL/TIMEOUT on
//    saturation, and resumes losslessly once the probe advances rd_off + Poll().
void CheckBackpressurePolicy()
{
  SeggerRtt::Reset();
  std::array<char, 32> up1_buf{};  // 有效容量 31 字节 / Effective capacity 31 bytes.
  std::array<char, 32> dn1_buf{};
  TEST_ASSERT(SeggerRtt::ConfigUpBuffer(CH, "BpUp", up1_buf.data(), 32u,
                                        SeggerRtt::Mode::NO_BLOCK_TRIM) == ErrorCode::OK);
  TEST_ASSERT(SeggerRtt::ConfigDownBuffer(CH, "BpDn", dn1_buf.data(), 32u) ==
              ErrorCode::OK);

  RttUart rtt(CH, CH, 64u, 48u, 3u, TxFullPolicy::BACKPRESSURE);

  const auto msg1 = MakePattern(20u, 0x11u);
  const auto msg2 = MakePattern(20u, 0x22u);
  const auto msg3 = MakePattern(16u, 0x33u);
  const auto msg4 = MakePattern(16u, 0x44u);
  const auto msg_overflow = MakePattern(16u, 0x55u);

  std::atomic<PollingStatus> s1{PollingStatus::READY};
  std::atomic<PollingStatus> s2{PollingStatus::READY};
  std::atomic<PollingStatus> s3{PollingStatus::READY};
  std::atomic<PollingStatus> s4{PollingStatus::READY};
  WriteOperation op1(s1);
  WriteOperation op2(s2);
  WriteOperation op3(s3);
  WriteOperation op4(s4);

  // msg1 (20 B) 全部进入 Up-Buffer（剩 11 B），立即 DONE。
  // msg1 (20 B) fits completely in Up-Buffer (11 B left) and completes immediately.
  TEST_ASSERT(rtt.Write(ConstRawData{msg1.data(), msg1.size()}, op1) == ErrorCode::OK);
  TEST_ASSERT(s1.load(std::memory_order_acquire) == PollingStatus::DONE);
  TEST_ASSERT(SeggerRtt::GetBytesInUpBuffer(CH) == 20u);

  // msg2 (20 B) 写入前 11 B 填满 Up-Buffer，余 9 B 留在 WritePort 队头（RUNNING）。
  // msg2 (20 B) fills remaining 11 B of Up-Buffer; 9 B stay queued (status RUNNING).
  TEST_ASSERT(rtt.Write(ConstRawData{msg2.data(), msg2.size()}, op2) == ErrorCode::OK);
  TEST_ASSERT(s2.load(std::memory_order_acquire) == PollingStatus::RUNNING);
  TEST_ASSERT(SeggerRtt::GetBytesInUpBuffer(CH) == 31u);
  TEST_ASSERT(SeggerRtt::GetAvailWriteSpace(CH) == 0u);
  TEST_ASSERT(rtt.write_port_->Size() == 9u);

  // msg3 (16 B) 和 msg4 (16 B) 排队占用第 2、3 个请求槽（共 41 B，3/3 槽满）。
  // msg3 and msg4 occupy slots 2 and 3 (41 B queued, all 3 request slots full).
  TEST_ASSERT(rtt.Write(ConstRawData{msg3.data(), msg3.size()}, op3) == ErrorCode::OK);
  TEST_ASSERT(rtt.Write(ConstRawData{msg4.data(), msg4.size()}, op4) == ErrorCode::OK);
  TEST_ASSERT(s3.load(std::memory_order_acquire) == PollingStatus::RUNNING);
  TEST_ASSERT(s4.load(std::memory_order_acquire) == PollingStatus::RUNNING);

  // 队列已饱和：再次写入必须返回 ErrorCode::FULL，不破坏已有队列状态。
  // Queue saturated: another Write returns ErrorCode::FULL with zero side effects.
  std::atomic<PollingStatus> s_overflow{PollingStatus::READY};
  WriteOperation op_overflow(s_overflow);
  TEST_ASSERT(rtt.Write(ConstRawData{msg_overflow.data(), msg_overflow.size()},
                        op_overflow) == ErrorCode::FULL);
  TEST_ASSERT(s_overflow.load(std::memory_order_acquire) == PollingStatus::READY);

  // 未推进 rd_off 时调用 Poll() 不会丢弃或错位任何数据。
  // Calling Poll() while Up-Buffer is still full makes no bogus progress.
  rtt.Poll(false);
  RttUart::PollTask(&rtt);
  RttUart::PollTask(nullptr);
  TEST_ASSERT(s2.load(std::memory_order_acquire) == PollingStatus::RUNNING);
  TEST_ASSERT(rtt.write_port_->Size() == 41u);

  // 探针以奇数块（每次 7 字节）分步消费并配合 Poll() 续传，核对 72 字节零丢损。
  // Probe drains in odd 7-byte chunks paired with Poll(); verify all 72 bytes lossless.
  std::vector<uint8_t> received;
  for (unsigned round = 0u; round < 32u; ++round)
  {
    const auto chunk = MockProbe::DrainUp(CH, 7u);
    received.insert(received.end(), chunk.begin(), chunk.end());
    RttUart::PollTask(&rtt);
    if (rtt.write_port_->Size() == 0u && SeggerRtt::GetBytesInUpBuffer(CH) == 0u)
    {
      break;
    }
  }
  TEST_ASSERT(s2.load(std::memory_order_acquire) == PollingStatus::DONE);
  TEST_ASSERT(s3.load(std::memory_order_acquire) == PollingStatus::DONE);
  TEST_ASSERT(s4.load(std::memory_order_acquire) == PollingStatus::DONE);
  TEST_ASSERT(rtt.write_port_->Size() == 0u);
  TEST_ASSERT(rtt.GetTxDroppedBytes() == 0u);
  TEST_ASSERT(rtt.GetTxDroppedRequests() == 0u);

  std::vector<uint8_t> expected;
  expected.insert(expected.end(), msg1.begin(), msg1.end());
  expected.insert(expected.end(), msg2.begin(), msg2.end());
  expected.insert(expected.end(), msg3.begin(), msg3.end());
  expected.insert(expected.end(), msg4.begin(), msg4.end());
  TEST_ASSERT(received == expected);

  // BACKPRESSURE 下 BLOCK 写超时与后续探针消费后无损送达。
  // BACKPRESSURE BLOCK write timeout when Up-Buffer stays full, then lossless drain.
  const auto filler = MakePattern(31u, 0x60u);
  WriteOperation fill_op;
  TEST_ASSERT(rtt.Write(ConstRawData{filler.data(), filler.size()}, fill_op) ==
              ErrorCode::OK);
  TEST_ASSERT(SeggerRtt::GetAvailWriteSpace(CH) == 0u);

  const auto deferred = MakePattern(12u, 0x80u);
  Semaphore block_sem;
  WriteOperation block_op(block_sem, 15u);
  TEST_ASSERT(rtt.Write(ConstRawData{deferred.data(), deferred.size()}, block_op) ==
              ErrorCode::TIMEOUT);
  TEST_ASSERT(block_sem.Value() == 0u);

  // 超时仅解除调用方等待，已排队字节在探针消费 + Poll() 后完整送达且不触碰旧信号量。
  // Timeout detaches the caller; queued bytes still drain intact on probe + Poll().
  TEST_ASSERT(MockProbe::DrainUp(CH) == filler);
  rtt.Poll(false);
  TEST_ASSERT(MockProbe::DrainUp(CH) == deferred);
  TEST_ASSERT(rtt.write_port_->Size() == 0u);
  TEST_ASSERT(block_sem.Value() == 0u);

  // Pause the TX owner in the preceding request's completion. The two semaphore
  // handoffs order all descriptor accesses, including when Poll only posts an event.
  TEST_ASSERT(rtt.Write(ConstRawData{filler.data(), filler.size()}, fill_op) ==
              ErrorCode::OK);
  TEST_ASSERT(SeggerRtt::GetAvailWriteSpace(CH) == 0u);
  struct Handoff
  {
    Semaphore published;
    Semaphore drained;
  } handoff;
  auto marker_callback = LibXR::Callback<ErrorCode>::Create(
      [](bool in_isr, Handoff* sync, ErrorCode result)
      {
        TEST_ASSERT(!in_isr && result == ErrorCode::OK);
        sync->published.Post();
        TEST_ASSERT(sync->drained.Wait(1000u) == ErrorCode::OK);
      },
      &handoff);
  WriteOperation marker_op(marker_callback);
  const uint8_t marker = 0xAAu;
  TEST_ASSERT(rtt.Write(ConstRawData{&marker, 1u}, marker_op) == ErrorCode::OK);
  TEST_ASSERT(rtt.write_port_->Size() == 1u);
  TEST_ASSERT(MockProbe::DrainUp(CH, 1u) == std::vector<uint8_t>{filler.front()});

  struct BlockTxCtx
  {
    RttUart* rtt;
    Semaphore* done;
    const std::vector<uint8_t>* payload;
    ErrorCode result = ErrorCode::FAILED;
  };
  const auto wake_payload = MakePattern(14u, 0xA5u);
  Semaphore tx_done;
  BlockTxCtx tx_ctx{&rtt, &tx_done, &wake_payload};
  Thread writer;
  writer.Create<BlockTxCtx*>(
      &tx_ctx,
      [](BlockTxCtx* ctx)
      {
        Semaphore sem;
        WriteOperation op(sem, 1000u);
        ctx->result =
            ctx->rtt->Write(ConstRawData{ctx->payload->data(), ctx->payload->size()}, op);
        TEST_ASSERT(sem.Value() == 0u);
        ctx->done->Post();
      },
      "rtt_block_tx", 4096u, Thread::Priority::MEDIUM);

  TEST_ASSERT(handoff.published.Wait(1000u) == ErrorCode::OK);
  TEST_ASSERT(rtt.write_port_->Size() == wake_payload.size());
  auto remaining = std::vector<uint8_t>(filler.begin() + 1, filler.end());
  remaining.push_back(marker);
  TEST_ASSERT(MockProbe::DrainUp(CH) == remaining);
  rtt.Poll(false);
  TEST_ASSERT(rtt.write_port_->Size() == wake_payload.size());
  handoff.drained.Post();
  TEST_ASSERT(tx_done.Wait(1000u) == ErrorCode::OK);
  TEST_ASSERT(writer.Join() == ErrorCode::OK);
  TEST_ASSERT(tx_ctx.result == ErrorCode::OK);
  TEST_ASSERT(MockProbe::DrainUp(CH) == wake_payload);
  TEST_ASSERT(rtt.write_port_->Size() == 0u);
}

// Clearing a separate read port must not drain a disabled owner's down channel.
void CheckDisabledRxNotification()
{
  SeggerRtt::Reset();
  ConfigureTestChannel();
  RttUart disabled(0u, 0u, 0u, 0u, 0u);
  LibXR::Debug::RttReadPort port(2u, disabled);
  const uint8_t byte = 42u;
  TEST_ASSERT(MockProbe::InjectDown(0u, &byte, 1u) == 1u);
  disabled.Poll();
  TEST_ASSERT(port.ClearQueuedData() == ErrorCode::OK);
  TEST_ASSERT(SeggerRtt::GetBytesInDownBuffer(0u) == 1u);
  SeggerRtt::Reset();
}

void CheckDownChannelShortWrite()
{
  SeggerRtt::Reset();
  ConfigureTestChannel();
  RttUart rtt;
  constexpr char LINE[] = "read sensor 10000 10\r";
  std::array<char, sizeof(LINE) - 1u> received{};
  std::atomic<PollingStatus> status{PollingStatus::READY};
  ReadOperation op(status);
  TEST_ASSERT(rtt.Read(RawData{received.data(), received.size()}, op) == ErrorCode::OK);

  // 16 字节环保留一个空位，探针只重试未写入的后缀。
  // A 16-byte ring reserves one slot. Retry only the suffix across wraparound.
  const size_t accepted = MockProbe::InjectDownString(0u, LINE);
  TEST_ASSERT(accepted == 15u);
  TEST_ASSERT(MockProbe::InjectDownString(0u, LINE + accepted) == 0u);
  rtt.Poll();
  TEST_ASSERT(status.load() == PollingStatus::RUNNING);
  TEST_ASSERT(MockProbe::InjectDownString(0u, LINE + accepted) ==
              received.size() - accepted);
  rtt.Poll();
  TEST_ASSERT(status.load() == PollingStatus::DONE);
  TEST_ASSERT(std::memcmp(received.data(), LINE, received.size()) == 0);
  TEST_ASSERT(rtt.read_port_->Size() == 0u && !SeggerRtt::HasData(0u));
}

// Inject an ISR poll while a dequeue is refilling the RX queue. Descriptor cache
// callbacks must never overlap, even when a poll interrupts the current owner.
void CheckRxPollDuringRefill()
{
  SeggerRtt::Reset();
  ConfigureTestChannel();
  RttUart uart(0u, 0u, 2u, 0u, 0u);
  const uint8_t bytes[] = {1u, 2u, 3u, 4u};
  TEST_ASSERT(MockProbe::InjectDown(0u, bytes, sizeof(bytes)) == sizeof(bytes));
  uart.Poll();
  TEST_ASSERT(uart.read_port_->Size() == 2u);
#if LIBXR_RTT_ENABLE_CACHE_OPS
  static RttUart* target;
  static bool active;
  target = &uart;
  CacheOpsScope cache({nullptr, [](const void*, size_t)
                       {
                         TEST_ASSERT(!active);
                         if (target != nullptr)
                         {
                           active = true;
                           auto* interrupted = target;
                           target = nullptr;
                           interrupted->Poll(true);
                           active = false;
                         }
                       }});
#endif
  uint8_t received[4] = {};
  ReadOperation op;
  TEST_ASSERT(uart.Read({received, 2u}, op) == ErrorCode::OK);
#if LIBXR_RTT_ENABLE_CACHE_OPS
  TEST_ASSERT(target == nullptr);
#endif
  TEST_ASSERT(uart.Read({received + 2u, 2u}, op) == ErrorCode::OK);
  TEST_ASSERT(std::memcmp(received, bytes, sizeof(bytes)) == 0);
  TEST_ASSERT(!SeggerRtt::HasData(0u));
}

// g. RX 反压：大批量多段主机写入超过 rx_buffer_size，经 Poll() 与
//    OnReadQueueSpaceAvailable 分段拉取，零丢字节。
// g. RX backpressure: multi-chunk host writes exceeding rx_buffer_size drained via
//    Poll() and OnReadQueueSpaceAvailable with zero lost bytes.
void CheckRxBackpressureZeroLoss()
{
  constexpr uint32_t RX_CH = PAIRED_CHANNELS > 2u ? 2u : CH;
  SeggerRtt::Reset();
  std::array<char, 32> up2_buf{};
  std::array<char, 32> dn2_buf{};  // 有效容量 31 字节 / Effective capacity 31 bytes.
  TEST_ASSERT(SeggerRtt::ConfigUpBuffer(RX_CH, "RxUp", up2_buf.data(), 32u) ==
              ErrorCode::OK);
  TEST_ASSERT(SeggerRtt::ConfigDownBuffer(RX_CH, "RxDn", dn2_buf.data(), 32u) ==
              ErrorCode::OK);

  // ReadPort 容量仅 16 字节，小于 31 字节的 Down-Buffer 与 256 字节的总负载。
  // ReadPort holds only 16 bytes, smaller than the 31-byte Down-Buffer and 256-byte load.
  RttUart rtt(RX_CH, RX_CH, 16u, 64u, 4u, TxFullPolicy::DROP_ON_FULL);

  // 子场景 1：OnReadQueueSpaceAvailable 自动续搬（不调用第二次 Poll()）。
  // Subcase 1: OnReadQueueSpaceAvailable refills ReadPort without a second Poll().
  {
    const auto batch = MakePattern(31u, 0x05u);
    TEST_ASSERT(MockProbe::InjectDown(RX_CH, batch.data(), batch.size()) == 31u);
    rtt.Poll(false);
    TEST_ASSERT(rtt.read_port_->Size() == 16u);
    TEST_ASSERT(SeggerRtt::GetBytesInDownBuffer(RX_CH) == 15u);

    std::array<uint8_t, 16> first_half{};
    ReadOperation rop;
    TEST_ASSERT(rtt.Read(RawData{first_half.data(), 16u}, rop) == ErrorCode::OK);
    TEST_ASSERT(std::memcmp(first_half.data(), batch.data(), 16u) == 0);

    // 读走 16 字节后 OnReadQueueSpaceAvailable 应立即拉入剩余 15 字节。
    // Reading 16 bytes triggers OnReadQueueSpaceAvailable to pull the remaining 15 bytes.
    TEST_ASSERT(SeggerRtt::GetBytesInDownBuffer(RX_CH) == 0u);
    TEST_ASSERT(rtt.read_port_->Size() == 15u);

    std::array<uint8_t, 15> second_half{};
    TEST_ASSERT(rtt.Read(RawData{second_half.data(), 15u}, rop) == ErrorCode::OK);
    TEST_ASSERT(std::memcmp(second_half.data(), batch.data() + 16u, 15u) == 0);
    TEST_ASSERT(rtt.read_port_->Size() == 0u);
  }

  // 子场景 2：挂起读回调在 Poll() 内完成时，SerializedService 合并
  // OnReadQueueSpaceAvailable，立即续搬 Down-Buffer 剩余字节。
  // Subcase 2: Pending CALLBACK read completes in Poll(), coalescing refill in the same
  // SerializedService drain.
  {
    const auto batch = MakePattern(28u, 0x42u);
    std::array<uint8_t, 16> cb_buf{};
    unsigned cb_calls = 0u;
    auto cb = LibXR::Callback<ErrorCode>::Create(
        [](bool, unsigned* calls, ErrorCode ec)
        {
          TEST_ASSERT(ec == ErrorCode::OK);
          ++(*calls);
        },
        &cb_calls);
    ReadOperation rop(cb);
    TEST_ASSERT(rtt.Read(RawData{cb_buf.data(), 16u}, rop) == ErrorCode::OK);
    TEST_ASSERT(cb_calls == 0u);

    TEST_ASSERT(MockProbe::InjectDown(RX_CH, batch.data(), batch.size()) == 28u);
    rtt.Poll(false);
    TEST_ASSERT(cb_calls == 1u);
    TEST_ASSERT(std::memcmp(cb_buf.data(), batch.data(), 16u) == 0);
    TEST_ASSERT(SeggerRtt::GetBytesInDownBuffer(RX_CH) == 0u);
    TEST_ASSERT(rtt.read_port_->Size() == 12u);

    std::array<uint8_t, 12> tail{};
    ReadOperation none_op;
    TEST_ASSERT(rtt.Read(RawData{tail.data(), 12u}, none_op) == ErrorCode::OK);
    TEST_ASSERT(std::memcmp(tail.data(), batch.data() + 16u, 12u) == 0);
  }

  // 子场景 3：256 字节多段主机写入与交错读取（含奇偶块大小与回绕），零丢字节。
  // Subcase 3: 256-byte multi-chunk host transfer with interleaved reads, zero loss.
  {
    const auto payload = MakePattern(256u, 0x9Au);
    size_t sent = 0u;
    std::vector<uint8_t> received;
    received.reserve(payload.size());

    unsigned iter = 0u;
    while (received.size() < payload.size())
    {
      TEST_ASSERT(++iter < 512u);

      // 探针尽可能往 31 字节 Down-Buffer 写入下一段。
      // Probe pushes as much of the remaining payload as fits into the 31-byte ring.
      if (sent < payload.size())
      {
        const size_t chunk = std::min<size_t>(23u, payload.size() - sent);
        sent += MockProbe::InjectDown(RX_CH, payload.data() + sent, chunk);
      }

      rtt.Poll(false);

      // 按变化的块大小（5、11、16 字节）读出数据，同时触发 OnReadQueueSpaceAvailable。
      // Drain ReadPort in varying chunk sizes (5, 11, 16) triggering space-available.
      const size_t avail = rtt.read_port_->Size();
      if (avail > 0u)
      {
        static constexpr size_t READ_SIZES[3] = {5u, 11u, 16u};
        const size_t want = std::min(avail, READ_SIZES[iter % 3u]);
        std::array<uint8_t, 16> tmp{};
        ReadOperation rop;
        TEST_ASSERT(rtt.Read(RawData{tmp.data(), want}, rop) == ErrorCode::OK);
        received.insert(received.end(), tmp.data(), tmp.data() + want);
      }
    }

    TEST_ASSERT(sent == payload.size());
    TEST_ASSERT(received == payload);
    TEST_ASSERT(SeggerRtt::GetBytesInDownBuffer(RX_CH) == 0u);
    TEST_ASSERT(rtt.read_port_->Size() == 0u);
  }

  // 子场景 4：ClearQueuedData() 清理 ReadPort 队列后自动续搬 Down-Buffer 挂起字节。
  // Subcase 4: ClearQueuedData() triggers OnReadQueueSpaceAvailable for remaining bytes.
  {
    const auto batch = MakePattern(24u, 0xE0u);
    TEST_ASSERT(MockProbe::InjectDown(RX_CH, batch.data(), batch.size()) == 24u);
    rtt.Poll(false);
    TEST_ASSERT(rtt.read_port_->Size() == 16u);
    TEST_ASSERT(SeggerRtt::GetBytesInDownBuffer(RX_CH) == 8u);

    TEST_ASSERT(rtt.read_port_->ClearQueuedData(false) == ErrorCode::OK);
    TEST_ASSERT(SeggerRtt::GetBytesInDownBuffer(RX_CH) == 0u);
    TEST_ASSERT(rtt.read_port_->Size() == 8u);

    std::array<uint8_t, 8> rem{};
    ReadOperation rop;
    TEST_ASSERT(rtt.Read(RawData{rem.data(), rem.size()}, rop) == ErrorCode::OK);
    TEST_ASSERT(std::memcmp(rem.data(), batch.data() + 16u, 8u) == 0);
  }
}

// h. 纯无锁辅助接口、非对齐/回绕块拷贝、单向禁用端口与 RttUart 满缓冲回调重入。
// h. Lock-free helper APIs, misaligned/wrap copy sweeps, disabled RX/TX ports, and
//    RttUart full-drop callback reentrancy.
void CheckLockFreeHelpersAndEdgeCases()
{
  SeggerRtt::Reset();
  ConfigureTestChannel();

  // 1) WriteSkipNoLock / HasData / PutCharNoLock / WriteStringNoLock / GetKeyNoLock
  TEST_ASSERT(!SeggerRtt::HasData(0u));
  TEST_ASSERT(SeggerRtt::GetKeyNoLock(0u) == -1);
  TEST_ASSERT(SeggerRtt::WriteStringNoLock(0u, nullptr) == 0u);
  TEST_ASSERT(SeggerRtt::WriteStringNoLock(0u, "hello-spsc") == 10u);
  TEST_ASSERT(SeggerRtt::PutCharNoLock(0u, '!') == true);
  TEST_ASSERT(MockProbe::DrainUpString(0u) == "hello-spsc!");

  // WriteSkipNoLock enforces SKIP even on a TRIM-configured channel, and
  // WriteTrimNoLock enforces TRIM even on a SKIP-configured channel.
  {
    std::array<char, 8> skip_buf{};  // capacity 7
    TEST_ASSERT(SeggerRtt::ConfigUpBuffer(CH, "SkipTrim", skip_buf.data(), 8u,
                                          SeggerRtt::Mode::NO_BLOCK_TRIM) ==
                ErrorCode::OK);
    TEST_ASSERT(SeggerRtt::WriteSkipNoLock(CH, "12345678", 8u) == 0u);
    TEST_ASSERT(SeggerRtt::GetBytesInUpBuffer(CH) == 0u);
    TEST_ASSERT(SeggerRtt::WriteSkipNoLock(CH, "12345", 5u) == 5u);
    TEST_ASSERT(MockProbe::DrainUpString(CH) == "12345");

    TEST_ASSERT(SeggerRtt::ConfigUpBuffer(CH, "TrimSkip", skip_buf.data(), 8u,
                                          SeggerRtt::Mode::NO_BLOCK_SKIP) ==
                ErrorCode::OK);
    TEST_ASSERT(SeggerRtt::WriteTrimNoLock(CH, "ABCDEFGH", 8u) == 7u);
    TEST_ASSERT(SeggerRtt::WriteTrimNoLock(CH, "Z", 1u) == 0u);
    TEST_ASSERT(MockProbe::DrainUpString(CH) == "ABCDEFG");
  }

  TEST_ASSERT(MockProbe::InjectDownString(0u, "ABxyz") == 5u);
  TEST_ASSERT(SeggerRtt::HasData(0u));
  TEST_ASSERT(SeggerRtt::GetKeyNoLock(0u) == static_cast<int32_t>('A'));
  TEST_ASSERT(SeggerRtt::GetKeyNoLock(0u) == static_cast<int32_t>('B'));
  char rx_tail[4] = {};
  TEST_ASSERT(SeggerRtt::ReadNoLock(0u, rx_tail, sizeof(rx_tail)) == 3u);
  TEST_ASSERT(std::memcmp(rx_tail, "xyz", 3u) == 0);
  TEST_ASSERT(!SeggerRtt::HasData(0u));
  TEST_ASSERT(SeggerRtt::GetKeyNoLock(0u) == -1);

  // 2) Misaligned & wrap-around copy verification across small/medium/large sizes
  //    (sweeps <= 16 B inline fast-path, 16->17 B boundary, and > 16 B FastCopy path)
  std::array<char, 128> up_copy_buf{};
  std::array<char, 128> dn_copy_buf{};
  TEST_ASSERT(SeggerRtt::ConfigUpBuffer(CH, "CopyUp", up_copy_buf.data(), 128u,
                                        SeggerRtt::Mode::NO_BLOCK_SKIP) == ErrorCode::OK);
  TEST_ASSERT(SeggerRtt::ConfigDownBuffer(CH, "CopyDn", dn_copy_buf.data(), 128u) ==
              ErrorCode::OK);
  static constexpr size_t TEST_LENS[] = {1u,  2u,  3u,  4u,  5u,  6u,  7u,  8u,
                                         9u,  11u, 12u, 13u, 15u, 16u, 17u, 18u,
                                         20u, 31u, 32u, 33u, 41u, 64u, 82u, 99u};
  for (size_t idx = 0u; idx < sizeof(TEST_LENS) / sizeof(TEST_LENS[0]); ++idx)
  {
    const size_t len = TEST_LENS[idx];
    const auto pat = MakePattern(len + 3u, static_cast<uint8_t>(0x20u + idx));
    const size_t src_off = idx & 3u;
    TEST_ASSERT(SeggerRtt::WriteSkipNoLock(CH, pat.data() + src_off, len) == len);
    const auto got = MockProbe::DrainUp(CH);
    TEST_ASSERT(got.size() == len);
    TEST_ASSERT(std::memcmp(got.data(), pat.data() + src_off, len) == 0);

    TEST_ASSERT(MockProbe::InjectDown(CH, pat.data() + src_off, len) == len);
    std::vector<uint8_t> dst(len + 3u, 0u);
    const size_t dst_off = (idx + 1u) & 3u;
    TEST_ASSERT(SeggerRtt::ReadNoLock(CH, dst.data() + dst_off, len) == len);
    TEST_ASSERT(std::memcmp(dst.data() + dst_off, pat.data() + src_off, len) == 0);
  }

  // PutCharNoLock ring wrap-around and full-buffer check on small 4-byte ring.
  {
    std::array<char, 4> tiny_put{};
    TEST_ASSERT(SeggerRtt::ConfigUpBuffer(CH, "PutWrap", tiny_put.data(), 4u,
                                          SeggerRtt::Mode::NO_BLOCK_SKIP) ==
                ErrorCode::OK);
    TEST_ASSERT(SeggerRtt::PutCharNoLock(CH, 'a'));
    TEST_ASSERT(SeggerRtt::PutCharNoLock(CH, 'b'));
    TEST_ASSERT(SeggerRtt::PutCharNoLock(CH, 'c'));
    TEST_ASSERT(!SeggerRtt::PutCharNoLock(CH, 'd'));
    TEST_ASSERT(MockProbe::DrainUpString(CH, 2u) == "ab");
    TEST_ASSERT(SeggerRtt::PutCharNoLock(CH, 'd'));
    TEST_ASSERT(SeggerRtt::PutCharNoLock(CH, 'e'));
    TEST_ASSERT(!SeggerRtt::PutCharNoLock(CH, 'f'));
    TEST_ASSERT(MockProbe::DrainUpString(CH) == "cde");
  }

  ConfigureTestChannel();
  // 3) Disabled RX (rx_buffer_size == 0) and disabled TX (tx_buffer_size == 0) ports
  {
    RttUart tx_only(0u, 0u, 0u, 64u, 4u, TxFullPolicy::DROP_ON_FULL);
    std::array<uint8_t, 4> rx_buf{};
    ReadOperation rop;
    TEST_ASSERT(tx_only.Read(RawData{rx_buf.data(), rx_buf.size()}, rop) ==
                ErrorCode::NOT_SUPPORT);
    TEST_ASSERT(MockProbe::InjectDownString(0u, "keep") == 4u);
    tx_only.Poll(false);
    TEST_ASSERT(SeggerRtt::GetBytesInDownBuffer(0u) == 4u);
    char drain[4] = {};
    TEST_ASSERT(SeggerRtt::ReadNoLock(0u, drain, sizeof(drain)) == 4u);

    RttUart rx_only(0u, 0u, 32u, 0u, 0u, TxFullPolicy::DROP_ON_FULL);
    static constexpr char MSG[] = "no-tx";
    WriteOperation wop;
    TEST_ASSERT(rx_only.Write(ConstRawData{MSG, 5u}, wop) == ErrorCode::NOT_SUPPORT);
    rx_only.Poll(false);
  }

  // 4) RttUart callback reentrancy (normal + full-drop)
  std::array<char, 16> cb_up{};
  std::array<char, 16> cb_dn{};
  TEST_ASSERT(SeggerRtt::ConfigUpBuffer(CH, "CbUp", cb_up.data(), 16u,
                                        SeggerRtt::Mode::NO_BLOCK_SKIP) == ErrorCode::OK);
  TEST_ASSERT(SeggerRtt::ConfigDownBuffer(CH, "CbDn", cb_dn.data(), 16u) ==
              ErrorCode::OK);
  RttUart rtt(CH, CH, 32u, 64u, 4u, TxFullPolicy::DROP_ON_FULL);

  struct ReenterCtx
  {
    RttUart* rtt;
    unsigned calls = 0u;
  } reenter_ctx{&rtt};
  auto reenter_cb = LibXR::Callback<ErrorCode>::Create(
      [](bool in_isr, ReenterCtx* self, ErrorCode ec)
      {
        TEST_ASSERT(ec == ErrorCode::OK);
        if (++self->calls == 1u)
        {
          static constexpr char NESTED[] = "22";
          WriteOperation nested_op;
          TEST_ASSERT(self->rtt->Write(ConstRawData{NESTED, 2u}, nested_op, in_isr) ==
                      ErrorCode::OK);
        }
      },
      &reenter_ctx);
  WriteOperation cb_op(reenter_cb);
  static constexpr char FIRST_CHUNK[] = "11";
  TEST_ASSERT(rtt.Write(ConstRawData{FIRST_CHUNK, 2u}, cb_op, false) == ErrorCode::OK);
  TEST_ASSERT(reenter_ctx.calls == 1u);
  TEST_ASSERT(MockProbe::DrainUpString(CH) == "1122");

  // Full-drop callback reentrancy (20 B > 15 B RTT ring, <= 64 B WritePort)
  reenter_ctx.calls = 0u;
  static constexpr char TOO_BIG[20] = "0123456789012345678";
  TEST_ASSERT(rtt.Write(ConstRawData{TOO_BIG, sizeof(TOO_BIG)}, cb_op, true) ==
              ErrorCode::OK);
  TEST_ASSERT(reenter_ctx.calls == 1u);
  TEST_ASSERT(rtt.GetTxDroppedBytes() == sizeof(TOO_BIG));
  TEST_ASSERT(rtt.GetTxDroppedRequests() == 1u);
  TEST_ASSERT(MockProbe::DrainUpString(CH) == "22");
}

// Exact cache ranges and mid-publication snapshots.
struct P2CacheEvent
{
  bool clean;
  const void* addr;
  size_t size;
  uint32_t rd;
  uint32_t wr;
  std::array<char, 16> payload;
};

struct P2CacheTrace
{
  static inline std::vector<P2CacheEvent> events;
  static void Clean(const void* addr, size_t size)
  {
    events.push_back(
        {true, addr, size, _SEGGER_RTT.up[CH].rd_off, _SEGGER_RTT.up[CH].wr_off, {}});
    if (_SEGGER_RTT.up[CH].buffer != nullptr && _SEGGER_RTT.up[CH].size >= 16u)
    {
      std::memcpy(events.back().payload.data(), _SEGGER_RTT.up[CH].buffer, 16u);
    }
  }
  static void Invalidate(const void* addr, size_t size)
  {
    events.push_back(
        {false, addr, size, _SEGGER_RTT.up[CH].rd_off, _SEGGER_RTT.up[CH].wr_off, {}});
  }
  static size_t Count(bool clean, const void* addr, size_t size)
  {
    return static_cast<size_t>(std::count_if(
        events.begin(), events.end(), [=](const P2CacheEvent& event)
        { return event.clean == clean && event.addr == addr && event.size == size; }));
  }
};

constexpr size_t P2_CACHE_CALL = LIBXR_RTT_ENABLE_CACHE_OPS ? 1u : 0u;

// Reset leaves nonzero slots empty. Emulate an unconfigured channel 0 only
// when the fixture has no other common slot.
void PrepareUnconfiguredChannel()
{
  if constexpr (CH == 0u)
  {
    _SEGGER_RTT.up[0] = {};
    _SEGGER_RTT.down[0] = {};
  }
}

void CheckP2HasDataAndModes()
{
  SeggerRtt::Reset();
  CacheOpsScope cache({P2CacheTrace::Clean, P2CacheTrace::Invalidate});
  std::array<std::array<char, 16>, 3> up{};
  std::array<std::array<char, 16>, 3> down{};
  PrepareUnconfiguredChannel();
  TEST_ASSERT(!SeggerRtt::HasDataUp(CH));
  TEST_ASSERT(!SeggerRtt::HasDataUp(SeggerRtt::MAX_NUM_UP_BUFFERS));
  TEST_ASSERT(SeggerRtt::SetUpBufferMode(CH, SeggerRtt::Mode::NO_BLOCK_TRIM) ==
              ErrorCode::STATE_ERR);
  TEST_ASSERT(SeggerRtt::SetDownBufferMode(CH, SeggerRtt::Mode::NO_BLOCK_TRIM) ==
              ErrorCode::STATE_ERR);
  for (uint32_t index = 0u; index < std::min(3u, PAIRED_CHANNELS); ++index)
  {
    TEST_ASSERT(SeggerRtt::ConfigUpBuffer(index, "P2Up", up[index].data(), 16u) ==
                ErrorCode::OK);
    TEST_ASSERT(SeggerRtt::ConfigDownBuffer(index, "P2Down", down[index].data(), 16u) ==
                ErrorCode::OK);
    auto& u = _SEGGER_RTT.up[index];
    auto& d = _SEGGER_RTT.down[index];
    up[index].fill('u');
    down[index].fill('d');
    const auto up_before = up[index];
    const auto down_before = down[index];
    u.flags = d.flags = 0xA5C00000u;
    for (auto mode : {SeggerRtt::Mode::NO_BLOCK_TRIM, SeggerRtt::Mode::NO_BLOCK_SKIP})
    {
      u.wr_off = 12u;
      d.wr_off = 12u;
      u.rd_off = d.rd_off = 4u;
      const auto old_u = u;
      const auto old_d = d;
      P2CacheTrace::events.clear();
      TEST_ASSERT(SeggerRtt::SetUpBufferMode(index, mode) == ErrorCode::OK);
      TEST_ASSERT(SeggerRtt::SetDownBufferMode(index, mode) == ErrorCode::OK);
      TEST_ASSERT(u.flags == (0xA5C00000u | static_cast<uint32_t>(mode)));
      TEST_ASSERT(d.flags == u.flags);
      TEST_ASSERT(u.wr_off == old_u.wr_off && u.rd_off == old_u.rd_off &&
                  u.buffer == old_u.buffer && u.size == old_u.size &&
                  u.name == old_u.name);
      TEST_ASSERT(d.wr_off == old_d.wr_off && d.rd_off == old_d.rd_off &&
                  d.buffer == old_d.buffer && d.size == old_d.size &&
                  d.name == old_d.name);
      TEST_ASSERT(up[index] == up_before && down[index] == down_before);
      TEST_ASSERT(P2CacheTrace::Count(true, &u.flags, sizeof(u.flags)) == P2_CACHE_CALL);
      TEST_ASSERT(P2CacheTrace::Count(true, &d.flags, sizeof(d.flags)) == P2_CACHE_CALL);
      TEST_ASSERT(P2CacheTrace::events.size() == 2u * P2_CACHE_CALL);
      TEST_ASSERT(SeggerRtt::WriteNoLock(index, "12345678", 8u) ==
                  (mode == SeggerRtt::Mode::NO_BLOCK_TRIM ? 7u : 0u));
      up[index] = up_before;
    }
    const auto old_u = u;
    const auto old_d = d;
    for (uint32_t invalid : {2u, 3u, 4u, 0x100u, UINT32_MAX})
    {
      const auto mode = static_cast<SeggerRtt::Mode>(invalid);
      TEST_ASSERT(SeggerRtt::SetUpBufferMode(index, mode) == ErrorCode::ARG_ERR);
      TEST_ASSERT(SeggerRtt::SetDownBufferMode(index, mode) == ErrorCode::ARG_ERR);
      TEST_ASSERT(u.flags == old_u.flags && d.flags == old_d.flags);
    }
  }

  auto& u = _SEGGER_RTT.up[CH];
  for (uint32_t rd = 0u; rd <= 16u; ++rd)
  {
    for (uint32_t wr = 0u; wr <= 16u; ++wr)
    {
      u.rd_off = rd;
      u.wr_off = wr;
      P2CacheTrace::events.clear();
      TEST_ASSERT(SeggerRtt::HasDataUp(CH) == (rd < 16u && wr < 16u && rd != wr));
      TEST_ASSERT(P2CacheTrace::Count(false, const_cast<const uint32_t*>(&u.rd_off),
                                      sizeof(u.rd_off)) == P2_CACHE_CALL);
      TEST_ASSERT(P2CacheTrace::events.size() == P2_CACHE_CALL);
    }
  }
  u.buffer = nullptr;
  TEST_ASSERT(!SeggerRtt::HasDataUp(CH));
  u.buffer = up[CH].data();
  u.size = 1u;
  TEST_ASSERT(!SeggerRtt::HasDataUp(CH));
  TEST_ASSERT(SeggerRtt::SetUpBufferMode(CH, SeggerRtt::Mode::NO_BLOCK_SKIP) ==
              ErrorCode::STATE_ERR);
  _SEGGER_RTT.down[CH].size = 1u;
  TEST_ASSERT(SeggerRtt::SetDownBufferMode(CH, SeggerRtt::Mode::NO_BLOCK_SKIP) ==
              ErrorCode::STATE_ERR);
  TEST_ASSERT(SeggerRtt::SetUpBufferMode(SeggerRtt::MAX_NUM_UP_BUFFERS,
                                         static_cast<SeggerRtt::Mode>(2u)) ==
              ErrorCode::OUT_OF_RANGE);
  TEST_ASSERT(SeggerRtt::SetDownBufferMode(SeggerRtt::MAX_NUM_DOWN_BUFFERS,
                                           static_cast<SeggerRtt::Mode>(2u)) ==
              ErrorCode::OUT_OF_RANGE);
  SeggerRtt::Reset();
}

// Negative control: untrimmed append.
void CheckP2OverwriteExhaustive()
{
  SeggerRtt::Reset();
  const auto source = MakePattern(40u, 0x51u);
  std::array<char, 18> ring{};
  std::array<uint8_t, 64> out{};
  size_t negative_controls = 0u;
  for (uint32_t n = 2u; n <= 18u; ++n)
  {
    TEST_ASSERT(SeggerRtt::ConfigUpBuffer(CH, "Exhaustive", ring.data(), n) ==
                ErrorCode::OK);
    auto& u = _SEGGER_RTT.up[CH];
    for (uint32_t rd = 0u; rd < n; ++rd)
    {
      for (uint32_t wr = 0u; wr < n; ++wr)
      {
        for (size_t len = 0u; len <= 2u * n; ++len)
        {
          for (uint32_t i = 0u; i < n; ++i)
          {
            ring[i] = static_cast<char>(i + 1u);
          }
          u.rd_off = rd;
          u.wr_off = wr;
          std::vector<uint8_t> expected;
          for (uint32_t i = rd; i != wr; i = (i + 1u) % n)
          {
            expected.push_back(static_cast<uint8_t>(ring[i]));
          }
          expected.insert(expected.end(), source.begin(), source.begin() + len);
          if (expected.size() > n - 1u)
          {
            ++negative_controls;
            expected.erase(expected.begin(), expected.end() - (n - 1u));
          }
          TEST_ASSERT(SeggerRtt::WriteWithOverwriteNoLock(CH, source.data(), len) ==
                      std::min<size_t>(len, n - 1u));
          const uint32_t expected_wr =
              (wr + static_cast<uint32_t>(std::min<size_t>(len, n - 1u))) % n;
          TEST_ASSERT(u.wr_off == expected_wr);
          TEST_ASSERT(u.rd_off ==
                      (expected_wr + n - static_cast<uint32_t>(expected.size())) % n);
          TEST_ASSERT(SeggerRtt::GetBytesInUpBuffer(CH) == expected.size());
          TEST_ASSERT(SeggerRtt::ReadUpBufferNoLock(CH, out.data(), out.size()) ==
                      expected.size());
          TEST_ASSERT(std::equal(expected.begin(), expected.end(), out.begin()));
        }
      }
    }
  }
  TEST_ASSERT(negative_controls > 0u);

  TEST_ASSERT(SeggerRtt::ConfigUpBuffer(CH, "Sliding", ring.data(), 16u) ==
              ErrorCode::OK);
  std::vector<uint8_t> expected;
  for (size_t turn = 0u; turn < 300u; ++turn)
  {
    const size_t len = (turn * 13u) % source.size() + 1u;
    TEST_ASSERT(SeggerRtt::WriteWithOverwriteNoLock(CH, source.data(), len) ==
                std::min<size_t>(len, 15u));
    expected.insert(expected.end(), source.begin(), source.begin() + len);
    if (expected.size() > 15u)
    {
      expected.erase(expected.begin(), expected.end() - 15u);
    }
    const size_t take = std::min(expected.size(), turn % 6u);
    TEST_ASSERT(SeggerRtt::ReadUpBufferNoLock(CH, out.data(), take) == take);
    TEST_ASSERT(std::equal(expected.begin(), expected.begin() + take, out.begin()));
    expected.erase(expected.begin(), expected.begin() + take);
  }
  TEST_ASSERT(SeggerRtt::ReadUpBufferNoLock(CH, out.data(), out.size()) ==
              expected.size());
  TEST_ASSERT(std::equal(expected.begin(), expected.end(), out.begin()));
  SeggerRtt::Reset();
}

void CheckP2OverwritePublication()
{
  SeggerRtt::Reset();
  CacheOpsScope cache({P2CacheTrace::Clean, P2CacheTrace::Invalidate});
  std::array<char, 16> ring{};
  TEST_ASSERT(SeggerRtt::ConfigUpBuffer(CH, "Publication", ring.data(), 16u) ==
              ErrorCode::OK);
  const auto source = MakePattern(20u);
  auto& u = _SEGGER_RTT.up[CH];
  // A, B with wrapped drop/copy, C equal capacity, C beyond capacity.
  for (size_t len : {2u, 3u, 4u, 8u, 15u, 20u})
  {
    ring.fill('z');
    u.rd_off = 12u;
    u.wr_off = 8u;  // 12 old bytes, 3 free bytes.
    P2CacheTrace::events.clear();
    const size_t retained = std::min<size_t>(len, 15u);
    TEST_ASSERT(SeggerRtt::WriteWithOverwriteNoLock(CH, source.data(), len) == retained);
    const uint32_t new_rd = len <= 3u ? 12u : len < 15u ? (9u + len) % 16u : 8u;
    TEST_ASSERT(u.rd_off == new_rd);
    TEST_ASSERT(P2CacheTrace::Count(false, const_cast<const uint32_t*>(&u.rd_off), 4u) ==
                P2_CACHE_CALL);
    TEST_ASSERT(P2CacheTrace::Count(true, const_cast<const uint32_t*>(&u.rd_off), 4u) ==
                (len <= 3u ? 0u : P2_CACHE_CALL));
    TEST_ASSERT(P2CacheTrace::Count(true, &u.wr_off, 4u) == P2_CACHE_CALL);
#if LIBXR_RTT_ENABLE_CACHE_OPS
    const auto& events = P2CacheTrace::events;
    TEST_ASSERT(!events.front().clean);
    size_t first_payload = 1u;
    if (len > 3u)
    {
      // Mid-copy halt injection point: only an intact old suffix (B) or an empty
      // ring (C) is visible before any new payload is published.
      TEST_ASSERT(events[1].addr == const_cast<const uint32_t*>(&u.rd_off));
      TEST_ASSERT(events[1].rd == new_rd && events[1].wr == 8u);
      TEST_ASSERT(std::all_of(events[1].payload.begin(), events[1].payload.end(),
                              [](char ch) { return ch == 'z'; }));
      first_payload = 2u;
    }
    TEST_ASSERT(events[first_payload].clean &&
                events[first_payload].addr == ring.data() + 8u);
    TEST_ASSERT(events[first_payload].size == std::min<size_t>(retained, 8u));
    TEST_ASSERT(events[first_payload].wr == 8u);
    // At a payload-clean event (mid-copy halt), the old readable suffix must still
    // be intact. The unpublished new payload cannot become visible through wr_off.
    if (len > 3u)
    {
      for (uint32_t at = new_rd; at != 8u; at = (at + 1u) % 16u)
      {
        TEST_ASSERT(events[first_payload].payload[at] == 'z');
      }
    }
    TEST_ASSERT(events.back().addr == &u.wr_off);
    TEST_ASSERT(events.back().wr == (8u + retained) % 16u);
#endif
  }
  SeggerRtt::Reset();
}

void CheckP2HostRoleAndInvalidInputs()
{
  SeggerRtt::Reset();
  CacheOpsScope cache({P2CacheTrace::Clean, P2CacheTrace::Invalidate});
  std::array<char, 16> up{};
  std::array<char, 16> down{};
  std::array<char, 32> out{};
  TEST_ASSERT(SeggerRtt::ConfigUpBuffer(CH, "HostUp", up.data(), 16u) == ErrorCode::OK);
  TEST_ASSERT(SeggerRtt::ConfigDownBuffer(CH, "HostDown", down.data(), 16u) ==
              ErrorCode::OK);
  auto& u = _SEGGER_RTT.up[CH];
  auto& d = _SEGGER_RTT.down[CH];
  for (uint32_t offset : {0u, 13u})
  {
    u.wr_off = offset;
    u.rd_off = offset;
    d.wr_off = d.rd_off = offset;
    TEST_ASSERT(SeggerRtt::ReadUpBufferNoLock(CH, out.data(), out.size()) == 0u);
    for (auto mode : {SeggerRtt::Mode::NO_BLOCK_SKIP, SeggerRtt::Mode::NO_BLOCK_TRIM})
    {
      P2CacheTrace::events.clear();
      TEST_ASSERT(SeggerRtt::WriteDownBufferNoLock(CH, "abcdefghij", 10u, mode) == 10u);
      TEST_ASSERT(P2CacheTrace::Count(false, &d.rd_off, 4u) == P2_CACHE_CALL);
      TEST_ASSERT(P2CacheTrace::Count(true, const_cast<const uint32_t*>(&d.wr_off), 4u) ==
                  P2_CACHE_CALL);
      TEST_ASSERT(P2CacheTrace::Count(true, down.data() + offset,
                                      std::min<size_t>(10u, 16u - offset)) ==
                  P2_CACHE_CALL);
      TEST_ASSERT(SeggerRtt::WriteDownBufferNoLock(CH, "12345678", 8u,
                                                   SeggerRtt::Mode::NO_BLOCK_SKIP) == 0u);
      TEST_ASSERT(SeggerRtt::WriteDownBufferNoLock(CH, "12345678", 8u) == 5u);
      TEST_ASSERT(SeggerRtt::WriteDownBufferNoLock(CH, "x", 1u) == 0u);
      TEST_ASSERT(SeggerRtt::ReadNoLock(CH, out.data(), out.size()) == 15u);
      TEST_ASSERT(std::string_view(out.data(), 15u) == "abcdefghij12345");
      d.wr_off = d.rd_off = offset;
    }

    TEST_ASSERT(SeggerRtt::WriteNoLock(CH, "abcdefghij", 10u) == 10u);
    P2CacheTrace::events.clear();
    TEST_ASSERT(SeggerRtt::ReadUpBufferNoLock(CH, out.data(), 4u) == 4u);
    TEST_ASSERT(std::string_view(out.data(), 4u) == "abcd");
    TEST_ASSERT(P2CacheTrace::Count(false, &u.wr_off, 4u) == P2_CACHE_CALL);
    TEST_ASSERT(P2CacheTrace::Count(true, const_cast<const uint32_t*>(&u.rd_off), 4u) ==
                P2_CACHE_CALL);
    TEST_ASSERT(P2CacheTrace::Count(false, up.data() + offset,
                                    std::min<size_t>(4u, 16u - offset)) == P2_CACHE_CALL);
    TEST_ASSERT(SeggerRtt::ReadUpBufferNoLock(CH, out.data(), out.size()) == 6u);
    TEST_ASSERT(std::string_view(out.data(), 6u) == "efghij");
  }

  for (uint32_t bad : {SeggerRtt::MAX_NUM_UP_BUFFERS, UINT32_MAX})
  {
    TEST_ASSERT(SeggerRtt::WriteWithOverwriteNoLock(bad, "x", 1u) == 0u);
    TEST_ASSERT(SeggerRtt::ReadUpBufferNoLock(bad, out.data(), 1u) == 0u);
  }
  TEST_ASSERT(
      SeggerRtt::WriteDownBufferNoLock(SeggerRtt::MAX_NUM_DOWN_BUFFERS, "x", 1u) == 0u);
  for (uint32_t index : {CH, 2u})
  {
    TEST_ASSERT(SeggerRtt::WriteWithOverwriteNoLock(index, nullptr, 1u) == 0u);
    TEST_ASSERT(SeggerRtt::WriteWithOverwriteNoLock(index, "x", 0u) == 0u);
    TEST_ASSERT(SeggerRtt::ReadUpBufferNoLock(index, nullptr, 1u) == 0u);
    TEST_ASSERT(SeggerRtt::ReadUpBufferNoLock(index, out.data(), 0u) == 0u);
    TEST_ASSERT(SeggerRtt::WriteDownBufferNoLock(index, nullptr, 1u) == 0u);
    TEST_ASSERT(SeggerRtt::WriteDownBufferNoLock(index, "x", 0u) == 0u);
  }
  TEST_ASSERT(SeggerRtt::WriteWithOverwriteNoLock(2u, "x", 1u) == 0u);
  TEST_ASSERT(SeggerRtt::ReadUpBufferNoLock(2u, out.data(), 1u) == 0u);
  TEST_ASSERT(SeggerRtt::WriteDownBufferNoLock(2u, "x", 1u) == 0u);
  for (bool bad_read : {false, true})
  {
    u.rd_off = d.rd_off = bad_read ? 16u : 0u;
    u.wr_off = bad_read ? 0u : 16u;
    d.wr_off = bad_read ? 0u : 16u;
    TEST_ASSERT(SeggerRtt::WriteWithOverwriteNoLock(CH, "x", 1u) == 0u);
    TEST_ASSERT(SeggerRtt::ReadUpBufferNoLock(CH, out.data(), 1u) == 0u);
    TEST_ASSERT(SeggerRtt::WriteDownBufferNoLock(CH, "x", 1u) == 0u);
  }
  u.rd_off = 0u;
  u.wr_off = 0u;
  d.rd_off = 0u;
  d.wr_off = 0u;
  TEST_ASSERT(SeggerRtt::WriteDownBufferNoLock(CH, "x", 1u,
                                               static_cast<SeggerRtt::Mode>(4u)) == 0u);
  u.size = d.size = 1u;
  TEST_ASSERT(SeggerRtt::WriteWithOverwriteNoLock(CH, "x", 1u) == 0u);
  TEST_ASSERT(SeggerRtt::ReadUpBufferNoLock(CH, out.data(), 1u) == 0u);
  TEST_ASSERT(SeggerRtt::WriteDownBufferNoLock(CH, "x", 1u) == 0u);
  SeggerRtt::Reset();
}

void CheckP2Formatting()
{
  using namespace LibXR::Debug;
  static_assert(LibXR::Print::OutputSink<SeggerRttSink<>>);
  SeggerRtt::Reset();
  CacheOpsScope cache({P2CacheTrace::Clean, P2CacheTrace::Invalidate});
  std::array<char, 256> ring{};
  std::array<char, 256> out{};
  TEST_ASSERT(SeggerRtt::ConfigUpBuffer(CH, "Print", ring.data(), ring.size()) ==
              ErrorCode::OK);
  auto& u = _SEGGER_RTT.up[CH];
  for (size_t length : {0u, 1u, 63u, 64u})
  {
    SeggerRttSink sink(CH);
    const std::string text(length, 'x');
    const uint32_t wr_before = u.wr_off;
    P2CacheTrace::events.clear();
    for (char ch : text)
    {
      TEST_ASSERT(sink.Write(std::string_view(&ch, 1u)) == ErrorCode::OK);
      TEST_ASSERT(u.wr_off == wr_before);
    }
    TEST_ASSERT(sink.WrittenBytes() == 0u);
    TEST_ASSERT(sink.Flush() == ErrorCode::OK);
    TEST_ASSERT(sink.Flush() == ErrorCode::OK);
    TEST_ASSERT(sink.WrittenBytes() == length && !sink.Overflowed());
    TEST_ASSERT(P2CacheTrace::Count(true, &u.wr_off, 4u) ==
                (length == 0u ? 0u : P2_CACHE_CALL));
    TEST_ASSERT(SeggerRtt::ReadUpBufferNoLock(CH, out.data(), out.size()) == length);
    TEST_ASSERT(std::string_view(out.data(), length) == text);
  }
  char expected[64]{};
  const int n = LibXR::Print::SNPrintf<"tick=%u hex=%04x text=%s">(
      expected, sizeof(expected), 42u, 0xABu, "ok");
  TEST_ASSERT(n > 0);
  P2CacheTrace::events.clear();
  TEST_ASSERT(PrintfNoLock<"tick=%u hex=%04x text=%s">(CH, 42u, 0xABu, "ok") ==
              static_cast<size_t>(n));
  TEST_ASSERT(P2CacheTrace::Count(true, &u.wr_off, 4u) == P2_CACHE_CALL);
  TEST_ASSERT(SeggerRtt::ReadUpBufferNoLock(CH, out.data(), out.size()) ==
              static_cast<size_t>(n));
  TEST_ASSERT(std::string_view(out.data(), n) == expected);
  constexpr LibXR::Format<"tick={} text={}"> format{};
  const int brace_n =
      LibXR::Print::SNPrintf(expected, sizeof(expected), format, 42u, "ok");
  TEST_ASSERT(WriteFormattedNoLock(CH, format, 42u, "ok") ==
              static_cast<size_t>(brace_n));
  TEST_ASSERT(SeggerRtt::ReadUpBufferNoLock(CH, out.data(), out.size()) ==
              static_cast<size_t>(brace_n));
  TEST_ASSERT(std::string_view(out.data(), brace_n) == expected);
  TEST_ASSERT(PrintNoLock<"tick={} text={}">(CH, 42u, "ok") ==
              static_cast<size_t>(brace_n));
  TEST_ASSERT(SeggerRtt::ReadUpBufferNoLock(CH, out.data(), out.size()) ==
              static_cast<size_t>(brace_n));
  TEST_ASSERT(std::string_view(out.data(), brace_n) == expected);

  const std::string large(150u, 'L');
  P2CacheTrace::events.clear();
  TEST_ASSERT(PrintfNoLock<"%s">(CH, large.c_str()) == large.size());
  TEST_ASSERT(P2CacheTrace::Count(true, &u.wr_off, 4u) == 3u * P2_CACHE_CALL);
  TEST_ASSERT(SeggerRtt::ReadUpBufferNoLock(CH, out.data(), out.size()) == large.size());
  TEST_ASSERT(std::string_view(out.data(), large.size()) == large);

  std::array<char, 32> small{};
  TEST_ASSERT(SeggerRtt::ConfigUpBuffer(CH, "Small", small.data(), small.size()) ==
              ErrorCode::OK);
  SeggerRttSink skip(CH);
  TEST_ASSERT(skip.Write(large) == ErrorCode::FULL);
  TEST_ASSERT(skip.Overflowed() && skip.WrittenBytes() == 0u);
  TEST_ASSERT(skip.Flush() == ErrorCode::FULL && skip.Write("x") == ErrorCode::FULL);
  TEST_ASSERT(!SeggerRtt::HasDataUp(CH));
  SeggerRttSink trim(CH, SeggerRtt::Mode::NO_BLOCK_TRIM);
  TEST_ASSERT(trim.Write(large) == ErrorCode::FULL);
  TEST_ASSERT(trim.Overflowed() && trim.WrittenBytes() == 31u);
  TEST_ASSERT(trim.Flush() == ErrorCode::FULL && trim.Write("x") == ErrorCode::FULL);
  TEST_ASSERT(SeggerRtt::ReadUpBufferNoLock(CH, out.data(), out.size()) == 31u);
  TEST_ASSERT((
      PrintfNoLock<"%s", 64u, SeggerRtt::Mode::NO_BLOCK_TRIM>(CH, large.c_str()) == 31u));
  TEST_ASSERT(SeggerRtt::ReadUpBufferNoLock(CH, out.data(), out.size()) == 31u);
  TEST_ASSERT(
      (PrintNoLock<"{}", 64u, SeggerRtt::Mode::NO_BLOCK_TRIM>(CH, large.c_str()) == 31u));
  TEST_ASSERT(SeggerRtt::ReadUpBufferNoLock(CH, out.data(), out.size()) == 31u);

  SeggerRttSink<16u> fragments(CH);
  TEST_ASSERT(fragments.Write("0123456789") == ErrorCode::OK);
  TEST_ASSERT(fragments.Write("abcdefghijklmnopqrst") == ErrorCode::OK);
  TEST_ASSERT(fragments.WrittenBytes() == 16u);
  TEST_ASSERT(fragments.Flush() == ErrorCode::OK && fragments.WrittenBytes() == 30u);
  TEST_ASSERT(SeggerRtt::ReadUpBufferNoLock(CH, out.data(), out.size()) == 30u);
  TEST_ASSERT(std::string_view(out.data(), 30u) == "0123456789abcdefghijklmnopqrst");
  SeggerRttSink final_skip(CH);
  TEST_ASSERT(final_skip.Write(std::string(32u, 's')) == ErrorCode::OK);
  TEST_ASSERT(final_skip.Flush() == ErrorCode::FULL && final_skip.WrittenBytes() == 0u);
  SeggerRttSink final_trim(CH, RttPrintWritePolicy::TRIM);
  TEST_ASSERT(final_trim.Write(std::string(32u, 't')) == ErrorCode::OK);
  TEST_ASSERT(final_trim.Flush() == ErrorCode::FULL && final_trim.WrittenBytes() == 31u);
  TEST_ASSERT(SeggerRtt::ReadUpBufferNoLock(CH, out.data(), out.size()) == 31u);
  SeggerRttSink overwrite(CH, RttPrintWritePolicy::OVERWRITE);
  const std::string newest = std::string(64u, 'a') + std::string(64u, 'b') + "newest";
  TEST_ASSERT(overwrite.Write(newest) == ErrorCode::OK);
  TEST_ASSERT(overwrite.Flush() == ErrorCode::OK && !overwrite.Overflowed());
  TEST_ASSERT(overwrite.WrittenBytes() == 31u + 31u + 6u);
  TEST_ASSERT(SeggerRtt::ReadUpBufferNoLock(CH, out.data(), out.size()) == 31u);
  TEST_ASSERT(std::string_view(out.data(), 31u) == newest.substr(newest.size() - 31u));
  TEST_ASSERT(WriteFormattedNoLock(CH, RttPrintWritePolicy::OVERWRITE, format, 42u,
                                   "ok") == static_cast<size_t>(brace_n));
  TEST_ASSERT(SeggerRtt::ReadUpBufferNoLock(CH, out.data(), out.size()) ==
              static_cast<size_t>(brace_n));
  SeggerRttSink invalid(SeggerRtt::MAX_NUM_UP_BUFFERS, RttPrintWritePolicy::OVERWRITE);
  TEST_ASSERT(invalid.Write("x") == ErrorCode::OK);
  TEST_ASSERT(invalid.Flush() == ErrorCode::FAILED && invalid.Overflowed());
  TEST_ASSERT(invalid.Flush() == ErrorCode::FULL);
  SeggerRtt::Reset();
}

struct P2ErrorLock
{
  ErrorCode result = ErrorCode::BUSY;
  unsigned locks = 0u;
  unsigned unlocks = 0u;
  ErrorCode Lock() noexcept
  {
    ++locks;
    return result;
  }
  void Unlock() noexcept { ++unlocks; }
};

struct P2BoolLock
{
  bool result = false;
  unsigned locks = 0u;
  unsigned unlocks = 0u;
  bool Lock() noexcept
  {
    ++locks;
    return result;
  }
  void Unlock() noexcept { ++unlocks; }
};

struct P2StateLock
{
  struct State
  {
    uint32_t token;
  };
  unsigned locks = 0u;
  unsigned unlocks = 0u;
  unsigned depth = 0u;
  State Lock() noexcept
  {
    ++locks;
    return {0xA55A1234u + ++depth};
  }
  void Unlock(State state) noexcept
  {
    TEST_ASSERT(state.token == 0xA55A1234u + depth);
    --depth;
    ++unlocks;
  }
};

struct P2VoidLock
{
  unsigned locks = 0u;
  unsigned unlocks = 0u;
  void Lock() noexcept { ++locks; }
  void Unlock() noexcept { ++unlocks; }
};

// A both-shaped policy selects only the basic interface.
struct P2BothLock : P2VoidLock
{
  void Unlock() noexcept { P2VoidLock::Unlock(); }
  void Unlock(int) noexcept { TEST_ASSERT(false); }
};

void CheckP2LockPolicies()
{
  using namespace LibXR::Debug;
  struct IntStatusLock
  {
    int Lock() { return -1; }
    void Unlock() {}
  };
  static_assert(!RttBasicLock<IntStatusLock> && !RttScopedStateLock<IntStatusLock>);
  static_assert(RttBasicLock<Mutex> && !RttScopedStateLock<Mutex>);
  static_assert(RttBasicLock<P2BothLock> && !RttScopedStateLock<P2BothLock>);
  static_assert(RttScopedStateLock<P2StateLock> && !RttBasicLock<P2StateLock>);
  static_assert(!std::is_copy_constructible_v<SeggerRttLockedGuard<P2ErrorLock>>);
  static_assert(!std::is_move_constructible_v<SeggerRttLockedGuard<P2StateLock>>);
  static_assert(
      std::is_nothrow_constructible_v<SeggerRttLockedGuard<P2VoidLock>, P2VoidLock&>);
  static_assert(!std::is_nothrow_constructible_v<SeggerRttLockedGuard<Mutex>, Mutex&>);
  SeggerRtt::Reset();
  ConfigureTestChannel();
  P2ErrorLock error;
  TEST_ASSERT(WriteLocked(0u, error, "x", 1u) == 0u);
  TEST_ASSERT(error.locks == 1u && error.unlocks == 0u);
  error.result = ErrorCode::OK;
  TEST_ASSERT(WriteSkipLocked(0u, error, "x", 1u) == 1u);
  TEST_ASSERT(error.locks == 2u && error.unlocks == 1u);
  P2BoolLock boolean;
  TEST_ASSERT(WriteTrimLocked(0u, boolean, "y", 1u) == 0u);
  TEST_ASSERT(boolean.locks == 1u && boolean.unlocks == 0u);
  boolean.result = true;
  TEST_ASSERT(WriteLocked(0u, boolean, "y", 1u) == 1u);
  TEST_ASSERT(boolean.locks == 2u && boolean.unlocks == 1u);
  P2StateLock state;
  TEST_ASSERT(WriteLocked(0u, state, "z", 1u) == 1u);
  TEST_ASSERT(state.locks == 1u && state.unlocks == 1u);
  {
    SeggerRttLockedGuard outer(state);
    SeggerRttLockedGuard inner(state);
    TEST_ASSERT(outer.IsLocked() && inner.IsLocked());
  }
  TEST_ASSERT(state.locks == 3u && state.unlocks == 3u);
  P2BothLock both;
  TEST_ASSERT(WriteLocked(0u, both, "v", 1u) == 1u);
  TEST_ASSERT(both.locks == 1u && both.unlocks == 1u);
  const auto old_locks = error.locks;
  TEST_ASSERT(WriteLocked(0u, error, nullptr, 1u) == 0u);
  TEST_ASSERT(WriteLocked(0u, error, "x", 0u) == 0u);
  TEST_ASSERT(WriteSkipLocked(0u, error, nullptr, 1u) == 0u);
  TEST_ASSERT(WriteSkipLocked(0u, error, "x", 0u) == 0u);
  TEST_ASSERT(WriteTrimLocked(0u, error, nullptr, 1u) == 0u);
  TEST_ASSERT(WriteTrimLocked(0u, error, "x", 0u) == 0u);
  TEST_ASSERT(error.locks == old_locks);
  // Bounded acquisition model: all four-call success/failure schedules. An
  // unconditional Unlock negative control disagrees whenever acquisition fails.
  unsigned rejected = 0u;
  for (unsigned schedule = 0u; schedule < 16u; ++schedule)
  {
    P2BoolLock model;
    unsigned acquired = 0u;
    for (unsigned step = 0u; step < 4u; ++step)
    {
      model.result = (schedule & (1u << step)) != 0u;
      const size_t written = WriteSkipLocked(0u, model, "m", 1u);
      TEST_ASSERT(written == (model.result ? 1u : 0u));
      acquired += model.result ? 1u : 0u;
      rejected += model.result ? 0u : 1u;
      TEST_ASSERT(model.locks == step + 1u && model.unlocks == acquired);
    }
  }
  TEST_ASSERT(rejected == 32u);
  TEST_ASSERT(WriteLocked(SeggerRtt::MAX_NUM_UP_BUFFERS, state, "x", 1u) == 0u);
  TEST_ASSERT(state.locks == 4u && state.unlocks == 4u);
  SeggerRtt::Reset();
}

void CheckTryLock()
{
  using namespace LibXR::Debug;
  static_assert(RttBasicLock<RttTryLock> && !RttScopedStateLock<RttTryLock>);
  static_assert(!std::is_copy_constructible_v<RttTryLock> &&
                !std::is_move_constructible_v<RttTryLock>);
  RttTryLock lock;
  static_assert(noexcept(WriteSkipLocked(CH, lock, nullptr, 0u)));
  SeggerRtt::Reset();
  std::array<char, 8> ring{};
  TEST_ASSERT(SeggerRtt::ConfigUpBuffer(CH, "ISR", ring.data(), ring.size()) ==
              ErrorCode::OK);
  // A weak CAS can fail spuriously. Only the host test retries an uncontended lock.
  bool acquired = false;
  for (unsigned i = 0; i < 64u && !acquired; ++i)
  {
    acquired = lock.Lock();
  }
  TEST_ASSERT(acquired);
  const auto before = ring;
  TEST_ASSERT(WriteLocked(CH, lock, "x", 1u) == 0u);
  TEST_ASSERT(WriteSkipLocked(CH, lock, "y", 1u) == 0u);
  TEST_ASSERT(WriteTrimLocked(CH, lock, "z", 1u) == 0u);
  TEST_ASSERT(!lock.Lock());
  TEST_ASSERT(ring == before && _SEGGER_RTT.up[CH].wr_off == 0u &&
              _SEGGER_RTT.up[CH].rd_off == 0u);
  lock.Unlock();
  size_t written = 0u;
  for (unsigned i = 0; i < 64u && written == 0u; ++i)
  {
    written = WriteSkipLocked(CH, lock, "ok", 2u);
  }
  TEST_ASSERT(written == 2u && MockProbe::DrainUpString(CH) == "ok");
  SeggerRtt::Reset();
}

// CPU readers share the producer lock to establish happens-before for probe ABI offsets.
template <typename Lock>
void CheckP2ConcurrentLockedFrames()
{
  using LibXR::Debug::WriteLocked;
  SeggerRtt::Reset();
  CacheOpsScope no_cache({});
  std::array<char, 257> ring{};
  TEST_ASSERT(SeggerRtt::ConfigUpBuffer(CH, "Frames", ring.data(), ring.size()) ==
              ErrorCode::OK);
  constexpr uint32_t WRITERS = 4u;
  constexpr uint32_t MESSAGES = 2000u;
  struct Frame
  {
    uint32_t magic;
    uint32_t writer;
    uint32_t sequence;
    uint32_t checksum;
  };
  static_assert(sizeof(Frame) == 16u);
  Lock lock;
  std::atomic<uint32_t> start{0u};
  std::atomic<uint32_t> consumed{0u};
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
  std::array<std::thread, WRITERS> producers;
  for (uint32_t id = 0u; id < WRITERS; ++id)
  {
    producers[id] = std::thread(
        [&, id]
        {
          while (start.load(std::memory_order_acquire) == 0u)
          {
            std::this_thread::yield();
          }
          for (uint32_t seq = 0u; seq < MESSAGES; ++seq)
          {
            const Frame frame{0x52545432u, id, seq, 0x52545432u ^ id ^ seq};
            while (WriteLocked(CH, lock, &frame, sizeof(frame)) != sizeof(frame))
            {
              TEST_ASSERT(std::chrono::steady_clock::now() < deadline);
              std::this_thread::yield();
            }
          }
        });
  }
  std::thread consumer(
      [&]
      {
        std::array<uint32_t, WRITERS> next{};
        start.store(1u, std::memory_order_release);
        while (consumed.load(std::memory_order_relaxed) < WRITERS * MESSAGES)
        {
          Frame frame{};
          size_t count = 0u;
          {
            LibXR::Debug::SeggerRttLockedGuard guard(lock);
            if (guard.IsLocked())
            {
              count = SeggerRtt::ReadUpBufferNoLock(CH, &frame, sizeof(frame));
            }
          }
          if (count == 0u)
          {
            TEST_ASSERT(std::chrono::steady_clock::now() < deadline);
            std::this_thread::yield();
            continue;
          }
          TEST_ASSERT(count == sizeof(frame) && frame.magic == 0x52545432u);
          TEST_ASSERT(frame.writer < WRITERS && frame.sequence == next[frame.writer]);
          TEST_ASSERT(frame.checksum == (frame.magic ^ frame.writer ^ frame.sequence));
          ++next[frame.writer];
          consumed.fetch_add(1u, std::memory_order_relaxed);
        }
        for (uint32_t count : next)
        {
          TEST_ASSERT(count == MESSAGES);
        }
      });
  for (auto& producer : producers)
  {
    producer.join();
  }
  consumer.join();
  TEST_ASSERT(consumed.load() == WRITERS * MESSAGES);
  TEST_ASSERT(!SeggerRtt::HasDataUp(CH));
  SeggerRtt::Reset();
}

void CheckP2ColdInitialization()
{
  CacheOpsScope no_cache({});
  char out{};
  constexpr bool HAS_UP = SeggerRtt::UP0_BUFFER_SIZE != 0u;
  constexpr bool HAS_DOWN = SeggerRtt::DOWN0_BUFFER_SIZE != 0u;
  _SEGGER_RTT.id[0] = '\0';
  TEST_ASSERT(!SeggerRtt::HasDataUp());
  TEST_ASSERT(SeggerRtt::IsInitialized());
  _SEGGER_RTT.id[0] = '\0';
  TEST_ASSERT(SeggerRtt::WriteWithOverwriteNoLock(0u, "x", 1u) == size_t{HAS_UP});
  _SEGGER_RTT.id[0] = '\0';
  TEST_ASSERT(SeggerRtt::ReadUpBufferNoLock(0u, &out, 1u) == 0u);
  _SEGGER_RTT.id[0] = '\0';
  TEST_ASSERT(SeggerRtt::WriteDownBufferNoLock(0u, "x", 1u) == size_t{HAS_DOWN});
  TEST_ASSERT(SeggerRtt::ReadNoLock(0u, &out, 1u) == size_t{HAS_DOWN});
  TEST_ASSERT(!HAS_DOWN || out == 'x');
  _SEGGER_RTT.id[0] = '\0';
  TEST_ASSERT(SeggerRtt::SetUpBufferMode(0u, SeggerRtt::Mode::NO_BLOCK_TRIM) ==
              (HAS_UP ? ErrorCode::OK : ErrorCode::STATE_ERR));
  _SEGGER_RTT.id[0] = '\0';
  TEST_ASSERT(SeggerRtt::SetDownBufferMode(0u, SeggerRtt::Mode::NO_BLOCK_TRIM) ==
              (HAS_DOWN ? ErrorCode::OK : ErrorCode::STATE_ERR));
  SeggerRtt::Reset();
}

void CheckUnalignedCopiesAndStrings()
{
  CacheOpsScope no_cache({});
  alignas(4) std::array<char, 528> ring{};
  alignas(4) std::array<uint8_t, 264> source{};
  std::array<uint8_t, 264> output{};
  for (size_t i = 0; i < source.size(); ++i)
  {
    source[i] = static_cast<uint8_t>(i * 37u);
  }
  SeggerRtt::Reset();
  for (uint32_t phase = 0; phase < 4; ++phase)
  {
    TEST_ASSERT(SeggerRtt::ConfigUpBuffer(CH, "copy", ring.data() + phase, 521u) ==
                ErrorCode::OK);
    for (uint32_t start : {0u, 1u, 257u, 510u})
    {
      for (size_t offset = 0; offset < 4; ++offset)
      {
        for (size_t len = 0; len <= 256; ++len)
        {
          ring.fill(static_cast<char>(0x5A));
          _SEGGER_RTT.up[CH].wr_off = start;
          _SEGGER_RTT.up[CH].rd_off = start;
          TEST_ASSERT(SeggerRtt::WriteSkipNoLock(CH, source.data() + offset, len) == len);
          TEST_ASSERT(_SEGGER_RTT.up[CH].wr_off == (start + len) % 521u);
          output.fill(0xCC);
          TEST_ASSERT(SeggerRtt::ReadUpBufferNoLock(CH, output.data() + offset, len) ==
                      len);
          TEST_ASSERT(std::memcmp(source.data() + offset, output.data() + offset, len) ==
                      0);
          TEST_ASSERT(output[offset + len] == 0xCC);
          TEST_ASSERT(ring[phase + 521u] == static_cast<char>(0x5A));
          TEST_ASSERT(SeggerRtt::ConfigDownBuffer(CH, "down-copy", ring.data() + phase,
                                                  521u) == ErrorCode::OK);
          _SEGGER_RTT.down[CH].rd_off = start;
          _SEGGER_RTT.down[CH].wr_off = start;
          TEST_ASSERT(SeggerRtt::WriteDownBufferNoLock(CH, source.data() + offset, len) ==
                      len);
          TEST_ASSERT(SeggerRtt::ReadNoLock(CH, output.data() + offset, len) == len);
          TEST_ASSERT(std::memcmp(source.data() + offset, output.data() + offset, len) ==
                      0);
        }
      }
    }
  }
  alignas(4) std::array<char, 268> text{};
  for (size_t offset = 0; offset < 4; ++offset)
  {
    for (size_t len = 0; len <= 256; ++len)
    {
      text.fill(static_cast<char>(0x81));
      text[offset + len] = '\0';
      _SEGGER_RTT.up[CH].wr_off = 510u;
      _SEGGER_RTT.up[CH].rd_off = 510u;
      TEST_ASSERT(SeggerRtt::WriteStringNoLock(CH, text.data() + offset) == len);
      TEST_ASSERT(MockProbe::DrainUp(CH).size() == len);
    }
  }
  SeggerRtt::Reset();
}

// SEGGER 环保留一字节，按协议推导偏移 / Derive offsets from the one-slot-empty ABI.
void CheckAlignedWrapCase(size_t src_offset, size_t dst_offset, size_t ring_offset,
                          uint32_t start_offset, size_t length)
{
  alignas(8) std::array<char, 784> ring{};
  alignas(8) std::array<uint8_t, 528> source{}, second_source{}, output{},
      second_output{};
  const auto pattern = MakePattern(length, 0x39u);
  const size_t split = length / 2u;
  std::memcpy(source.data() + src_offset, pattern.data(), length);
  std::memcpy(second_source.data() + src_offset, pattern.data() + split, length - split);
  // 长度 1 在末字节推进到零；其余长度真正跨尾。变长环覆盖全部起点模 8。
  // Length 1 rolls to zero; others straddle the end. Vary size for every start modulo 8.
  const uint32_t tail =
      length == 1u ? 1u : static_cast<uint32_t>(std::min(length - 1u, size_t{8u}));
  const uint32_t size = 768u + (start_offset + tail) % 8u;
  const uint32_t start = size - tail;
  const uint32_t end = static_cast<uint32_t>((start + length) % size);
  TEST_ASSERT(start % 8u == start_offset);
  TEST_ASSERT(SeggerRtt::ConfigUpBuffer(CH, "matrix-up", ring.data() + ring_offset,
                                        size) == ErrorCode::OK);
  TEST_ASSERT(SeggerRtt::ConfigDownBuffer(CH, "matrix-down", ring.data() + ring_offset,
                                          size) == ErrorCode::OK);

  for (unsigned writer = 0u; writer < 4u; ++writer)
  {
    for (unsigned reader = 0u; reader < 2u; ++reader)
    {
      ring.fill(0x5A);
      auto& up = _SEGGER_RTT.up[CH];
      up.wr_off = start;
      up.rd_off = start;
      size_t written = 0u;
      if (writer == 0u)
      {
        written = SeggerRtt::WriteSkipNoLock(CH, source.data() + src_offset, length);
      }
      else if (writer == 1u)
      {
        written = SeggerRtt::WriteTrimNoLock(CH, source.data() + src_offset, length);
      }
      else
      {
        written =
            SeggerRtt::WriteUpSpans(CH, source.data() + src_offset, split,
                                    second_source.data() + src_offset, length - split,
                                    writer == 2u ? SeggerRtt::Mode::NO_BLOCK_SKIP
                                                 : SeggerRtt::Mode::NO_BLOCK_TRIM);
      }
      TEST_ASSERT(written == length);
      TEST_ASSERT(up.wr_off == end && up.rd_off == start);
      if (reader == 0u)
      {
        TEST_ASSERT(MockProbe::DrainUp(CH) == pattern);
      }
      else
      {
        output.fill(0xCC);
        TEST_ASSERT(SeggerRtt::ReadUpBufferNoLock(CH, output.data() + dst_offset,
                                                  length) == length);
        TEST_ASSERT(std::memcmp(output.data() + dst_offset, pattern.data(), length) == 0);
        TEST_ASSERT(output[dst_offset + length] == 0xCC);
        TEST_ASSERT(std::all_of(output.begin(), output.begin() + dst_offset,
                                [](uint8_t byte) { return byte == 0xCC; }));
      }
      TEST_ASSERT(up.wr_off == end && up.rd_off == end);
      TEST_ASSERT(ring[ring_offset + size] == 0x5A);
      TEST_ASSERT(std::all_of(ring.begin(), ring.begin() + ring_offset,
                              [](char byte) { return byte == 0x5A; }));
    }
  }
  for (unsigned writer = 0u; writer < 2u; ++writer)
  {
    for (unsigned reader = 0u; reader < 2u; ++reader)
    {
      ring.fill(0x5A);
      output.fill(0xCC);
      second_output.fill(0xCC);
      auto& down = _SEGGER_RTT.down[CH];
      down.wr_off = start;
      down.rd_off = start;
      const size_t written =
          writer == 0u
              ? SeggerRtt::WriteDownBufferNoLock(CH, source.data() + src_offset, length)
              : MockProbe::InjectDown(CH, source.data() + src_offset, length);
      TEST_ASSERT(written == length);
      TEST_ASSERT(down.wr_off == end && down.rd_off == start);
      if (reader == 0u)
      {
        TEST_ASSERT(SeggerRtt::ReadNoLock(CH, output.data() + dst_offset, length) ==
                    length);
        TEST_ASSERT(std::memcmp(output.data() + dst_offset, pattern.data(), length) == 0);
        TEST_ASSERT(output[dst_offset + length] == 0xCC);
      }
      else
      {
        TEST_ASSERT(SeggerRtt::ReadDownToSpans(CH, output.data() + dst_offset, split,
                                               second_output.data() + dst_offset,
                                               length - split) == length);
        TEST_ASSERT(std::memcmp(output.data() + dst_offset, pattern.data(), split) == 0);
        TEST_ASSERT(std::memcmp(second_output.data() + dst_offset, pattern.data() + split,
                                length - split) == 0);
        TEST_ASSERT(output[dst_offset + split] == 0xCC);
        TEST_ASSERT(second_output[dst_offset + length - split] == 0xCC);
      }
      TEST_ASSERT(down.wr_off == end && down.rd_off == end);
      TEST_ASSERT(std::all_of(output.begin(), output.begin() + dst_offset,
                              [](uint8_t byte) { return byte == 0xCC; }));
      TEST_ASSERT(std::all_of(second_output.begin(), second_output.begin() + dst_offset,
                              [](uint8_t byte) { return byte == 0xCC; }));
      TEST_ASSERT(ring[ring_offset + size] == 0x5A);
      TEST_ASSERT(std::all_of(ring.begin(), ring.begin() + ring_offset,
                              [](char byte) { return byte == 0x5A; }));
    }
  }
}

// 源、目标、环基址、环内起点的完整笛卡尔积 / Full Cartesian alignment matrix.
void CheckAlignedWrapMatrix()
{
  SeggerRtt::Reset();
  for (size_t length : {1u, 3u, 7u, 15u, 16u, 17u, 31u, 63u, 64u, 65u, 257u, 513u})
  {
    for (size_t alignment = 0u; alignment < 4096u; ++alignment)
    {
      CheckAlignedWrapCase(alignment % 8u, (alignment / 8u) % 8u, (alignment / 64u) % 8u,
                           static_cast<uint32_t>(alignment / 512u), length);
    }
  }
  SeggerRtt::Reset();
}

// 单上下文无操作锁 / No-op lock in a single context.
void CheckNoOpLock()
{
  using namespace LibXR::Debug;
  static_assert(LibXR::Debug::RttBasicLock<LibXR::Debug::RttNoOpLock>);
  SeggerRtt::Reset();
  std::array<char, 8> ring{};
  TEST_ASSERT(SeggerRtt::ConfigUpBuffer(CH, "no-op", ring.data(), ring.size()) ==
              ErrorCode::OK);
  RttNoOpLock lock;
  {
    SeggerRttLockedGuard guard(lock);
    TEST_ASSERT(guard.IsLocked());
    TEST_ASSERT(SeggerRtt::WriteSkipNoLock(CH, "g", 1u) == 1u);
  }
  TEST_ASSERT(MockProbe::DrainUpString(CH) == "g");
  using Writer = size_t (*)(uint32_t, RttNoOpLock&, const void*, size_t);
  for (Writer writer : {&WriteLocked<RttNoOpLock>, &WriteSkipLocked<RttNoOpLock>,
                        &WriteTrimLocked<RttNoOpLock>})
  {
    TEST_ASSERT(writer(CH, lock, nullptr, 1u) == 0u);
    TEST_ASSERT(writer(CH, lock, "", 0u) == 0u);
    TEST_ASSERT(SeggerRtt::GetBytesInUpBuffer(CH) == 0u);
    TEST_ASSERT(writer(CH, lock, "hello", 5u) == 5u);
    TEST_ASSERT(MockProbe::DrainUpString(CH) == "hello");
    TEST_ASSERT(writer(CH, lock, "1234567", 7u) == 7u);
    const uint32_t wr = _SEGGER_RTT.up[CH].wr_off;
    const uint32_t rd = _SEGGER_RTT.up[CH].rd_off;
    TEST_ASSERT(writer(CH, lock, "x", 1u) == 0u);
    TEST_ASSERT(_SEGGER_RTT.up[CH].wr_off == wr && _SEGGER_RTT.up[CH].rd_off == rd);
    TEST_ASSERT(MockProbe::DrainUpString(CH) == "1234567");
  }
  SeggerRtt::Reset();
}

// 未配置通道不得触及主机缓存 / Unconfigured channels must not touch host cache data.
void CheckUnconfiguredChannelContracts()
{
  SeggerRtt::Reset();
  static size_t invalidations = 0u;
  invalidations = 0u;
  CacheOpsScope cache_scope({nullptr, [](const void*, size_t) { ++invalidations; }});
  constexpr uint32_t INDEX = CH;
  PrepareUnconfiguredChannel();
  uint8_t bytes[8] = {};
  TEST_ASSERT(SeggerRtt::GetUpBufferCapacity(INDEX) == 0u);
  TEST_ASSERT(SeggerRtt::GetDownBufferCapacity(INDEX) == 0u);
  TEST_ASSERT(SeggerRtt::GetAvailWriteSpace(INDEX) == 0u);
  TEST_ASSERT(SeggerRtt::GetBytesInUpBuffer(INDEX) == 0u);
  TEST_ASSERT(SeggerRtt::GetBytesInDownBuffer(INDEX) == 0u);
  TEST_ASSERT(!SeggerRtt::HasData(INDEX));
  TEST_ASSERT(!SeggerRtt::HasDataUp(INDEX));
  TEST_ASSERT(invalidations == 0u);
  TEST_ASSERT(SeggerRtt::SetUpBufferMode(INDEX, SeggerRtt::Mode::NO_BLOCK_SKIP) ==
              ErrorCode::STATE_ERR);
  TEST_ASSERT(SeggerRtt::SetDownBufferMode(INDEX, SeggerRtt::Mode::NO_BLOCK_SKIP) ==
              ErrorCode::STATE_ERR);
  TEST_ASSERT(SeggerRtt::WriteNoLock(INDEX, bytes, sizeof(bytes)) == 0u);
  TEST_ASSERT(SeggerRtt::WriteSkipNoLock(INDEX, bytes, sizeof(bytes)) == 0u);
  TEST_ASSERT(SeggerRtt::WriteTrimNoLock(INDEX, bytes, sizeof(bytes)) == 0u);
  TEST_ASSERT(SeggerRtt::WriteUpSpans(INDEX, bytes, 4u, bytes + 4u, 4u,
                                      SeggerRtt::Mode::NO_BLOCK_SKIP) == 0u);
  TEST_ASSERT(SeggerRtt::ReadNoLock(INDEX, bytes, sizeof(bytes)) == 0u);
  TEST_ASSERT(SeggerRtt::ReadDownToSpans(INDEX, bytes, 4u, bytes + 4u, 4u) == 0u);
  TEST_ASSERT(SeggerRtt::WriteStringNoLock(INDEX, "hi") == 0u);
  TEST_ASSERT(SeggerRtt::WriteWithOverwriteNoLock(INDEX, bytes, sizeof(bytes)) == 0u);
  TEST_ASSERT(SeggerRtt::ReadUpBufferNoLock(INDEX, bytes, sizeof(bytes)) == 0u);
  TEST_ASSERT(SeggerRtt::WriteDownBufferNoLock(INDEX, bytes, sizeof(bytes)) == 0u);
  TEST_ASSERT(!SeggerRtt::PutCharNoLock(INDEX, 'a'));
  TEST_ASSERT(SeggerRtt::GetKeyNoLock(INDEX) == -1);
  TEST_ASSERT(invalidations == 0u);
  for (uint32_t raw_mode : {2u, 3u, UINT32_MAX})
  {
    const auto mode = static_cast<SeggerRtt::Mode>(raw_mode);
    TEST_ASSERT(SeggerRtt::ConfigUpBuffer(INDEX, "bad", bytes, sizeof(bytes), mode) ==
                ErrorCode::ARG_ERR);
    TEST_ASSERT(SeggerRtt::ConfigDownBuffer(INDEX, "bad", bytes, sizeof(bytes), mode) ==
                ErrorCode::ARG_ERR);
    TEST_ASSERT(SeggerRtt::SetUpBufferMode(INDEX, mode) == ErrorCode::ARG_ERR);
    TEST_ASSERT(SeggerRtt::SetDownBufferMode(INDEX, mode) == ErrorCode::ARG_ERR);
    TEST_ASSERT(SeggerRtt::AllocUpBuffer("bad", bytes, sizeof(bytes), mode) == -1);
    TEST_ASSERT(SeggerRtt::AllocDownBuffer("bad", bytes, sizeof(bytes), mode) == -1);
  }
  SeggerRtt::Reset();
}

}  // namespace

void test_segger_rtt()
{
  CheckAlignedWrapMatrix();
  CheckNoOpLock();
  CheckUnconfiguredChannelContracts();
  CheckUnalignedCopiesAndStrings();
  CheckP2ColdInitialization();
  CheckP2HasDataAndModes();
  CheckP2OverwriteExhaustive();
  CheckP2OverwritePublication();
  CheckP2HostRoleAndInvalidInputs();
  CheckP2Formatting();
  CheckP2LockPolicies();
  CheckTryLock();
  CheckP2ConcurrentLockedFrames<Mutex>();
  CheckP2ConcurrentLockedFrames<LibXR::Debug::RttTryLock>();
  CheckControlBlockAbiAndInit();
  CheckRingBufferCoreOperations();
  CheckRttUartOperationModes();
  CheckDeferredTx(TxFullPolicy::DROP_ON_FULL);
  CheckDeferredTx(TxFullPolicy::BACKPRESSURE);
  CheckStreamStdioAndTerminal();
  CheckTerminalTeardownWithPendingTx();
  CheckDropOnFullOverloadAndRecovery();
  CheckBackpressurePolicy();
  CheckDisabledRxNotification();
  CheckDownChannelShortWrite();
  CheckRxPollDuringRefill();
  CheckRxBackpressureZeroLoss();
  CheckLockFreeHelpersAndEdgeCases();
  SeggerRtt::Reset();
}
