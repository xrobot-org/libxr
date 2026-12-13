/**
 * @file test_rtt_config_matrix.cpp
 * @brief 零默认缓冲区与可选缓存操作配置测试 /
 *        Zero default storage and optional cache-operation configuration tests.
 */
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string_view>

#include "debug/rtt_uart.hpp"
#include "test_assert.hpp"

namespace
{
using namespace LibXR;
using LibXR::Debug::RttUart;
using LibXR::Debug::SeggerRtt;
using LibXR::Debug::TxFullPolicy;

size_t clean_calls = 0u;
size_t invalidate_calls = 0u;

// 独立探针按 SEGGER ABI 消费上行，不复用驱动读取实现。
// Independent probe consumes up-data through the SEGGER ABI, without driver reads.
void ExpectUp(std::string_view expected)
{
  auto& up = _SEGGER_RTT.up[0];
  for (char byte : expected)
  {
    TEST_ASSERT(up.rd_off != up.wr_off);
    TEST_ASSERT(static_cast<uint8_t>(up.buffer[up.rd_off]) == static_cast<uint8_t>(byte));
    up.rd_off = (up.rd_off + 1u) % up.size;
  }
  TEST_ASSERT(up.rd_off == up.wr_off);
}

void CheckConfiguredIo()
{
  TEST_ASSERT(SeggerRtt::WriteNoLock(0u, "up", 2u) == 2u);
  ExpectUp("up");
  TEST_ASSERT(SeggerRtt::WriteDownBufferNoLock(0u, "down", 4u) == 4u);
  TEST_ASSERT(SeggerRtt::HasData(0u));
  std::array<char, 4> received{};
  TEST_ASSERT(SeggerRtt::ReadNoLock(0u, received.data(), received.size()) ==
              received.size());
  TEST_ASSERT(std::memcmp(received.data(), "down", received.size()) == 0);
  TEST_ASSERT(!SeggerRtt::HasData(0u));
  TEST_ASSERT(SeggerRtt::SetTerminal(1u) == ErrorCode::OK);
  ExpectUp(
      std::string_view("\xff"
                       "1",
                       2u));
  TEST_ASSERT(SeggerRtt::TerminalOut(0u, "hi") == 2);
  ExpectUp(
      std::string_view("\xff"
                       "0hi\xff"
                       "1",
                       6u));

  char* const buffer = _SEGGER_RTT.up[0].buffer;
  const uint32_t size = _SEGGER_RTT.up[0].size;
  const uint32_t wr = _SEGGER_RTT.up[0].wr_off;
  const uint32_t rd = _SEGGER_RTT.up[0].rd_off;
  TEST_ASSERT(SeggerRtt::ConfigUpBuffer(0u, "Renamed", nullptr, 0u,
                                        SeggerRtt::Mode::NO_BLOCK_TRIM) == ErrorCode::OK);
  TEST_ASSERT(std::strcmp(_SEGGER_RTT.up[0].name, "Renamed") == 0);
  TEST_ASSERT(_SEGGER_RTT.up[0].buffer == buffer && _SEGGER_RTT.up[0].size == size);
  TEST_ASSERT(_SEGGER_RTT.up[0].wr_off == wr && _SEGGER_RTT.up[0].rd_off == rd);
  TEST_ASSERT((_SEGGER_RTT.up[0].flags & SeggerRtt::MODE_MASK) ==
              static_cast<uint32_t>(SeggerRtt::Mode::NO_BLOCK_TRIM));
  TEST_ASSERT(SeggerRtt::WriteStringNoLock(0u, "renamed") == 7u);
  ExpectUp("renamed");
}

#if LIBXR_RTT_UP0_BUFFER_SIZE == 0 && LIBXR_RTT_DOWN0_BUFFER_SIZE == 0
void CheckUnconfigured()
{
  TEST_ASSERT(_SEGGER_RTT.up[0].buffer == nullptr && _SEGGER_RTT.up[0].size == 0u);
  TEST_ASSERT(_SEGGER_RTT.down[0].buffer == nullptr && _SEGGER_RTT.down[0].size == 0u);
  TEST_ASSERT(SeggerRtt::GetUpBufferCapacity(0u) == 0u);
  TEST_ASSERT(SeggerRtt::GetDownBufferCapacity(0u) == 0u);
  TEST_ASSERT(SeggerRtt::ConfigUpBuffer(0u, "x", nullptr, 0u) == ErrorCode::STATE_ERR);
  TEST_ASSERT(SeggerRtt::ConfigDownBuffer(0u, "x", nullptr, 0u) == ErrorCode::STATE_ERR);
  TEST_ASSERT(_SEGGER_RTT.up[0].name == nullptr && _SEGGER_RTT.up[0].flags == 0u);
  TEST_ASSERT(_SEGGER_RTT.down[0].name == nullptr && _SEGGER_RTT.down[0].flags == 0u);
  for (auto mode : {SeggerRtt::Mode::NO_BLOCK_SKIP, SeggerRtt::Mode::NO_BLOCK_TRIM})
  {
    TEST_ASSERT(SeggerRtt::SetUpBufferMode(0u, mode) == ErrorCode::STATE_ERR);
    TEST_ASSERT(SeggerRtt::SetDownBufferMode(0u, mode) == ErrorCode::STATE_ERR);
  }
  TEST_ASSERT(SeggerRtt::SetTerminal(1u) == ErrorCode::STATE_ERR);
  TEST_ASSERT(SeggerRtt::TerminalOut(0u, "hi") == -1);
  TEST_ASSERT(!SeggerRtt::PutCharNoLock(0u, 'a'));
  TEST_ASSERT(SeggerRtt::GetKeyNoLock(0u) == -1);
  const size_t before = invalidate_calls;
  TEST_ASSERT(!SeggerRtt::HasData(0u));
  TEST_ASSERT(!SeggerRtt::HasDataUp(0u));
  TEST_ASSERT(invalidate_calls == before);
  TEST_ASSERT(SeggerRtt::GetAvailWriteSpace(0u) == 0u);
  TEST_ASSERT(SeggerRtt::GetBytesInUpBuffer(0u) == 0u);
  TEST_ASSERT(SeggerRtt::GetBytesInDownBuffer(0u) == 0u);
  uint8_t bytes[8] = {};
  TEST_ASSERT(SeggerRtt::WriteNoLock(0u, bytes, sizeof(bytes)) == 0u);
  TEST_ASSERT(SeggerRtt::WriteSkipNoLock(0u, bytes, sizeof(bytes)) == 0u);
  TEST_ASSERT(SeggerRtt::WriteTrimNoLock(0u, bytes, sizeof(bytes)) == 0u);
  TEST_ASSERT(SeggerRtt::WriteUpSpans(0u, bytes, 4u, bytes + 4u, 4u,
                                      SeggerRtt::Mode::NO_BLOCK_SKIP) == 0u);
  TEST_ASSERT(SeggerRtt::ReadNoLock(0u, bytes, sizeof(bytes)) == 0u);
  TEST_ASSERT(SeggerRtt::ReadDownToSpans(0u, bytes, 4u, bytes + 4u, 4u) == 0u);
  TEST_ASSERT(SeggerRtt::WriteStringNoLock(0u, "hi") == 0u);
  TEST_ASSERT(SeggerRtt::WriteWithOverwriteNoLock(0u, bytes, sizeof(bytes)) == 0u);
  TEST_ASSERT(SeggerRtt::ReadUpBufferNoLock(0u, bytes, sizeof(bytes)) == 0u);
  TEST_ASSERT(SeggerRtt::WriteDownBufferNoLock(0u, bytes, sizeof(bytes)) == 0u);
  TEST_ASSERT(invalidate_calls == before);
}

void CheckZeroStorage()
{
  CheckUnconfigured();
  {
    RttUart drop(0u, 0u, 16u, 64u, 4u, TxFullPolicy::DROP_ON_FULL);
    WriteOperation op;
    TEST_ASSERT(drop.Write(ConstRawData{"drop", 4u}, op) == ErrorCode::OK);
    TEST_ASSERT(drop.GetTxDroppedBytes() == 4u);
    TEST_ASSERT(drop.GetTxDroppedRequests() == 1u);
    TEST_ASSERT(drop.write_port_->Size() == 0u);
    drop.Poll();
    TEST_ASSERT(drop.GetTxDroppedBytes() == 4u);
    TEST_ASSERT(drop.GetTxDroppedRequests() == 1u);
  }
  std::array<char, 64> ext_up{}, ext_down{};
  {
    RttUart backpressure(0u, 0u, 16u, 64u, 4u, TxFullPolicy::BACKPRESSURE);
    WriteOperation op;
    TEST_ASSERT(backpressure.Write(ConstRawData{"queued", 6u}, op) == ErrorCode::OK);
    TEST_ASSERT(backpressure.write_port_->Size() == 6u);
    backpressure.Poll();
    TEST_ASSERT(backpressure.write_port_->Size() == 6u);
    TEST_ASSERT(backpressure.GetTxDroppedBytes() == 0u);
    TEST_ASSERT(backpressure.GetTxDroppedRequests() == 0u);
    TEST_ASSERT(SeggerRtt::ConfigUpBuffer(0u, "ExtUp", ext_up.data(), ext_up.size()) ==
                ErrorCode::OK);
    TEST_ASSERT(SeggerRtt::ConfigDownBuffer(0u, "ExtDown", ext_down.data(),
                                            ext_down.size()) == ErrorCode::OK);
    backpressure.Poll();
    TEST_ASSERT(backpressure.write_port_->Size() == 0u);
    ExpectUp("queued");
  }
  TEST_ASSERT(SeggerRtt::GetUpBufferCapacity(0u) == ext_up.size() - 1u);
  TEST_ASSERT(SeggerRtt::GetDownBufferCapacity(0u) == ext_down.size() - 1u);
  CheckConfiguredIo();
  SeggerRtt::Reset();
  CheckUnconfigured();
  TEST_ASSERT(SeggerRtt::AllocUpBuffer("allocated-up", ext_up.data(), ext_up.size()) ==
              0);
  TEST_ASSERT(SeggerRtt::AllocDownBuffer("allocated-down", ext_down.data(),
                                         ext_down.size()) == 0);
  CheckConfiguredIo();
  SeggerRtt::Reset();
}
#endif
}  // namespace

extern "C" void libxr_fatal_error(const char* file, uint32_t line, bool)
{
  std::fprintf(stderr, "%s:%u: product assertion failed\n", file ? file : "(no location)",
               line);
  std::abort();
}

extern "C" void libxr_fatal_error_and_print(const char* file, uint32_t line, bool in_isr)
{
  libxr_fatal_error(file, line, in_isr);
}

int main()
{
  SeggerRtt::SetCacheOps({[](const void*, size_t) { ++clean_calls; },
                          [](const void*, size_t) { ++invalidate_calls; }});
  // A retained NOLOAD block may have a valid ID and obsolete buffer addresses.
  static char stale[8];
  std::memcpy(_SEGGER_RTT.id, "SEGGER RTT", 10u);
  _SEGGER_RTT.up[0].buffer = stale;
  _SEGGER_RTT.up[0].size = sizeof(stale);
  _SEGGER_RTT.down[0].buffer = stale;
  _SEGGER_RTT.down[0].size = sizeof(stale);
  TEST_ASSERT(!SeggerRtt::IsInitialized());
  SeggerRtt::Init();
  TEST_ASSERT(SeggerRtt::IsInitialized());
  TEST_ASSERT(_SEGGER_RTT.up[0].buffer != stale);
  TEST_ASSERT(_SEGGER_RTT.down[0].buffer != stale);
#if LIBXR_RTT_UP0_BUFFER_SIZE == 0 && LIBXR_RTT_DOWN0_BUFFER_SIZE == 0
  CheckZeroStorage();
#else
  static_assert(LIBXR_RTT_UP0_BUFFER_SIZE == 64 && LIBXR_RTT_DOWN0_BUFFER_SIZE == 16);
  TEST_ASSERT(SeggerRtt::GetUpBufferCapacity(0u) == 63u);
  TEST_ASSERT(SeggerRtt::GetDownBufferCapacity(0u) == 15u);
  CheckConfiguredIo();
  SeggerRtt::Reset();
  CheckConfiguredIo();
#endif
#if !LIBXR_RTT_ENABLE_CACHE_OPS
  TEST_ASSERT(clean_calls == 0u);
  TEST_ASSERT(invalidate_calls == 0u);
#endif
  SeggerRtt::SetCacheOps({});
  std::puts("RTT config matrix: channel storage, I/O, and cache contracts passed");
  return 0;
}
