/**
 * @file test_jtag_protocol.cpp
 * @brief JTAG 协议打包、ACK 映射与链缓存测试 / JTAG protocol, ACK and chain cache tests
 */

#include <cstdint>
#include <initializer_list>
#include <utility>

#include "debug/jtag_protocol.hpp"
#include "test_assert.hpp"

using namespace LibXR::Debug::JtagProtocol;

namespace
{
void TestAckMapping()
{
  const std::pair<uint8_t, Ack> map[] = {
      {0x0u, Ack::NO_ACK},   {0x1u, Ack::WAIT},     {0x2u, Ack::OK},
      {0x4u, Ack::FAULT},    {0x3u, Ack::PROTOCOL}, {0x5u, Ack::PROTOCOL},
      {0x6u, Ack::PROTOCOL}, {0x7u, Ack::PROTOCOL}, {0xFAu, Ack::OK},
  };
  for (const auto& [raw, expected] : map)
  {
    TEST_ASSERT(MapJtagAck(raw) == expected);
  }
  static_assert(MapJtagAck(0x2u) == Ack::OK);
  static_assert(MapJtagAck(0x1u) == Ack::WAIT);
}

void TestPackAndUnpackDpDr()
{
  const Request wr = MakeApRequest(false, 2u, 0xA55A1234u);
  TEST_ASSERT(wr.port == Port::AP && !wr.rnw && wr.addr2b == 2u &&
              wr.wdata == 0xA55A1234u);
  const uint64_t packed_wr = PackDpDr(wr);
  TEST_ASSERT((packed_wr & 0x7u) == 0x4u && (packed_wr >> 3) == 0xA55A1234u);

  const Request rd = MakeDpRequest(true, 3u, 0xDEADBEEFu);
  TEST_ASSERT(rd.port == Port::DP && rd.rnw && rd.addr2b == 3u);
  const uint64_t packed_rd = PackDpDr(rd);
  TEST_ASSERT((packed_rd & 0x7u) == 0x7u && (packed_rd >> 3) == 0xDEADBEEFu);
  TEST_ASSERT(MakeApRequest(true, 0xFFu, 0x11223344u).addr2b == 0x3u);

  const struct
  {
    uint64_t raw;
    Ack ack;
    uint32_t rdata;
  } unpack_cases[] = {
      {(uint64_t{0xCAFEBABEu} << 3) | 0x2u, Ack::OK, 0xCAFEBABEu},
      {(uint64_t{0x12345678u} << 3) | 0x1u, Ack::WAIT, 0x12345678u},
      {(uint64_t{0x00000001u} << 3) | 0x7u, Ack::PROTOCOL, 0x00000001u},
  };
  for (const auto& c : unpack_cases)
  {
    Response resp{};
    UnpackDpDr(c.raw, resp);
    TEST_ASSERT(resp.ack == c.ack && resp.rdata == c.rdata);
  }
}

void TestChainCache()
{
  const uint8_t ir3[3] = {5u, 4u, 6u};
  const uint8_t ir1[1] = {4u};
  const struct
  {
    uint8_t count;
    uint8_t index;
    const uint8_t* ir;
    uint32_t ir_b;
    uint32_t ir_a;
    uint32_t dr_b;
    uint32_t dr_a;
  } cases[] = {
      {3u, 0u, ir3, 0u, 10u, 0u, 2u}, {3u, 1u, ir3, 5u, 6u, 1u, 1u},
      {3u, 2u, ir3, 9u, 0u, 2u, 0u},  {1u, 0u, ir1, 0u, 0u, 0u, 0u},
      {2u, 2u, ir3, 0u, 0u, 0u, 0u},  {0u, 0u, ir3, 0u, 0u, 0u, 0u},
  };
  for (const auto& c : cases)
  {
    ChainConfig cfg{c.count, c.index, c.ir};
    UpdateChainCache(cfg);
    TEST_ASSERT(cfg.ir_before_bits_len == c.ir_b && cfg.ir_after_bits_len == c.ir_a);
    TEST_ASSERT(cfg.dr_before_bits_len == c.dr_b && cfg.dr_after_bits_len == c.dr_a);
  }
}
}  // namespace

void test_jtag_protocol()
{
  TestAckMapping();
  TestPackAndUnpackDpDr();
  TestChainCache();
}
