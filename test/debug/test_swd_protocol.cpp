/**
 * @file test_swd_protocol.cpp
 * @brief SWD 请求与 ACK 编码测试 / SWD request and ACK encoding tests
 */

#include <initializer_list>

#include "debug/swd_protocol.hpp"
#include "test_assert.hpp"

using namespace LibXR::Debug::SwdProtocol;

namespace
{
constexpr uint8_t Packet(bool apndp, bool rnw, bool a2, bool a3)
{
  const bool parity = apndp ^ rnw ^ a2 ^ a3;
  return static_cast<uint8_t>(1u | (apndp ? 0x02u : 0u) | (rnw ? 0x04u : 0u) |
                              (a2 ? 0x08u : 0u) | (a3 ? 0x10u : 0u) |
                              (parity ? 0x20u : 0u) | 0x80u);
}

void TestRequestEncoding()
{
  struct Vec
  {
    Request req;
    uint8_t wire;
  };
  const Vec cases[] = {
      {MakeDpReadRequest(DpReadReg::IDCODE), 0xA5u},
      {MakeDpReadRequest(DpReadReg::RDBUFF), 0xBDu},
      {MakeDpWriteRequest(DpWriteReg::ABORT, 0u), 0x81u},
      {MakeDpWriteRequest(DpWriteReg::SELECT, 0u), 0xB1u},
      {MakeApReadRequest(0u), 0x87u},
      {MakeApWriteRequest(3u, 0u), 0xBBu},
  };
  for (const auto& c : cases)
  {
    TEST_ASSERT(EncodeRequest(c.req) == c.wire);
  }
  for (unsigned v = 0; v < 16u; ++v)
  {
    const bool apndp = (v & 1u) != 0u;
    const bool rnw = (v & 2u) != 0u;
    const uint8_t addr2b = static_cast<uint8_t>(v >> 2);
    TEST_ASSERT(EncodeRequest({apndp ? Port::AP : Port::DP, rnw, addr2b, 0xFFFFFFFFu}) ==
                Packet(apndp, rnw, (addr2b & 1u) != 0u, (addr2b & 2u) != 0u));
  }
  static_assert(EncodeRequest(MakeDpReadRequest(DpReadReg::IDCODE)) == 0xA5u);
}

void TestAckDecoding()
{
  TEST_ASSERT(DecodeAck(0x1u) == Ack::OK);
  TEST_ASSERT(DecodeAck(0x2u) == Ack::WAIT);
  TEST_ASSERT(DecodeAck(0x4u) == Ack::FAULT);
  TEST_ASSERT(DecodeAck(0x0u) == Ack::NO_ACK);
  for (unsigned bits : {0x3u, 0x5u, 0x6u, 0x7u})
  {
    TEST_ASSERT(DecodeAck(static_cast<uint8_t>(bits)) == Ack::PROTOCOL);
  }
  static_assert(DecodeAck(0x1u) == Ack::OK);
}
}  // namespace

void test_swd_protocol()
{
  TestRequestEncoding();
  TestAckDecoding();
}
