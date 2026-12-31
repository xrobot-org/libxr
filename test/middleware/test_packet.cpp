/**
 * @file test_packet.cpp
 * @brief Topic 报文打包与解析测试 / Topic packet packing and parsing tests.
 */

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>
#include <vector>

#include "crc.hpp"
#include "libxr_def.hpp"
#include "message.hpp"
#include "message_test_payloads.hpp"
#include "test_assert.hpp"

inline uint64_t TimestampUs(const LibXR::MicrosecondTimestamp& ts)
{
  return static_cast<uint64_t>(ts);
}

inline std::vector<uint8_t> BuildPacketWithPayloadBytesForTest(
    uint32_t topic_crc32, const void* payload, size_t len, LibXR::MicrosecondTimestamp ts)
{
  std::vector<uint8_t> b(LibXR::Topic::PACK_BASE_SIZE + len, 0U);
  auto* h = reinterpret_cast<LibXR::Topic::PackedDataHeader*>(b.data());
  h->prefix = LibXR::Topic::PACKET_PREFIX;
  h->SetDataLen(static_cast<uint32_t>(len));
  h->topic_name_crc32 = topic_crc32;
  h->SetTimestamp(ts);
  h->version = LibXR::Topic::PACKET_VERSION;
  h->pack_header_crc8 = LibXR::CRC8::Calculate(b.data(), sizeof(*h) - 1U);
  if (len > 0U && payload != nullptr)
  {
    std::memcpy(b.data() + sizeof(*h), payload, len);
  }
  b[sizeof(*h) + len] = LibXR::CRC8::Calculate(b.data(), sizeof(*h) + len);
  return b;
}

namespace
{
void AppendPacket(std::vector<uint8_t>& s, const void* p, size_t sz)
{
  const auto* b = static_cast<const uint8_t*>(p);
  s.insert(s.end(), b, b + sz);
}

void TestPacketHeaderAndServerParse()
{
  constexpr size_t PKT_SZ = LibXR::Topic::PACK_BASE_SIZE + sizeof(double);
  auto domain = LibXR::Topic::Domain("message_packet_domain");
  auto topic = LibXR::Topic::CreateTopic<double>("message_packet_tp", &domain);

  struct Ctx
  {
    bool isr = false;
    LibXR::MicrosecondTimestamp ts;
    double val = 0.0;
    size_t count = 0;
  } ctx;
  auto cb = LibXR::Topic::Callback::Create(
      [](bool isr, Ctx* c, LibXR::MicrosecondTimestamp ts, double& d)
      {
        c->isr = isr;
        c->ts = ts;
        c->val = d;
        ++c->count;
      },
      &ctx);
  topic.RegisterCallback(cb);

  LibXR::Topic::PackedData<double> packed;
  LibXR::Topic::Server srv(512);
  TEST_ASSERT(srv.RegisteredTopicCount() == 0U);
  srv.Register(topic);
  srv.Register(topic);
  TEST_ASSERT(srv.RegisteredTopicCount() == 1U);

  for (bool isr : {true, false})
  {
    const double v = isr ? 48.48 : 56.56;
    const uint64_t ts = isr ? 4004ULL : 5005ULL;
    ctx.val = -1.0;
    ctx.isr = !isr;
    TEST_ASSERT(topic.PackData(v, packed, LibXR::MicrosecondTimestamp(ts)) ==
                    LibXR::ErrorCode::OK &&
                srv.ParseDataFromCallback(LibXR::ConstRawData(packed), isr) == 1 &&
                ctx.val == v && TimestampUs(ctx.ts) == ts && ctx.isr == isr);
  }

  const LibXR::MicrosecondTimestamp ts2(0x010203040506ULL);
  TEST_ASSERT(topic.PackData(64.64, packed, ts2) == LibXR::ErrorCode::OK &&
              packed.raw.header_.prefix == LibXR::Topic::PACKET_PREFIX &&
              packed.raw.header_.version == LibXR::Topic::PACKET_VERSION &&
              packed.raw.header_.data_len_raw[0] == sizeof(double) &&
              packed.raw.header_.data_len_raw[1] == 0 &&
              packed.raw.header_.data_len_raw[2] == 0 &&
              TimestampUs(packed.GetTimestamp()) == TimestampUs(ts2));
  for (size_t i = 0; i < 6; ++i)
  {
    TEST_ASSERT(packed.raw.header_.timestamp_us_raw[i] == static_cast<uint8_t>(6 - i));
  }
  auto* pkt = reinterpret_cast<uint8_t*>(&packed);
  LibXR::Topic::Server exact_srv(PKT_SZ);
  exact_srv.Register(topic);
  const uint8_t noise[5] = {1, 2, 3, 4, 5};
  std::vector<uint8_t> wrap(pkt + PKT_SZ - 2, pkt + PKT_SZ);
  AppendPacket(wrap, pkt, PKT_SZ);
  ctx.val = -1.0;
  ctx.ts = LibXR::MicrosecondTimestamp(0);
  ctx.count = 0;
  TEST_ASSERT(srv.ParseData(LibXR::ConstRawData(pkt, 3)) == 0 &&
              srv.ParseData(LibXR::ConstRawData(pkt + 3, PKT_SZ - 3)) == 1 &&
              ctx.count == 1U && ctx.val == 64.64 &&
              TimestampUs(ctx.ts) == TimestampUs(ts2));
  ctx.val = -1.0;
  ctx.ts = LibXR::MicrosecondTimestamp(0);
  ctx.count = 0;
  TEST_ASSERT(exact_srv.ParseData(LibXR::ConstRawData(packed)) == 1 && ctx.count == 1U &&
              ctx.val == 64.64 && TimestampUs(ctx.ts) == TimestampUs(ts2) &&
              exact_srv.ParseData(LibXR::ConstRawData(noise, 5)) == 0 &&
              exact_srv.ParseData(LibXR::ConstRawData(pkt, PKT_SZ - 2)) == 0);
  ctx.val = -1.0;
  ctx.ts = LibXR::MicrosecondTimestamp(0);
  ctx.count = 0;
  TEST_ASSERT(exact_srv.ParseData(LibXR::ConstRawData(wrap.data(), wrap.size())) == 2 &&
              ctx.count == 2U && ctx.val == 64.64 &&
              TimestampUs(ctx.ts) == TimestampUs(ts2));

  uint8_t raw_pkt[PKT_SZ] = {}, small_pkt[PKT_SZ - 1] = {};
  const double raw_v = 72.72;
  const LibXR::MicrosecondTimestamp raw_ts(6006);
  uint32_t wrong_sz = 0;
  ctx.val = -1.0;
  TEST_ASSERT(topic.PackRaw(LibXR::ConstRawData(raw_v), LibXR::RawData(raw_pkt, PKT_SZ),
                            raw_ts) == LibXR::ErrorCode::OK &&
              srv.ParseData(LibXR::ConstRawData(raw_pkt, PKT_SZ)) == 1 &&
              ctx.val == raw_v && TimestampUs(ctx.ts) == TimestampUs(raw_ts) &&
              topic.PackRaw(LibXR::ConstRawData(wrong_sz),
                            LibXR::RawData(raw_pkt, PKT_SZ),
                            raw_ts) == LibXR::ErrorCode::SIZE_ERR &&
              topic.PackRaw(LibXR::ConstRawData(raw_v),
                            LibXR::RawData(small_pkt, sizeof(small_pkt)),
                            raw_ts) == LibXR::ErrorCode::NO_BUFF &&
              topic.PackRaw(LibXR::ConstRawData(raw_v), LibXR::RawData(), raw_ts) ==
                  LibXR::ErrorCode::PTR_NULL);
}

template <typename T>
void CheckPacketRoundTrip(LibXR::Topic::Domain& domain, LibXR::Topic::Server& srv,
                          const char* name, const T& tx, uint64_t ts_us, T& rx_out,
                          LibXR::MicrosecondTimestamp& ts_out)
{
  auto tp = LibXR::Topic::CreateTopic<T>(name, &domain);
  struct Ctx
  {
    T* rx;
    LibXR::MicrosecondTimestamp* ts;
  } ctx{&rx_out, &ts_out};
  auto cb = LibXR::Topic::Callback::Create(
      [](bool, Ctx* c, LibXR::MicrosecondTimestamp ts, T& d)
      {
        *c->ts = ts;
        *c->rx = d;
      },
      &ctx);
  tp.RegisterCallback(cb);
  srv.Register(tp);
  LibXR::Topic::PackedData<T> pkt;
  TEST_ASSERT(
      tp.PackData(tx, pkt, LibXR::MicrosecondTimestamp(ts_us)) == LibXR::ErrorCode::OK &&
      srv.ParseData(LibXR::ConstRawData(pkt)) == 1 && TimestampUs(ts_out) == ts_us);
}

void TestPacketAlignmentAndStrictLength()
{
  auto domain = LibXR::Topic::Domain("message_packet_alignment_domain");
  LibXR::Topic::Server srv(512);

  WideAlignedPayload aligned_rx{};
  LibXR::MicrosecondTimestamp aligned_ts(0);
  WideAlignedPayload aligned_tx{0x1122334455667788ULL, 0x8877665544332211ULL};
  CheckPacketRoundTrip(domain, srv, "aligned_packet_tp", aligned_tx, 6106, aligned_rx,
                       aligned_ts);
  TEST_ASSERT(aligned_rx.right == aligned_tx.right);

  auto prefix_tp = LibXR::Topic::CreateTopic<PrefixIntPayload>("prefix_int_tp", &domain);
  static PrefixIntPayload prefix_rx{};
  static size_t prefix_cnt = 0U;
  auto prefix_cb = LibXR::Topic::Callback::Create(
      [](bool, void*, PrefixIntPayload& d)
      {
        prefix_rx = d;
        prefix_cnt++;
      },
      static_cast<void*>(nullptr));
  prefix_tp.RegisterCallback(prefix_cb);
  srv.Register(prefix_tp);
  PrefixIntPayload prefix_tx{0x11223344, 0x55667788};
  LibXR::Topic::PackedData<PrefixIntPayload> prefix_pkt;
  TEST_ASSERT(
      prefix_tp.PackData(prefix_tx, prefix_pkt, LibXR::MicrosecondTimestamp(6116)) ==
      LibXR::ErrorCode::OK);

  const uint32_t pcrc = prefix_pkt.raw.header_.topic_name_crc32;
  prefix_rx = PrefixIntPayload{-1, -1};
  prefix_cnt = 0U;
  for (const auto& bad :
       {BuildPacketWithPayloadBytesForTest(pcrc, &prefix_tx.value, sizeof(int32_t),
                                           LibXR::MicrosecondTimestamp(6116)),
        BuildPacketWithPayloadBytesForTest(pcrc, nullptr, 0U,
                                           LibXR::MicrosecondTimestamp(6117))})
  {
    TEST_ASSERT(srv.ParseData(LibXR::ConstRawData(bad.data(), bad.size())) == 0 &&
                prefix_cnt == 0U && prefix_rx.value == -1 && prefix_rx.reserved == -1);
  }

  const uint8_t over[sizeof(PrefixIntPayload) + 4] = {
      0x11, 0x22, 0x33, 0x44, 0x55, 0x66,
      0x77, 0x88, 0x99, 0xAA, 0xBB, LibXR::Topic::PACKET_PREFIX};
  auto mixed = BuildPacketWithPayloadBytesForTest(pcrc, over, sizeof(over),
                                                  LibXR::MicrosecondTimestamp(6118));
  AppendPacket(mixed, &prefix_pkt, sizeof(prefix_pkt));
  TEST_ASSERT(srv.ParseData(LibXR::ConstRawData(mixed.data(), mixed.size())) == 1 &&
              prefix_cnt == 1U && prefix_rx.value == prefix_tx.value &&
              prefix_rx.reserved == prefix_tx.reserved);

  ByteStablePayload bs_rx{};
  LibXR::MicrosecondTimestamp bs_ts(0);
  CheckPacketRoundTrip(domain, srv, "packet_byte_stable_tp",
                       ByteStablePayload{1.25f, 2.5f, 3.75f, 5.0f}, 6120, bs_rx, bs_ts);
  TEST_ASSERT(bs_rx.data[0] == 1.25f && bs_rx.data[3] == 5.0f);

  struct NonVirtualDerived : PrefixIntPayload
  {
    int32_t extra = 0;
  };
  struct PolyTrivialDtor
  {
    virtual int Get() const { return x; }
    int x = 0;
  };
  static_assert(LibXR::TopicPayload<NonVirtualDerived> &&
                !std::is_polymorphic_v<NonVirtualDerived> &&
                !std::is_standard_layout_v<NonVirtualDerived> &&
                sizeof(LibXR::Topic::PackedData<NonVirtualDerived>) ==
                    LibXR::Topic::PACK_BASE_SIZE + sizeof(NonVirtualDerived));
  static_assert(std::is_trivially_destructible_v<PolyTrivialDtor> &&
                std::is_polymorphic_v<PolyTrivialDtor> &&
                !LibXR::TopicPayload<PolyTrivialDtor>);
}

void TestPacketValidationAndResync()
{
  constexpr size_t PKT_SZ = LibXR::Topic::PACK_BASE_SIZE + sizeof(double);
  auto domain = LibXR::Topic::Domain("message_packet_resync_domain");
  auto topic = LibXR::Topic::CreateTopic<double>("message_packet_resync_tp", &domain);
  auto unknown =
      LibXR::Topic::CreateTopic<double>("message_packet_resync_other", &domain);

  static size_t rx_cnt = 0;
  static double rx_val = 0.0;
  auto cb = LibXR::Topic::Callback::Create(
      [](bool, void*, double& d)
      {
        rx_cnt++;
        rx_val = d;
      },
      static_cast<void*>(nullptr));
  topic.RegisterCallback(cb);
  LibXR::Topic::Server srv(512);
  srv.Register(topic);

  LibXR::Topic::PackedData<double> real;
  TEST_ASSERT(topic.PackData(1.5, real, LibXR::MicrosecondTimestamp(1000)) ==
              LibXR::ErrorCode::OK);
  auto make_bad = [&](auto mut, bool recomp)
  {
    auto p = real;
    mut(p);
    if (recomp)
    {
      p.raw.header_.pack_header_crc8 =
          LibXR::CRC8::Calculate(&p.raw, sizeof(LibXR::Topic::PackedDataHeader) - 1U);
      p.crc8_ = LibXR::CRC8::Calculate(&p, PKT_SZ - 1U);
    }
    return p;
  };
  for (const auto& bad :
       {make_bad([](auto& p) { p.raw.header_.topic_name_crc32 ^= 0x13572468; }, true),
        make_bad([](auto& p) { p.raw.header_.version ^= 0x5A; }, true),
        make_bad([](auto& p) { p.raw.header_.prefix = 0xA5; }, true),
        make_bad([](auto& p) { p.raw.header_.pack_header_crc8 ^= 0x5A; }, false),
        make_bad([](auto& p) { p.crc8_ ^= 0xA5; }, false)})
  {
    TEST_ASSERT(srv.ParseData(LibXR::ConstRawData(bad)) == 0);
  }

  const uint8_t ptail[sizeof(double)] = {1, 2, 3, 4,
                                         5, 6, 7, LibXR::Topic::PACKET_PREFIX};
  double unk_v = 0.0;
  std::memcpy(&unk_v, ptail, sizeof(double));
  LibXR::Topic::PackedData<double> other;
  TEST_ASSERT(unknown.PackData(unk_v, other, LibXR::MicrosecondTimestamp(1001)) ==
              LibXR::ErrorCode::OK);
  auto oversized = real;
  oversized.raw.header_.SetDataLen(100000);
  oversized.raw.header_.pack_header_crc8 =
      LibXR::CRC8::Calculate(&oversized.raw, sizeof(LibXR::Topic::PackedDataHeader) - 1U);
  auto bad_payload = make_bad([](auto& p) { p.crc8_ ^= 0xA5; }, false);
  const uint8_t bad_hdr[3] = {LibXR::Topic::PACKET_PREFIX, 1, 2};
  struct Prefix
  {
    const void* ptr;
    size_t len;
  };
  for (const auto& p : {Prefix{&other, PKT_SZ}, Prefix{bad_hdr, sizeof(bad_hdr)},
                        Prefix{&oversized, sizeof(LibXR::Topic::PackedDataHeader)},
                        Prefix{&bad_payload, PKT_SZ}})
  {
    std::vector<uint8_t> s;
    AppendPacket(s, p.ptr, p.len);
    AppendPacket(s, &real, PKT_SZ);
    rx_cnt = 0;
    rx_val = 0.0;
    TEST_ASSERT(srv.ParseData(LibXR::ConstRawData(s.data(), s.size())) == 1 &&
                rx_cnt == 1 && rx_val == 1.5);
  }

  std::vector<uint8_t> mixed, burst;
  mixed.reserve(PKT_SZ * 4 + 1);
  burst.reserve(PKT_SZ * 9);
  AppendPacket(mixed, &other, PKT_SZ);
  mixed.push_back(LibXR::Topic::PACKET_PREFIX);
  AppendPacket(mixed, &real, PKT_SZ);
  AppendPacket(mixed, &bad_payload, PKT_SZ);
  AppendPacket(mixed, &real, PKT_SZ);
  rx_cnt = 0;
  size_t delivered = 0;
  for (uint8_t b : mixed)
  {
    delivered += srv.ParseData(LibXR::ConstRawData(&b, 1));
  }
  TEST_ASSERT(delivered == 2 && rx_cnt == 2);

  rx_cnt = 0;
  for (int i = 0; i < 9; ++i)
  {
    AppendPacket(burst, &real, PKT_SZ);
  }
  LibXR::Topic::Server small_srv(PKT_SZ * 2);
  small_srv.Register(topic);
  TEST_ASSERT(small_srv.ParseData(LibXR::ConstRawData(burst.data(), burst.size())) == 9 &&
              rx_cnt == 9);
}

}  // namespace

void test_message_packet()
{
  TestPacketHeaderAndServerParse();
  TestPacketAlignmentAndStrictLength();
  TestPacketValidationAndResync();
}
